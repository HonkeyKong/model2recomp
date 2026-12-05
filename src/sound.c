/*
 * Model 2 sound board.
 *
 * Model 2A/2B/2C: a 68000 at 11.2896 MHz and one SCSP, sharing 512KB of sound
 * RAM. The main board sends commands through its i8251 UART, and the bytes
 * arrive at the SCSP's MIDI input, which interrupts the 68000. Nothing comes
 * back. The memory map and wiring follow MAME's model2_state::model2_snd and
 * model2_scsp (sega/model2.cpp).
 *
 * The 68000 is Musashi (third_party/musashi), interpreted rather than lifted:
 * it is a few percent of one host core, and the sound program is shared by
 * few enough sets that lifting it would buy nothing.
 *
 * Time runs in SCSP sample periods. Each output sample is 256 68000 cycles
 * (11.2896 MHz / 44100) followed by one SCSP sample, so the chip's timers
 * interrupt the 68000 with the same granularity they have on the board.
 *
 * The original Model 2 has a different sound board (Model 1 audio: a 68000,
 * two MultiPCMs and a YM3438); until that exists those sets stay silent, and
 * the UART's interrupt is still raised so they run.
 */

#include "model2recomp/sound.h"
#include "model2recomp/scsp.h"
#include "model2recomp/timer.h"

#include "m68k.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SOUND_RAM_SIZE   0x80000
#define CYCLES_PER_SAMPLE 256          /* 11289600 / 44100 */

/* 31250 baud, ten bits a byte: one byte every 320 us, 14.1 samples. Bytes
 * go in no faster than that, which also keeps the 32-byte FIFO from
 * overflowing however fast the main CPU queues them. Kept in 1/16 samples. */
#define MIDI_BYTE_PERIOD_16 ((SCSP_SAMPLE_RATE * 16 * 10) / 31250)

/* UART state (i8251) */
static uint8_t s_uart_data = 0;
static uint8_t s_uart_status = 0x05; /* TxRDY=1, TxEmpty=1 */

/* Sound board */
static bool s_scsp_board;
static bool s_running;
static uint8_t *s_ram;
static uint8_t *s_program;
static uint32_t s_program_size;
static uint8_t *s_samples;
static uint32_t s_samples_size;
static uint32_t s_bank4 = 0x200000, s_bank5 = 0x600000;
static uint32_t s_irq_lines;
static int s_cycle_debt;

/* Bytes the main CPU has sent that the SCSP has not taken yet. */
#define MIDI_QUEUE 4096
static uint8_t s_midi_q[MIDI_QUEUE];
static unsigned s_midi_head, s_midi_tail;
static int s_midi_wait_16;
static long s_midi_sent;
static int32_t s_dc_x[2];
static int64_t s_dc_y[2];

void sound_init(void)
{
    s_uart_data = 0;
    s_uart_status = 0x05;
    s_midi_head = s_midi_tail = 0;
}

void sound_use_scsp(bool on)
{
    s_scsp_board = on;
}

void sound_shutdown(void)
{
    free(s_ram);      s_ram = NULL;
    free(s_program);  s_program = NULL;
    free(s_samples);  s_samples = NULL;
    s_running = false;
}

void uart_write(uint32_t offset, uint8_t data)
{
    /* MODEL2_UARTLOG=1 prints what the main CPU sends the sound board. */
    static int log = -1;
    if (log < 0) log = getenv("MODEL2_UARTLOG") != NULL;
    if (log) printf("[uart] %s %02X\n", offset ? "ctl" : "dat", data);
    if (offset == 0) {
        s_uart_data = data;
        if (s_running) {
            unsigned next = (s_midi_head + 1) % MIDI_QUEUE;
            if (next != s_midi_tail) {
                s_midi_q[s_midi_head] = data;
                s_midi_head = next;
            }
        }

        /* The board raises the sound interrupt whenever the UART is ready to
         * transmit or has received a byte (model2_state::sound_ready_w). The
         * transmitter is modelled as always ready, so sending a command makes
         * it ready again at once. The game enables this interrupt at boot and
         * waits on it. */
        irq_raise(IRQ_SOUND);
    }
    /* Mode and command writes configure the line, which is not modelled. */
}

uint8_t uart_read(uint32_t offset)
{
    return offset == 0 ? s_uart_data : s_uart_status;
}

static uint8_t *copy_of(const uint8_t *data, uint32_t size)
{
    uint8_t *p = malloc(size ? size : 1);
    if (p) memcpy(p, data, size);
    return p;
}

void sound_load_program(const uint8_t *data, uint32_t size)
{
    free(s_program);
    s_program = copy_of(data, size);
    s_program_size = s_program ? size : 0;
    printf("[sound] Loaded program (%u bytes)\n", size);
}

void sound_load_samples(const uint8_t *data, uint32_t size)
{
    free(s_samples);
    s_samples = copy_of(data, size);
    s_samples_size = s_samples ? size : 0;
    printf("[sound] Loaded samples (%u bytes)\n", size);
}

/* ------------------------------------------------------------ 68000 bus */

static uint8_t sample_rom(uint32_t off)
{
    return off < s_samples_size ? s_samples[off] : 0;
}

static uint8_t read8(uint32_t a)
{
    a &= 0xFFFFFF;
    if (a < 0x080000) return s_ram[a];
    if (a >= 0x100000 && a < 0x101000) {
        uint16_t w = scsp_read16(a - 0x100000);
        return (a & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
    }
    if (a >= 0x600000 && a < 0x680000) {
        uint32_t o = a - 0x600000;
        return o < s_program_size ? s_program[o] : 0;
    }
    if (a >= 0x800000 && a < 0xA00000) return sample_rom(a - 0x800000);
    if (a >= 0xA00000 && a < 0xE00000) return sample_rom(s_bank4 + (a - 0xA00000));
    if (a >= 0xE00000)                 return sample_rom(s_bank5 + (a - 0xE00000));
    return 0;
}

static uint16_t read16(uint32_t a)
{
    a &= 0xFFFFFE;
    if (a < 0x080000) return (uint16_t)((s_ram[a] << 8) | s_ram[a + 1]);
    if (a >= 0x100000 && a < 0x101000) return scsp_read16(a - 0x100000);
    return (uint16_t)((read8(a) << 8) | read8(a + 1));
}

/* Sample banking (model2_state::model2snd_ctrl): only sets with more than
 * 8MB of samples switch; the rest keep the reset mapping. */
static void sound_ctrl_w(uint16_t data)
{
    if (s_samples_size > 0x800000) {
        if (data & 0x20) { s_bank4 = 0x200000; s_bank5 = 0x600000; }
        else             { s_bank4 = 0x800000; s_bank5 = 0xA00000; }
    }
}

static void write16(uint32_t a, uint16_t v, uint16_t mask)
{
    a &= 0xFFFFFE;
    if (a < 0x080000) {
        if (mask & 0xFF00) s_ram[a] = (uint8_t)(v >> 8);
        if (mask & 0x00FF) s_ram[a + 1] = (uint8_t)v;
        return;
    }
    if (a >= 0x100000 && a < 0x101000) {
        scsp_write16(a - 0x100000, v, mask);
        return;
    }
    if (a == 0x400000) {
        sound_ctrl_w(v);
        return;
    }
}

unsigned int m68k_read_memory_8(unsigned int a)  { return read8(a); }
unsigned int m68k_read_memory_16(unsigned int a) { return read16(a); }
unsigned int m68k_read_memory_32(unsigned int a)
{
    return ((unsigned)read16(a) << 16) | read16(a + 2);
}
unsigned int m68k_read_disassembler_8(unsigned int a)  { return read8(a); }
unsigned int m68k_read_disassembler_16(unsigned int a) { return read16(a); }
unsigned int m68k_read_disassembler_32(unsigned int a) { return m68k_read_memory_32(a); }

void m68k_write_memory_8(unsigned int a, unsigned int v)
{
    uint16_t w = (uint16_t)((v & 0xFF) * 0x0101);
    write16(a, w, (a & 1) ? 0x00FF : 0xFF00);
}
void m68k_write_memory_16(unsigned int a, unsigned int v)
{
    write16(a, (uint16_t)v, 0xFFFF);
}
void m68k_write_memory_32(unsigned int a, unsigned int v)
{
    write16(a, (uint16_t)(v >> 16), 0xFFFF);
    write16(a + 2, (uint16_t)v, 0xFFFF);
}

/* The SCSP drives the 68000's interrupt lines one at a time, like MAME's
 * set_input_line: the level the CPU sees is the highest line asserted. */
static void scsp_irq(int level, int asserted)
{
    if (level <= 0 || level > 7) return;
    if (asserted) s_irq_lines |= 1u << level;
    else          s_irq_lines &= ~(1u << level);
    int ipl = 0;
    for (int l = 7; l > 0; l--)
        if (s_irq_lines & (1u << l)) { ipl = l; break; }
    m68k_set_irq((unsigned)ipl);
}

static void board_start(void)
{
    s_ram = calloc(1, SOUND_RAM_SIZE);
    if (!s_ram) return;

    /* model2_state::reset_model2_scsp: the 68000's vectors are copied from
     * its ROM into RAM, where it fetches them. */
    memcpy(s_ram, s_program, s_program_size < 16 ? s_program_size : 16);
    s_bank4 = 0x200000;
    s_bank5 = 0x600000;

    scsp_init(s_ram, SOUND_RAM_SIZE, scsp_irq);
    m68k_init();
    m68k_set_cpu_type(M68K_CPU_TYPE_68000);
    m68k_pulse_reset();
    s_running = true;
    printf("[sound] 68000 + SCSP running (reset PC %06X)\n", m68k_get_reg(NULL, M68K_REG_PC));
}

/* ------------------------------------------------------------ the frame */

void sound_run_frame(void)
{
    if (s_running || !s_scsp_board || !s_program) return;
    if (getenv("MODEL2_NOSOUND")) { s_scsp_board = false; return; }
    board_start();
}

void sound_generate_samples(int16_t *buffer, int num_samples)
{
    if (!s_running) {
        memset(buffer, 0, (size_t)num_samples * 2 * sizeof(int16_t));
        return;
    }

    for (int i = 0; i < num_samples; i++) {
        /* A byte the UART has finished shifting out lands in the FIFO. */
        if (s_midi_wait_16 > 0)
            s_midi_wait_16 -= 16;
        if (s_midi_wait_16 <= 0 && s_midi_tail != s_midi_head &&
            scsp_midi_in_pending() < 31) {
            scsp_midi_in(s_midi_q[s_midi_tail]);
            s_midi_sent++;
            s_midi_tail = (s_midi_tail + 1) % MIDI_QUEUE;
            s_midi_wait_16 += MIDI_BYTE_PERIOD_16;
        }

        s_cycle_debt += CYCLES_PER_SAMPLE;
        if (s_cycle_debt > 0)
            s_cycle_debt -= m68k_execute(s_cycle_debt);

        scsp_sample(&buffer[i * 2], &buffer[i * 2 + 1]);

        /* The board's audio output is AC-coupled, so a constant level from
         * the chip never reaches the speakers. Virtua Cop 2's sound program
         * leaves one of about 2700 at rest, which played straight through
         * would only eat headroom. A one-pole high-pass at about 5 Hz stands
         * in for the coupling capacitor. */
        /* The output is kept with 16 fractional bits: rounding it to whole
         * samples each step biases it by half a step, and the feedback
         * multiplies that by 1/(1 - 0.9993), an offset of -700. */
        for (int c = 0; c < 2; c++) {
            int32_t x = buffer[i * 2 + c];
            int64_t y = ((int64_t)(x - s_dc_x[c]) << 16) + ((s_dc_y[c] * 32745) >> 15);
            s_dc_x[c] = x;
            s_dc_y[c] = y;
            int32_t out = (int32_t)(y >> 16);
            buffer[i * 2 + c] = (int16_t)(out < -32768 ? -32768 : out > 32767 ? 32767 : out);
        }
    }

    /* MODEL2_SNDDBG=1: once a second, where the 68000 is and what reached it. */
    static int dbg = -1;
    static long samples_seen, midi_seen;
    if (dbg < 0) dbg = getenv("MODEL2_SNDDBG") != NULL;
    if (dbg) {
        samples_seen += num_samples;
        if (samples_seen >= SCSP_SAMPLE_RATE) {
            samples_seen -= SCSP_SAMPLE_RATE;
            long q = (long)((s_midi_head - s_midi_tail + MIDI_QUEUE) % MIDI_QUEUE);
            printf("[snd] pc %06X sr %04X irq %02X midi queued %ld sent %ld mvol %X\n",
                   m68k_get_reg(NULL, M68K_REG_PC), m68k_get_reg(NULL, M68K_REG_SR),
                   s_irq_lines, q, s_midi_sent - midi_seen, scsp_read16(0x400) & 0xF);
            midi_seen = s_midi_sent;
        }
    }
}
