// license:BSD-3-Clause
// copyright-holders:ElSemi, R. Belmont
/*
 * Yamaha YMF292-F SCSP, the Model 2A/2B/2C sound chip.
 *
 * Ported to C from MAME's devices/sound/scsp.cpp and scspdsp.cpp; see NOTICE.
 * There is one chip, so its state is a file-scope singleton.
 *
 * Time is counted in output samples: the chip runs at 22.5792 MHz and makes
 * one stereo sample per 512 clocks, 44100 a second, and its timers count in
 * the same units. scsp_sample() advances the timers by one sample and
 * produces it, so a caller that interleaves it with the 68000 gets timer
 * interrupts at sample resolution.
 */
#ifndef MODEL2RECOMP_SCSP_H
#define MODEL2RECOMP_SCSP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCSP_SAMPLE_RATE 44100

/* level: 68000 interrupt level 1-7; asserted: 1 to raise it, 0 to drop it. */
typedef void (*scsp_irq_fn)(int level, int asserted);

/* ram is the sound RAM the chip shares with the 68000, in 68000 (big-endian)
 * byte order; ram_size must be a power of two. */
void scsp_init(uint8_t *ram, uint32_t ram_size, scsp_irq_fn irq);

/* Register access at byte offset 0x000-0xFFF from the chip's base. mask
 * selects the bytes written, as the 68000 bus does for a byte store. */
uint16_t scsp_read16(uint32_t offset);
void scsp_write16(uint32_t offset, uint16_t data, uint16_t mask);

/* The MIDI input FIFO, which is how a Model 2 sends the sound board commands.
 * It holds 32 bytes and overwrites when full, as the chip does; feed it no
 * faster than the 68000 drains it. */
void scsp_midi_in(uint8_t data);
int scsp_midi_in_pending(void);

/* Advance one sample period and return the stereo output, 16-bit range. */
void scsp_sample(int16_t *left, int16_t *right);

#ifdef __cplusplus
}
#endif

#endif /* MODEL2RECOMP_SCSP_H */
