/*
 * model2recomp - Main lifecycle and frame loop.
 *
 * Initializes all Model 2 hardware subsystems, loads ROMs,
 * and provides the frame loop API.
 */

#include "model2recomp/model2recomp.h"
#include "model2recomp/i960.h"
#include "model2recomp/bus.h"
#include "model2recomp/copro.h"
#include "model2recomp/func_table.h"
#include "model2recomp/video.h"
#include "model2recomp/sound.h"
#include "model2recomp/io.h"
#include "model2recomp/timer.h"
#include "model2recomp/eeprom.h"
#include "model2recomp/platform.h"
#include "model2recomp/render_gl.h"
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif
#include <SDL.h>   /* SDL_SCANCODE_* used by the input polling below */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FB_WIDTH  496
#define FB_HEIGHT 384

static model2_variant_t s_variant;
static long s_fields_done = 0;
static bool s_initialized = false;

/* Audio for one frame: 44100 Hz over a 57.5 Hz field is 767 samples, and a
 * fixed 735 (the 60 Hz figure) left the output 4% short and crackling. The
 * remainder carries from frame to frame. */
#define AUDIO_MAX_PER_FRAME 1024
static int16_t s_audio_buffer[AUDIO_MAX_PER_FRAME * 2];
static uint64_t s_audio_frac;

/* Frame timing (microseconds per frame at ~57.5 Hz) */
#define FRAME_US 17391

bool model2recomp_init(const char *window_title, int scale, model2_variant_t variant)
{
    s_variant = variant;

    printf("=== model2recomp v0.1.0 ===\n");
    printf("Variant: ");
    switch (variant) {
        case MODEL2_ORIGINAL: printf("Original Model 2\n"); break;
        case MODEL2A_CRX:     printf("Model 2A-CRX\n"); break;
        case MODEL2B_CRX:     printf("Model 2B-CRX\n"); break;
        case MODEL2C_CRX:     printf("Model 2C-CRX\n"); break;
    }

    /* Initialize subsystems */
    bus_set_variant(variant);
    copro_set_variant(variant);
    bus_init();
    i960_reset();
    func_table_init();
    video_init();
    geo_init();
    sound_init();
    sound_use_scsp(variant != MODEL2_ORIGINAL);
    io_init();
    timer_init();
    eeprom_init();

    /* Initialize platform (SDL2) */
    if (!platform_init(window_title, FB_WIDTH, FB_HEIGHT, scale)) {
        fprintf(stderr, "[model2recomp] Platform init failed\n");
        return false;
    }

    s_initialized = true;
    printf("[model2recomp] Initialization complete\n");
    return true;
}

/* Read an entire file into a freshly malloc'd buffer. Caller frees.
 * Returns NULL (and *size_out = 0) if the file can't be opened. */
static uint8_t *read_whole_file(const char *path, uint32_t *size_out)
{
    *size_out = 0;
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;

    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0) { fclose(f); return NULL; }

    uint8_t *buf = (uint8_t *)malloc((size_t)len);
    if (!buf) { fclose(f); return NULL; }

    size_t got = fread(buf, 1, (size_t)len, f);
    fclose(f);
    if (got != (size_t)len) { free(buf); return NULL; }

    *size_out = (uint32_t)len;
    return buf;
}

/* Load one flat binary <rom_dir>/<name> into a bus region via loader().
 * required: if true, a missing/unreadable file makes the whole load fail. */
static bool load_region(const char *rom_dir, const char *name,
                        void (*loader)(const uint8_t *, uint32_t), bool required)
{
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s", rom_dir, name);

    uint32_t size = 0;
    uint8_t *data = read_whole_file(path, &size);
    if (!data) {
        fprintf(stderr, "[model2recomp] %s ROM file: %s\n",
                required ? "MISSING REQUIRED" : "optional (skipped)", path);
        return !required;
    }

    loader(data, size);
    free(data);
    return true;
}

/*
 * MODEL2_NVRAM=<dir> keeps what a cabinet keeps with the power off: the
 * 93C46 serial EEPROM, where the games hold the operator's settings from the
 * test menu (difficulty, lives, coinage, gun calibration), and the 16KB of
 * battery-backed RAM, where they keep bookkeeping and high scores. Both are
 * read from <dir>/eeprom.bin and <dir>/sram.bin before the game boots and
 * written back on exit - and every ten seconds when they have changed, so a
 * crash does not lose a settings change.
 */
static char s_nvram_dir[1024];
static uint16_t s_nv_ee_saved[64];
static uint8_t s_nv_sram_saved[0x4000];

static void nvram_path(char *out, size_t n, const char *file)
{
    snprintf(out, n, "%s/%s", s_nvram_dir, file);
}

static void nvram_load(void)
{
    const char *dir = getenv("MODEL2_NVRAM");
    if (!dir || !*dir) return;
    snprintf(s_nvram_dir, sizeof(s_nvram_dir), "%s", dir);

    char path[1100];
    FILE *f;
    nvram_path(path, sizeof(path), "eeprom.bin");
    if ((f = fopen(path, "rb"))) {
        uint8_t b[128];
        if (fread(b, 1, sizeof(b), f) == sizeof(b)) {
            uint16_t *w = eeprom93c46_words();
            for (int i = 0; i < 64; i++)
                w[i] = (uint16_t)(b[i * 2] | (b[i * 2 + 1] << 8));
            printf("[nvram] Loaded settings from %s\n", path);
        }
        fclose(f);
    }
    nvram_path(path, sizeof(path), "sram.bin");
    if ((f = fopen(path, "rb"))) {
        if (fread(eeprom_sram(), 1, 0x4000, f) == 0x4000)
            printf("[nvram] Loaded backup RAM from %s\n", path);
        fclose(f);
    }
    memcpy(s_nv_ee_saved, eeprom93c46_words(), sizeof(s_nv_ee_saved));
    memcpy(s_nv_sram_saved, eeprom_sram(), sizeof(s_nv_sram_saved));
}

static void nvram_save(bool only_if_changed)
{
    if (!s_nvram_dir[0]) return;
    const uint16_t *w = eeprom93c46_words();
    const uint8_t *sram = eeprom_sram();
    bool ee_changed = memcmp(w, s_nv_ee_saved, sizeof(s_nv_ee_saved)) != 0;
    bool sram_changed = memcmp(sram, s_nv_sram_saved, sizeof(s_nv_sram_saved)) != 0;
    if (only_if_changed && !ee_changed && !sram_changed) return;

    char path[1100];
    FILE *f;
    /* The directory is the caller's; make it if it is not there yet. */
#ifdef _WIN32
    _mkdir(s_nvram_dir);
#else
    mkdir(s_nvram_dir, 0777);
#endif
    if (!only_if_changed || ee_changed) {
        nvram_path(path, sizeof(path), "eeprom.bin");
        if ((f = fopen(path, "wb"))) {
            uint8_t b[128];
            for (int i = 0; i < 64; i++) { b[i * 2] = (uint8_t)w[i]; b[i * 2 + 1] = (uint8_t)(w[i] >> 8); }
            fwrite(b, 1, sizeof(b), f);
            fclose(f);
            memcpy(s_nv_ee_saved, w, sizeof(s_nv_ee_saved));
        }
    }
    if (!only_if_changed || sram_changed) {
        nvram_path(path, sizeof(path), "sram.bin");
        if ((f = fopen(path, "wb"))) {
            fwrite(sram, 1, 0x4000, f);
            fclose(f);
            memcpy(s_nv_sram_saved, sram, sizeof(s_nv_sram_saved));
        }
    }
}

bool model2recomp_load_rom(const char *rom_dir)
{
    printf("[model2recomp] Loading ROMs from: %s\n", rom_dir);

    /* The recompiled i960 code reads constants and tables out of program ROM,
     * so it must be present. Data/extra ROMs feed the (stubbed) renderer and
     * are optional for a boot test. These flat images are produced by
     * tools/rom_loader.py. */
    if (!load_region(rom_dir, "program.bin", bus_load_program_rom, true))
        return false;

    load_region(rom_dir, "data.bin",     bus_load_data_rom,   false);
    load_region(rom_dir, "polygons.bin", bus_load_extra_data, false);
    load_region(rom_dir, "textures.bin", bus_load_texture_rom, false);
    load_region(rom_dir, "copro_tables.bin", copro_load_tables, false);
    load_region(rom_dir, "copro_data.bin",   copro_load_data,   false);
    load_region(rom_dir, "sound_program.bin", sound_load_program, false);
    load_region(rom_dir, "sound_samples.bin", sound_load_samples, false);

    nvram_load();

    printf("[model2recomp] ROM loading complete\n");
    return true;
}

bool model2recomp_begin_frame(void)
{
    if (!s_initialized) return false;

    /* Poll platform events (input, quit) */
    if (!platform_poll_events())
        return false;

    /* Update input from mouse (lightgun) */
    int mx, my;
    bool mleft, mright, mmiddle;
    platform_get_mouse(&mx, &my, &mleft, &mright, &mmiddle);

    /*
     * The mouse is player 1's lightgun. Left button fires at the crosshair;
     * right button fires off-screen, which is how Virtua Cop reloads, so it
     * pulls the same trigger but parks the gun outside the calibrated range.
     * Middle button drops a coin.
     */
    bool offscreen = mright;

    /* Pointing outside the picture - into the bars around it, in fullscreen
     * or in a window of another shape - is pointing the gun off the screen,
     * which is how these games reload. */
    if (mx < 0 || my < 0 || mx >= FB_WIDTH || my >= FB_HEIGHT) {
        offscreen = true;
        mx = mx < 0 ? 0 : mx >= FB_WIDTH ? FB_WIDTH - 1 : mx;
        my = my < 0 ? 0 : my >= FB_HEIGHT ? FB_HEIGHT - 1 : my;
    }

    /* MODEL2_AIM=x,y points the gun at that screen pixel for a headless run,
     * whose pointer is otherwise parked in the centre. MODEL2_AIM=sweep moves
     * it to a new spot every 60 fields - one MODEL2_INPUT trigger cycle - on
     * a pattern that covers the middle of the screen, so a scripted run can
     * hit enemies that walk about instead of standing on one pixel. */
    {
        static int aim_x = -1, aim_y = -1;
        static bool aim_read = false, sweep = false;
        if (!aim_read) {
            const char *e = getenv("MODEL2_AIM");
            if (e && !strcmp(e, "sweep")) sweep = true;
            else if (e) sscanf(e, "%d,%d", &aim_x, &aim_y);
            aim_read = true;
        }
        if (sweep) {
            long k = s_fields_done / 60;
            mx = 60 + (int)((k * 97) % 380);
            my = 110 + (int)((k * 53) % 210);
        } else if (aim_x >= 0 && aim_y >= 0) { mx = aim_x; my = aim_y; }
    }
    io_set_lightgun(0, (uint16_t)mx, (uint16_t)my, offscreen);

    uint8_t in1 = 0xFF;
    if (mleft || mright) in1 &= ~IN1_P1_TRIGGER;
    io_set_input(1, in1);

    /*
     * MODEL2_INPUT drives buttons for headless runs. It takes a comma
     * separated list and *pulses* each one - 6 fields down, 54 up, staggered
     * so they do not overlap - because coins and start are edge triggered and
     * a held button produces exactly one edge and then nothing.
     *
     *   MODEL2_INPUT=coin1,start1   insert coins and press start, repeatedly
     *   MODEL2_INPUT=fire           pull the trigger at the crosshair
     *   MODEL2_INPUT=reload         fire off-screen
     *
     * name@N presses a button once instead, for 6 fields from field N (or
     * name@N:H for H fields), so a
     * run can walk a menu: MODEL2_INPUT=test@600,service@700,test@760
     */
    static char script[1024];
    static bool script_read = false;
    if (!script_read) {
        const char *e = getenv("MODEL2_INPUT");
        if (e) { strncpy(script, e, sizeof(script) - 1); }
        script_read = true;
    }

    uint8_t in0 = 0xFF;
    if (mmiddle) in0 &= ~IN0_COIN1;

    if (script[0]) {
        int slot = 0;
        for (const char *p = script; *p; slot++) {
            const char *comma = strchr(p, ',');
            size_t len = comma ? (size_t)(comma - p) : strlen(p);
            const char *at = memchr(p, '@', len);

            if (at) {
                char *end;
                long from = strtol(at + 1, &end, 10);
                long hold = (*end == ':') ? strtol(end + 1, NULL, 10) : 6;
                size_t n = (size_t)(at - p);
                if (s_fields_done >= from && s_fields_done < from + hold) {
                    if (n == 4 && !strncmp(p, "test", 4))    in0 &= ~IN0_TEST;
                    if (n == 7 && !strncmp(p, "service", 7)) in0 &= ~IN0_SERVICE;
                    if (n == 6 && !strncmp(p, "start1", 6))  in0 &= ~IN0_START1;
                    if (n == 5 && !strncmp(p, "coin1", 5))   in0 &= ~IN0_COIN1;
                    if (n == 4 && !strncmp(p, "fire", 4))    in1 &= ~IN1_P1_TRIGGER;
                }
                p = comma ? comma + 1 : p + len;
                continue;
            }

            /* The test switch is a switch, not a button - hold it. */
            if (!strncmp(p, "test", len) && len == 4) in0 &= ~IN0_TEST;

            long phase = (s_fields_done + (long)slot * 20) % 60;
            if (phase < 6) {
                if (!strncmp(p, "service", len)) in0 &= ~IN0_SERVICE;
                if (!strncmp(p, "start1", len))  in0 &= ~IN0_START1;
                if (!strncmp(p, "start2", len))  in0 &= ~IN0_START2;
                if (!strncmp(p, "coin1", len))   in0 &= ~IN0_COIN1;
                if (!strncmp(p, "coin2", len))   in0 &= ~IN0_COIN2;
                if (!strncmp(p, "fire", len))    { in1 &= ~IN1_P1_TRIGGER; }
                if (!strncmp(p, "reload", len))  { in1 &= ~IN1_P1_TRIGGER; offscreen = true; }
            }
            p = comma ? comma + 1 : p + len;
        }
        io_set_lightgun(0, (uint16_t)mx, (uint16_t)my, offscreen);
        io_set_input(1, in1);
    }
    if (platform_key_pressed(SDL_SCANCODE_5))     in0 &= ~IN0_COIN1;
    if (platform_key_pressed(SDL_SCANCODE_6))     in0 &= ~IN0_COIN2;
    if (platform_key_pressed(SDL_SCANCODE_9))     in0 &= ~IN0_SERVICE;
    if (platform_key_pressed(SDL_SCANCODE_F2))    in0 &= ~IN0_TEST;
    if (platform_key_pressed(SDL_SCANCODE_1))     in0 &= ~IN0_START1;
    if (platform_key_pressed(SDL_SCANCODE_2))     in0 &= ~IN0_START2;
    io_set_input(0, in0);

    /* Nothing above this line is visible to the game until it lands in the
     * I/O board's DPRAM, which is the only place the game looks. */
    io_update_dpram(FB_WIDTH, FB_HEIGHT);

    return true;
}

void model2recomp_end_frame(void)
{
    if (!s_initialized) return;

    /* Advance timers */
    timer_tick(FRAME_US);

    /* Run the sound board for this field's share of 44.1 kHz. */
    sound_run_frame();
    s_audio_frac += (uint64_t)44100 * FRAME_US;
    int audio_samples = (int)(s_audio_frac / 1000000);
    s_audio_frac %= 1000000;
    if (audio_samples > AUDIO_MAX_PER_FRAME) audio_samples = AUDIO_MAX_PER_FRAME;
    sound_generate_samples(s_audio_buffer, audio_samples);

    /* Render video: 3D first into its own bitmap, then composite */
    geo_render_polygons();
    video_render_frame();

    /* Present to screen */
    const uint8_t *fb = video_get_framebuffer();
    if (fb) {
        platform_present_frame(fb, FB_WIDTH, FB_HEIGHT);
    }

    /* Queue audio */
    platform_queue_audio(s_audio_buffer, audio_samples);

    /* MODEL2_WAV=path records the sound board's output, for a headless run
     * that has no audio device to hear it on. The header's sizes are brought
     * up to date every frame so the file is valid whenever the run stops. */
    {
        static FILE *wav;
        static bool wav_tried;
        static uint32_t wav_bytes;
        if (!wav_tried) {
            wav_tried = true;
            const char *e = getenv("MODEL2_WAV");
            if (e && (wav = fopen(e, "wb"))) {
                static const uint8_t hdr[44] = {
                    'R','I','F','F', 0,0,0,0, 'W','A','V','E',
                    'f','m','t',' ', 16,0,0,0, 1,0, 2,0,
                    0x44,0xAC,0,0, 0x10,0xB1,0x02,0, 4,0, 16,0,
                    'd','a','t','a', 0,0,0,0 };
                fwrite(hdr, 1, sizeof(hdr), wav);
            }
        }
        if (wav && audio_samples > 0) {
            for (int i = 0; i < audio_samples * 2; i++) {
                uint16_t v = (uint16_t)s_audio_buffer[i];
                uint8_t le[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
                fwrite(le, 1, 2, wav);
            }
            wav_bytes += (uint32_t)audio_samples * 4;
            uint32_t sz[2] = { wav_bytes + 36, wav_bytes };
            for (int k = 0; k < 2; k++) {
                uint8_t le[4] = { (uint8_t)sz[k], (uint8_t)(sz[k] >> 8),
                                  (uint8_t)(sz[k] >> 16), (uint8_t)(sz[k] >> 24) };
                fseek(wav, k ? 40 : 4, SEEK_SET);
                fwrite(le, 1, 4, wav);
            }
            fseek(wav, 0, SEEK_END);
            fflush(wav);
        }
    }

    /* Frame sync */
    platform_frame_sync();
}

void model2recomp_trigger_vblank(void)
{
    /* Fire VBlank interrupt (bit 0) */
    irq_raise(1);
}

/*
 * Deliver a pending interrupt to the recompiled code.
 *
 * Recompiled functions are native C, so there is no instruction boundary to
 * interrupt. Instead the handler is called at the field boundary, which is
 * where the guest is already synchronising and where the real VBlank lands.
 *
 * The route to the handler is the one the processor takes: the Model 2
 * interrupt controller drives one of four external lines, the ICR maps that
 * line to a vector, and the interrupt table (PRCB+0x14) holds the handler for
 * each vector from 8 upwards. The handler acks the controller itself.
 *
 * Every pending line gets a turn, highest vector first, because the i960
 * priority is the vector divided by 8. Servicing only the first pending line
 * would starve every source but VBlank, which is asserted on line 0 in every
 * single field.
 *
 * ponytail: no nesting and no pre-emption - each line is serviced at most once
 * per field, in priority order. A source that needs to interrupt a handler
 * already running would need the interrupt table's pending-priority words.
 */
void model2recomp_dispatch_irq(void)
{
    /* Which controller bits drive which external line, per
     * model2_state::irq_update. */
    static const uint32_t line_mask[4] = { 0x001, 0x002, 0x3FC, 0xC00 };

    static uint32_t int_tab;
    if (!int_tab) int_tab = bus_read32(bus_i960_prcb() + 0x14);
    if (!int_tab) return;

    for (int line = 3; line >= 0; line--) {
        if (!(irq_request_read() & irq_enable_read() & line_mask[line]))
            continue;

        uint32_t vector = (bus_i960_icr() >> (line * 8)) & 0xFF;
        if (vector < 8)
            continue;   /* line is in IAC mode, which the hardware never uses here */

        uint32_t handler = bus_read32(int_tab + 36 + (vector - 8) * 4);
        if (!handler)
            continue;

        /*
         * How the handler is entered - MODEL2_IRQMODE, default 2.
         *
         * Taking an interrupt allocates a stack frame on this processor and
         * the handler ends in a plain "ret" that pops it, so the handler has
         * to be given one. Mode 2 snapshots the whole context instead, which
         * gives the same guarantee more simply: the handler talks to the rest
         * of the game through memory and hardware, never registers.
         *
         * Mode 0 calls it bare, which pops a frame nobody pushed once per
         * field and walks the frame pointer out of work RAM. That was the
         * default for a long time, only because two leaks in the lifted code
         * were pushing the stack the other way and mode 0's error happened to
         * cancel them. With those fixed, mode 2 is both correct and the mode
         * in which the reference title actually plays.
         */
        const char *m = getenv("MODEL2_IRQMODE");
        switch (m ? atoi(m) : 2) {
        case 1:
            i960_do_call(handler, 0);
            if (!func_table_call(handler)) i960_do_ret();
            break;
        case 2: {
            I960Context saved = g_i960;
            func_table_call(handler);
            g_i960 = saved;
            break;
        }
        default:
            func_table_call(handler);
            break;
        }
    }
}

void model2recomp_save_ppm(const char *path)
{
    /* With the GL renderer the scene is only on the GPU: read the composed
     * frame back at the board's size. */
    const uint8_t *fb = render_gl_active() ? render_gl_readback()
                                           : video_get_framebuffer();
    if (!fb) return;

    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "[model2recomp] Cannot write screenshot: %s\n", path);
        return;
    }

    fprintf(f, "P6\n%d %d\n255\n", FB_WIDTH, FB_HEIGHT);
    for (int i = 0; i < FB_WIDTH * FB_HEIGHT; i++)
        fwrite(&fb[i * 4], 1, 3, f);   /* RGBX -> RGB */
    fclose(f);

    printf("[model2recomp] Wrote %s (%dx%d)\n", path, FB_WIDTH, FB_HEIGHT);

    /* MODEL2_SHOT_HIRES=1 with the GL renderer: the full internal resolution
     * as well, beside it. */
    if (render_gl_active() && render_gl_scale() > 1 && getenv("MODEL2_SHOT_HIRES")) {
        char hp[1100];
        snprintf(hp, sizeof(hp), "%s.hi.ppm", path);
        render_gl_save_scaled_ppm(hp);
    }
}

/* --- Video field sync (see model2recomp.h) --- */

static long s_frame_limit = 0;

void model2recomp_set_frame_limit(long fields)
{
    s_frame_limit = fields;
}

/*
 * Reads of the field status register since the field began. Games wait for
 * the next field by sampling its frame bit and then spinning until it flips:
 *
 *     old = [0x0098000C] & 4;  do new = [0x0098000C] & 4; while (new == old);
 *
 * (HOTD's wait at 0x18A0 is exactly this.) If every read ends a field, the
 * sample costs one and the spin another, and the game gets a frame every
 * other field - HOTD ran its main loop at half MAME's rate, in fast mode and
 * in live play alike. So the first read of a field only reports it; a
 * second read is the game waiting, and that is what moves time on. A game in
 * 30 Hz mode, whose bit flips every other field, still waits two.
 */
static int s_status_reads;

uint32_t model2recomp_field_status_read(void)
{
    /* MODEL2_STATUS_EVERYREAD=1: every read ends a field, as before, for A/B. */
    static int every = -1;
    if (every < 0) every = getenv("MODEL2_STATUS_EVERYREAD") != NULL;
    if (!every && s_status_reads++ == 0)
        return videoctl_read();
    return model2recomp_field_sync();
}

/* Dispatching the field's interrupts runs guest code, and guest code can
 * ask for the field again - a busy-wait inside a handler does. Ending the
 * frame a second time from inside the first presents a half-built one and
 * loses the list the game was still writing. */
static bool s_in_field = false;

/* The guest was unwound out of whatever it was doing (a reinitialize IAC),
 * possibly from inside a field's interrupt handlers. */
void model2recomp_field_abandon(void)
{
    s_in_field = false;
}

uint32_t model2recomp_field_sync(void)
{
    static uint32_t s_next_field_ms = 0;

    uint32_t now = SDL_GetTicks();
    if (!s_in_field && (platform_fast_mode() || platform_display_paced() ||
                        (int32_t)(now - s_next_field_ms) >= 0)) {
        s_in_field = true;
        s_next_field_ms = now + (FRAME_US / 1000);

        /* The geometry engine walks the stream the game submitted last field,
         * then the frame is drawn from the resulting polygon list, then the
         * VBlank interrupt lets the game build the next one.
         *
         * The hardware's rule for when to walk it, from MAME's
         * model2_state::screen_vblank: every vblank in 60 Hz mode, and every
         * other one in 30 Hz mode, which is what bit 0 of the video control
         * register selects. It does not wait to be told the list is finished.
         *
         * This used to parse only when the game wrote the read-address
         * register, on the theory that doing otherwise races the construction
         * of the next list. It does not - re-rendering a stale list was a
         * separate fault, fixed by honouring render_done - and the gate cost
         * the games that set that register once and then just rewrite the
         * buffer every frame. Motor Raid published eight times in nine hundred
         * fields and so was parsed eight times; Manx TT and Virtua Cop 2 each
         * had a display list sitting in buffer RAM that nothing ever read.
         *
         * MODEL2_LISTGATE=1 restores the old behaviour for A/B.
         */
        {
            static int gate = -1;
            if (gate < 0) {
                const char *e = getenv("MODEL2_LISTGATE");
                gate = (e && atoi(e)) ? 1 : 0;
            }
            bool parse = gate ? geo_take_list_ready()
                              : ((videoctl_read() & 1) == 0
                                 || (s_fields_done & 1) == 0);
            if (gate) (void)0; else (void)geo_take_list_ready();
            if (parse)
                geo_parse();
        }
        model2recomp_end_frame();
        /* MODEL2_POLYCOUNT=N reports how many polygons the geometry engine
         * produced, every N fields. Zero means the game is not submitting a
         * display list, which is a different problem from one that does not
         * draw. */
        {
            const char *pc = getenv("MODEL2_POLYCOUNT");
            long every = pc ? atol(pc) : 0;
            extern unsigned g_geo_pushes, g_geo_publishes, g_geo_opcodes;
            if (every > 0 && (s_fields_done % every) == 0)
            {
                extern unsigned g_geo_seen, g_geo_culled, g_geo_clipped;
                extern unsigned g_cull_backface, g_cull_linktype,
                                g_cull_zclip, g_cull_maxz;
                extern unsigned g_strip_underrun, g_strip_linkend,
                                g_strip_count;
                extern unsigned g_geo_cmd_hist[32];
                extern unsigned g_geo_parses, g_geo_jumps;
                extern uint32_t g_geo_parse_addr, g_geo_parse_first;
                extern unsigned g_geo_wr_lo, g_geo_wr_hi;
                fprintf(stderr, "[geo] parses=%u jumps=%u rd=%05X first=%08X "
                        "wr=%05X..%05X\n",
                        g_geo_parses, g_geo_jumps, g_geo_parse_addr,
                        g_geo_parse_first, g_geo_wr_lo, g_geo_wr_hi);
                fprintf(stderr, "[geocmd]");
                for (int c = 0; c < 32; c++)
                    if (g_geo_cmd_hist[c])
                        fprintf(stderr, " %02X=%u", c, g_geo_cmd_hist[c]);
                fprintf(stderr, "\n");
                fprintf(stderr, "[cull] backface=%u linktype=%u zclip=%u "
                        "maxz=%u | strips: polys=%u linkend=%u underrun=%u\n",
                        g_cull_backface, g_cull_linktype,
                        g_cull_zclip, g_cull_maxz,
                        g_strip_count, g_strip_linkend, g_strip_underrun);
                const uint32_t *dm = geo_get_destmap();
                unsigned drawn = 0;
                unsigned dmcolour = 0; uint32_t dmsample = 0;
                if (dm) for (int i = 0; i < 512 * 384; i++) if (dm[i]) {
                    drawn++;
                    if (dm[i] & 0x00FFFFFF) { dmcolour++; dmsample = dm[i]; }
                }
                /* ...and what actually reached the framebuffer.
                 *
                 * These three numbers separate three different faults that all
                 * look like a black screen. drawn3d=0 is the rasterizer not
                 * drawing. copied=0 with drawn3d>0 is the composite. And
                 * copied>0 with nonzero=0 - which is where Virtua Cop 2 sits -
                 * means the scene was drawn and copied in full, and every
                 * pixel of it came out black: a colour-path fault, not a
                 * geometry one. */
                unsigned fbnz = 0;
                const uint8_t *fbp = video_get_framebuffer();
                if (fbp) for (int i = 0; i < FB_WIDTH * FB_HEIGHT * 4; i++)
                    if (fbp[i] && (i & 3) != 3) fbnz++;
                extern unsigned g_fb_copied;
                fprintf(stderr, "[fb] nonzero=%u copied=%u\n", fbnz, g_fb_copied);
                extern unsigned long g_dispatches;
                static unsigned long prev_disp;
                fprintf(stderr, "[disp] f%ld calls=%lu\n", s_fields_done,
                        g_dispatches - prev_disp);
                prev_disp = g_dispatches;
                fprintf(stderr, "[poly] f%ld count=%u push=%u op=%u pub=%u "
                        "seen=%u culled=%u clipped=%u drawn3d=%u sp=%08X fp=%08X\n",
                        s_fields_done, geo_polygon_count(),
                        g_geo_pushes, g_geo_opcodes, g_geo_publishes,
                        g_geo_seen, g_geo_culled, g_geo_clipped, drawn,
                        I960_SP, I960_FP);
            }
        }

        bus_comm_tick();
        model2recomp_trigger_vblank();
        model2recomp_dispatch_irq();

        /* MODEL2_PEEK=addr[,addr...] prints those work RAM words as floats
         * every field, to line a variable's course up against a MAME run. */
        {
            static int npeek = -1;
            static uint32_t peek[16];
            if (npeek < 0) {
                npeek = 0;
                const char *e = getenv("MODEL2_PEEK");
                for (char *p = (char *)e; p && *p && npeek < 16; ) {
                    peek[npeek++] = (uint32_t)strtoul(p, &p, 0);
                    if (*p == ',') p++;
                }
            }
            if (npeek > 0) {
                fprintf(stderr, "[peek] %ld", s_fields_done);
                for (int i = 0; i < npeek; i++) {
                    uint32_t w;
                    float f;
                    memcpy(&w, bus_get_workram() + (peek[i] & 0xFFFFF), 4);
                    memcpy(&f, &w, 4);
                    fprintf(stderr, " %08X(%.1f)", w, (double)f);
                }
                fputc('\n', stderr);
            }
        }

        /* MODEL2_SHOT_EVERY=N writes <MODEL2_SCREENSHOT>.<field>.ppm every N
         * fields, so one run can sample a whole attract cycle.
         * MODEL2_SHOT_FROM=F starts at field F, so N=1 can capture a short
         * run of consecutive fields without writing thousands before it. */
        {
            static long every = -1, from = 0;
            if (every < 0) {
                const char *e = getenv("MODEL2_SHOT_EVERY");
                every = e ? strtol(e, NULL, 10) : 0;
                const char *f = getenv("MODEL2_SHOT_FROM");
                from = f ? strtol(f, NULL, 10) : 0;
            }
            const char *shot = getenv("MODEL2_SCREENSHOT");
            if (every > 0 && shot && s_fields_done >= from &&
                ((s_fields_done - from) % every) == 0) {
                char path[1024];
                snprintf(path, sizeof(path), "%s.%05ld.ppm", shot, s_fields_done);
                model2recomp_save_ppm(path);

                /*
                 * The display list beside each frame. Our field counter does
                 * not track the game's frame number - the field boundary sits
                 * in the guest's busy-wait, which it polls a varying number of
                 * times - so a frame here cannot be lined up with MAME's by
                 * number. Dumping the buffer RAM with the picture lets the two
                 * be matched on content instead.
                 */
                snprintf(path, sizeof(path), "%s.%05ld.lst", shot, s_fields_done);
                FILE *bf = fopen(path, "wb");
                if (bf) {
                    /*
                     * The read address followed by the list it points at.
                     * Most of buffer RAM is untouched, so hashing the whole
                     * region matches every frame against every other; the
                     * active list is what identifies a moment in the game.
                     */
                    uint32_t start = geo_read_start_address() & 0x1FFFF;
                    fwrite(&start, 4, 1, bf);
                    for (uint32_t i = 0; i < 8192; i++) {
                        uint32_t a = (start + i * 4) & 0x1FFFC;
                        uint32_t w = bus_bufferram_read32(a);
                        fwrite(&w, 4, 1, bf);
                    }
                    /*
                     * Layer 0's name table too. On a screen with no 3D the
                     * display list sits idle and matches every other idle
                     * frame, so the list alone cannot say which moment this
                     * is; the text on screen can.
                     */
                    for (uint32_t a = 0; a < 0x2000; a += 4) {
                        uint32_t w = bus_read32(0x01000000 + a);
                        fwrite(&w, 4, 1, bf);
                    }
                    fclose(bf);
                }
            }
        }

        bool quit = !model2recomp_begin_frame();
        if (s_frame_limit > 0 && ++s_fields_done >= s_frame_limit) {
            printf("[model2recomp] Frame limit (%ld) reached.\n", s_frame_limit);
            /* MODEL2_SCREENSHOT=path writes the final frame as a PPM. A boot
             * test that exits cleanly still tells you nothing about what was
             * on screen; this does. */
            const char *shot = getenv("MODEL2_SCREENSHOT");

            if (getenv("MODEL2_LEAK")) {
                extern uint32_t g_sp_high;
                printf("[i960] guest stack high-water 0x%08X\n", g_sp_high);
            }
            if (shot) model2recomp_save_ppm(shot);

            /* MODEL2_RAMDUMP=path writes the 1MB work RAM image. Diffing two
             * runs that diverge is the fastest way to find the variable that
             * made them diverge. */
            const char *dump = getenv("MODEL2_RAMDUMP");
            if (dump) {
                FILE *df = fopen(dump, "wb");
                if (df) {
                    fwrite(bus_get_workram(), 1, 0x100000, df);
                    fclose(df);
                }
                /* ...and the tilemap name table and character RAM beside it,
                 * so the text on screen can be read back as tile indices. */
                char p[512];
                snprintf(p, sizeof p, "%s.tile", dump);
                df = fopen(p, "wb");
                if (df) {
                    for (uint32_t a = 0x01000000; a < 0x01010000; a += 4) {
                        uint32_t w = bus_read32(a);
                        fwrite(&w, 4, 1, df);
                    }
                    fclose(df);
                }
                /* The display list, for diffing against MAME's bufferram. */
                snprintf(p, sizeof p, "%s.buf", dump);
                df = fopen(p, "wb");
                if (df) {
                    for (uint32_t a = 0; a < 0x20000; a += 4) {
                        uint32_t w = bus_bufferram_read32(a);
                        fwrite(&w, 4, 1, df);
                    }
                    fclose(df);
                }
                snprintf(p, sizeof p, "%s.pal", dump);
                df = fopen(p, "wb");
                if (df) {
                    fwrite(video_get_palram(), 2, 0x2000, df);
                    fwrite(video_get_colorxlat(), 2, 0x6000, df);
                    fclose(df);
                }
                snprintf(p, sizeof p, "%s.char", dump);
                df = fopen(p, "wb");
                if (df) {
                    for (uint32_t a = 0x01080000; a < 0x01100000; a += 4) {
                        uint32_t w = bus_read32(a);
                        fwrite(&w, 4, 1, df);
                    }
                    fclose(df);
                    printf("[model2recomp] Wrote work RAM to %s\n", dump);
                }
            }
            quit = true;
        }
        if (quit) {
            /* The guest is blocked in a busy-wait; there is no stack to unwind
             * back to the host, so stop here. */
            model2recomp_shutdown();
            exit(0);
        }

        if (s_fields_done % 575 == 0)
            nvram_save(true);

        videoctl_field_advance();
        /* After the field's interrupt handlers, which may read it too. */
        s_status_reads = 0;
        s_in_field = false;
    }

    return videoctl_read();
}

const uint8_t *model2recomp_get_framebuffer(void)
{
    return video_get_framebuffer();
}

void model2recomp_shutdown(void)
{
    bus_report_unmapped();
    bus_report_hotreads();
    if (!s_initialized) return;

    printf("[model2recomp] Shutting down...\n");

    nvram_save(false);

    eeprom_shutdown();
    io_shutdown();
    sound_shutdown();
    geo_shutdown();
    video_shutdown();
    bus_shutdown();
    platform_shutdown();

    s_initialized = false;
    printf("[model2recomp] Shutdown complete\n");
}
