/*
 * SDL2 platform layer for Model 2 recompilation.
 *
 * Provides windowing, rendering, audio output, input polling,
 * and frame synchronization.
 */

#include "model2recomp/platform.h"
#include "model2recomp/gun_evdev.h"
#include "model2recomp/render_gl.h"
#include "model2recomp/video.h"

#ifdef _MSC_VER
#pragma comment(lib, "SDL2.lib")
#pragma comment(lib, "SDL2main.lib")
#endif

#include <SDL.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static SDL_Window   *s_window = NULL;
static SDL_Renderer *s_renderer = NULL;
static SDL_Texture  *s_texture = NULL;
static SDL_GLContext s_gl = NULL;       /* the GL renderer: no SDL_Renderer */
static SDL_AudioDeviceID s_audio_dev = 0;

static int s_width = 0;
static int s_height = 0;

/* Sinden border: game pixels of white around the picture, 0 when off. */
static int s_border = 0;
static int s_border_width = 12;

static int s_grab_mode = -1;   /* MODEL2_GRAB; -1 = fullscreen only */
static void apply_grab(void);

/*
 * Where the bordered picture sits in a w x h area: the largest rectangle of
 * its aspect ratio, centred - what SDL_RenderSetLogicalSize does for the
 * SDL_Renderer path, done by hand for the GL one.
 */
static void picture_rect(int w, int h, float *ox, float *oy, float *ow, float *oh)
{
    float lw = (float)(s_width + 2 * s_border), lh = (float)(s_height + 2 * s_border);
    float sc = fminf((float)w / lw, (float)h / lh);
    *ow = lw * sc;
    *oh = lh * sc;
    *ox = ((float)w - *ow) * 0.5f;
    *oy = ((float)h - *oh) * 0.5f;
}

/* Window coordinates to the bordered picture's (0..width+2*border). */
static void window_to_logical(int mx, int my, float *lx, float *ly)
{
    if (s_renderer) {
        SDL_RenderWindowToLogical(s_renderer, mx, my, lx, ly);
        return;
    }
    int ww, wh;
    float ox, oy, ow, oh;
    SDL_GetWindowSize(s_window, &ww, &wh);
    picture_rect(ww, wh, &ox, &oy, &ow, &oh);
    *lx = ((float)mx - ox) / ow * (float)(s_width + 2 * s_border);
    *ly = ((float)my - oy) / oh * (float)(s_height + 2 * s_border);
}

static void apply_border(void)
{
    if (s_renderer)
        SDL_RenderSetLogicalSize(s_renderer, s_width + 2 * s_border,
                                 s_height + 2 * s_border);
}

static uint64_t s_frame_start = 0;

/* Display-paced mode: vsync sets the field rate (see platform_display_paced). */
static bool   s_paced = false;
static double s_refresh_hz = 0.0;   /* the field rate: display Hz / s_vsync_div */
static int    s_vsync_div = 1;      /* refreshes per field */
static void choose_pacing(void);

/* Output volume in percent: MODEL2_VOLUME, then - and = in steps of 25. */
static int s_volume = 100;

static void choose_pacing(void)
{
    if (platform_fast_mode()) return;
    {
        SDL_RendererInfo ri;
        SDL_DisplayMode dm;
        const char *e = getenv("MODEL2_SYNC");
        bool want_game = e && !strcmp(e, "game");
        bool force = e && !strcmp(e, "display");
        double disp = 0.0;
        int idx = SDL_GetWindowDisplayIndex(s_window);
        bool vsync = s_gl ? SDL_GL_GetSwapInterval() != 0
                          : (SDL_GetRendererInfo(s_renderer, &ri) == 0 &&
                             (ri.flags & SDL_RENDERER_PRESENTVSYNC));
        if (vsync &&
            SDL_GetCurrentDisplayMode(idx < 0 ? 0 : idx, &dm) == 0 &&
            dm.refresh_rate > 0)
            disp = dm.refresh_rate;
        int div = (int)(disp / 57.5 + 0.5);
        if (div < 1) div = 1;
        double rate = disp > 0 ? disp / div : 0.0;
        double tol = force ? 0.15 : 0.05;
        s_paced = !want_game && rate > 0 && fabs(rate / 57.5 - 1.0) <= tol;
        s_vsync_div = s_paced ? div : 1;
        s_refresh_hz = rate;
        if (s_paced)
            printf("[platform] Pacing: vsync, %d refresh%s per field at %.2f Hz "
                   "(display %.2f Hz)\n", div, div > 1 ? "es" : "", rate, disp);
        else
            printf("[platform] Pacing: board clock 57.5 Hz (display %.2f Hz%s)\n",
                   disp, disp > 0 ? "" : ", no vsync");
    }
}

bool platform_init(const char *title, int width, int height, int scale)
{
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) < 0) {
        fprintf(stderr, "[platform] SDL_Init failed: %s\n", SDL_GetError());
        return false;
    }

    s_width = width;
    s_height = height;

    /* The 3D is drawn with OpenGL (render_gl.c) unless MODEL2_RENDERER says
     * otherwise or the video driver is dummy, on a 3.3 core (or 3.1) context of its
     * own rather than through SDL_Renderer. MODEL2_HIDDEN=1
     * keeps the window unmapped, for a run that only takes screenshots. */
    bool want_gl = render_gl_requested();
    uint32_t wflags = SDL_WINDOW_RESIZABLE |
        (getenv("MODEL2_HIDDEN") ? SDL_WINDOW_HIDDEN : SDL_WINDOW_SHOWN);
    if (want_gl) {
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        wflags |= SDL_WINDOW_OPENGL;
    }

    s_window = SDL_CreateWindow(
        title,
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        width * scale, height * scale,
        wflags
    );
    if (!s_window) {
        fprintf(stderr, "[platform] Window creation failed: %s\n", SDL_GetError());
        return false;
    }

    if (want_gl) {
        s_gl = SDL_GL_CreateContext(s_window);
        if (!s_gl) {
            /* No 3.3 core profile (the Raspberry Pi 5's V3D stops at 3.1):
             * ask for 3.1, which has everything the renderer uses. */
            SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1);
            SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, 0);
            s_gl = SDL_GL_CreateContext(s_window);
        }
        if (s_gl && SDL_GL_MakeCurrent(s_window, s_gl) == 0 &&
            render_gl_init(width, height)) {
            SDL_GL_SetSwapInterval(platform_fast_mode() ? 0 : 1);
        } else {
            fprintf(stderr, "[platform] OpenGL renderer unavailable (%s); "
                            "using the software renderer\n", SDL_GetError());
            if (s_gl) { SDL_GL_DeleteContext(s_gl); s_gl = NULL; }
            SDL_DestroyWindow(s_window);
            s_window = SDL_CreateWindow(title, SDL_WINDOWPOS_CENTERED,
                SDL_WINDOWPOS_CENTERED, width * scale, height * scale,
                wflags & ~(uint32_t)SDL_WINDOW_OPENGL);
            if (!s_window) return false;
        }
    }

    if (!s_gl) {
        /*
         * No SDL_RENDERER_ACCELERATED here, deliberately. SDL already tries the
         * accelerated drivers first when no flag demands one, so asking for it
         * buys nothing on a desktop - and under SDL_VIDEODRIVER=dummy, which is
         * how the corpus sweep boots every game without a window, it is the
         * difference between a software renderer and SDL_CreateRenderer failing
         * outright. Presentation is not where a Model 2 port spends its time.
         */
        s_renderer = SDL_CreateRenderer(s_window, -1,
            platform_fast_mode() ? 0u : (uint32_t)SDL_RENDERER_PRESENTVSYNC);
        if (!s_renderer) {
            fprintf(stderr, "[platform] Renderer creation failed: %s\n", SDL_GetError());
            return false;
        }

        SDL_RenderSetLogicalSize(s_renderer, width, height);
    }

    /*
     * Pacing. The board runs at 57.5 Hz, which no common display does, so
     * pacing the game by the clock and presenting with vsync shows frames for
     * an uneven number of refreshes - at 60 Hz one frame in 23 is held twice,
     * a judder about 2.5 times a second when the camera pans; at 165 Hz a mix
     * of three and two. Instead, show each field for a whole number of
     * refreshes, the number that brings the field rate nearest 57.5 Hz, and
     * run the fields at that rate (platform_frame_sync): 60 Hz runs one
     * refresh per field, 4% fast;
     * 120 Hz two; 165 Hz three, at 54.9 Hz, 4.4% slow. The sound is resampled
     * to match. If no whole number lands within 5% (144 Hz: 48 or 72 Hz), the
     * board's own clock paces it as before.
     *
     * MODEL2_SYNC=game always keeps the board's 57.5 Hz, which is the right
     * choice on a variable-refresh (FreeSync/G-Sync) display; =display widens
     * the tolerance to 15%.
     */
    choose_pacing();

    /* MODEL2_BORDER=<pixels> starts with a Sinden border that wide (0 or
     * unset: none); F10 toggles it, at that width or 12. */
    {
        const char *b = getenv("MODEL2_BORDER");
        int n = b ? atoi(b) : 0;
        if (n > 0) {
            s_border_width = n > 64 ? 64 : n;
            s_border = s_border_width;
            apply_border();
        }
    }

    {
        const char *v = getenv("MODEL2_VOLUME");
        if (v) platform_set_volume(atoi(v));
    }

    /* MODEL2_FULLSCREEN=1 starts fullscreen; F11 or Alt+Enter toggles it. */
    {
        const char *g = getenv("MODEL2_GRAB");
        s_grab_mode = (g && *g) ? (atoi(g) != 0) : -1;
        apply_grab();

        /* MODEL2_CURSOR=0 starts with the pointer hidden over the game;
         * F9 shows and hides it. */
        const char *c = getenv("MODEL2_CURSOR");
        if (c && *c && !atoi(c))
            platform_toggle_cursor();

        const char *fs = getenv("MODEL2_FULLSCREEN");
        if (fs && atoi(fs))
            platform_toggle_fullscreen();
    }

    if (!s_gl) {
        /*
         * The framebuffer holds red, green, blue, 0xFF in that byte order, which
         * is the 32-bit value (0xFF << 24) | (b << 16) | (g << 8) | r - and SDL
         * names packed formats from the most significant byte down, so that is
         * ABGR8888.
         *
         * It was RGBX8888, which reads the same value as red 0xFF, green from our
         * blue and blue from our green. Every pixel came out with red at full:
         * on screen that is a solid red pane with the game showing through it,
         * tinted. Screenshots were unaffected because the PPM writer takes bytes
         * 0, 1 and 2 straight off the framebuffer, so the two disagreed and only
         * the window was wrong.
         */
        s_texture = SDL_CreateTexture(s_renderer,
            SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING,
            width, height);
        if (!s_texture) {
            fprintf(stderr, "[platform] Texture creation failed: %s\n", SDL_GetError());
            return false;
        }

        /*
         * Ask SDL what that format means and check it against how the framebuffer
         * is packed. Getting this wrong is invisible in screenshots - they are
         * written straight from the framebuffer - so the window can be wrong on
         * its own, and stay wrong.
         */
        {
            int bpp;
            Uint32 rm, gm, bm, am;

            if (!SDL_PixelFormatEnumToMasks(SDL_PIXELFORMAT_ABGR8888, &bpp,
                                            &rm, &gm, &bm, &am) ||
                bpp != 32 || rm != 0x000000FFu || gm != 0x0000FF00u ||
                bm != 0x00FF0000u) {
                fprintf(stderr, "[platform] ERROR: texture format does not match "
                                "the framebuffer (r=%08X g=%08X b=%08X)\n",
                        rm, gm, bm);
                return false;
            }
        }
    }

    /* Audio setup: 44100 Hz stereo int16 */
    SDL_AudioSpec want = {0};
    want.freq = 44100;
    want.format = AUDIO_S16SYS;
    want.channels = 2;
    want.samples = 1024;
    want.callback = NULL; /* Push mode */

    SDL_AudioSpec have;
    s_audio_dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    if (s_audio_dev > 0) {
        SDL_PauseAudioDevice(s_audio_dev, 0);
    }

    gun_evdev_init();

    s_frame_start = SDL_GetPerformanceCounter();

    printf("[platform] SDL2 initialized: %dx%d @ %dx\n", width, height, scale);
    return true;
}

void platform_shutdown(void)
{
    if (s_audio_dev > 0) {
        SDL_CloseAudioDevice(s_audio_dev);
        s_audio_dev = 0;
    }
    gun_evdev_shutdown();
    if (s_gl) { render_gl_shutdown(); SDL_GL_DeleteContext(s_gl); s_gl = NULL; }
    if (s_texture)  { SDL_DestroyTexture(s_texture);   s_texture = NULL; }
    if (s_renderer) { SDL_DestroyRenderer(s_renderer); s_renderer = NULL; }
    if (s_window)   { SDL_DestroyWindow(s_window);     s_window = NULL; }
    SDL_Quit();
}

/*
 * Fullscreen is the desktop's own mode, not a mode switch: the logical size
 * set at init letterboxes the game's 496x384 into whatever the screen is,
 * at its own aspect ratio, and the monitor never has to resync.
 */
/*
 * Keep the pointer on the game's screen. With several monitors a lightgun's
 * aim - or a mouse - wanders onto the next one, and a shot there misses the
 * game entirely. A grabbed pointer is held inside the window instead: a shot
 * past the edge lands on the window's edge, which is the black bars or the
 * Sinden border, and so reloads. SDL lets go while the window is unfocused,
 * so Alt+Tab still leaves. MODEL2_GRAB: unset grabs in fullscreen only,
 * 1 grabs in a window too, 0 never grabs.
 */

static void apply_grab(void)
{
    if (!s_window) return;
    bool full = platform_is_fullscreen();
    bool grab = s_grab_mode < 0 ? full : s_grab_mode != 0;
    SDL_SetWindowGrab(s_window, grab ? SDL_TRUE : SDL_FALSE);
}

void platform_toggle_fullscreen(void)
{
    if (!s_window) return;
    bool full = (SDL_GetWindowFlags(s_window) & SDL_WINDOW_FULLSCREEN_DESKTOP) != 0;
    SDL_SetWindowFullscreen(s_window, full ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
    apply_grab();
}

bool platform_is_fullscreen(void)
{
    return s_window &&
           (SDL_GetWindowFlags(s_window) & SDL_WINDOW_FULLSCREEN_DESKTOP) != 0;
}

/*
 * A Sinden lightgun finds the screen by a white border around the picture.
 * It goes outside the game's 496x384, not over its edges: the logical canvas
 * grows by the border on every side, the picture keeps all its pixels, and
 * the whole lot is letterboxed together. Aiming at the border is aiming off
 * the picture, which reloads, as the bars do.
 */
void platform_toggle_border(void)
{
    s_border = s_border ? 0 : s_border_width;
    apply_border();
}

bool platform_border_enabled(void)
{
    return s_border != 0;
}

/* The desktop pointer over the picture. A lightgun player aims down the
 * barrel and only sees an arrow in the way, so F9 hides it. It is hidden
 * only over the game's window, and the gun reads the position either way. */
void platform_toggle_cursor(void)
{
    SDL_ShowCursor(SDL_ShowCursor(SDL_QUERY) == SDL_ENABLE ? SDL_DISABLE : SDL_ENABLE);
}

bool platform_cursor_visible(void)
{
    return SDL_ShowCursor(SDL_QUERY) == SDL_ENABLE;
}

bool platform_poll_events(void)
{
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        switch (event.type) {
            case SDL_QUIT:
                return false;
            case SDL_WINDOWEVENT:
                /* Dragged onto a monitor with another refresh rate. */
                if (event.window.event == SDL_WINDOWEVENT_DISPLAY_CHANGED)
                    choose_pacing();
                break;
            case SDL_KEYDOWN: {
                SDL_Keycode k = event.key.keysym.sym;
                bool alt = (event.key.keysym.mod & KMOD_ALT) != 0;
                if (event.key.repeat)
                    break;
                if (k == SDLK_F11 || (alt && (k == SDLK_RETURN || k == SDLK_KP_ENTER))) {
                    platform_toggle_fullscreen();
                    break;
                }
                if (k == SDLK_F9) {
                    platform_toggle_cursor();
                    break;
                }
                if (k == SDLK_F10) {
                    platform_toggle_border();
                    break;
                }
                if (k == SDLK_MINUS || k == SDLK_KP_MINUS ||
                    k == SDLK_EQUALS || k == SDLK_KP_PLUS) {
                    bool up = k == SDLK_EQUALS || k == SDLK_KP_PLUS;
                    platform_set_volume(s_volume + (up ? 25 : -25));
                    printf("[platform] volume %d%%\n", s_volume);
                    fflush(stdout);
                    break;
                }
                /* Esc leaves fullscreen first, so it never quits a game the
                 * player only meant to put back in a window. */
                if (k == SDLK_ESCAPE) {
                    if (platform_is_fullscreen())
                        platform_toggle_fullscreen();
                    else
                        return false;
                }
                break;
            }
        }
    }
    return true;
}

static void pace_log(void)
{
    /* MODEL2_PACELOG=1: once a second, fields shown and how many field
     * periods apart their presents returned (1 is on time). */
    {
        static int on = -1;
        static uint64_t last, second;
        static int hist[6], n;
        if (on < 0) on = getenv("MODEL2_PACELOG") != NULL;
        if (on) {
            uint64_t now = SDL_GetPerformanceCounter();
            double f = (double)SDL_GetPerformanceFrequency();
            double per = 1.0 / (s_paced ? s_refresh_hz : 57.5);
            if (last) {
                int k = (int)((double)(now - last) / f / per + 0.5);
                hist[k < 0 ? 0 : k > 5 ? 5 : k]++;
            }
            last = now;
            n++;
            if (!second) second = now;
            if ((double)(now - second) / f >= 1.0) {
                printf("[pace] %d fields/s; gaps in field periods 0:%d 1:%d 2:%d 3:%d 4:%d 5+:%d; "
                       "audio queued %.0f ms\n",
                       n, hist[0], hist[1], hist[2], hist[3], hist[4], hist[5],
                       s_audio_dev ? SDL_GetQueuedAudioSize(s_audio_dev) / 4.0 / 44.1 : 0.0);
                fflush(stdout);
                memset(hist, 0, sizeof(hist));
                n = 0;
                second = now;
            }
        }
    }
}

void platform_present_frame(const uint8_t *framebuffer, int width, int height)
{
    if (s_gl && framebuffer) {
        int dw, dh;
        float ox, oy, ow, oh;
        SDL_GL_GetDrawableSize(s_window, &dw, &dh);
        picture_rect(dw, dh, &ox, &oy, &ow, &oh);
        render_gl_clear_window(dw, dh, 0);
        if (s_border) {
            render_gl_fill_rect((int)ox, (int)(dh - oy - oh), (int)ow, (int)oh, 1);
            float sc = ow / (float)(s_width + 2 * s_border);
            ox += s_border * sc; oy += s_border * sc;
            ow -= 2 * s_border * sc; oh -= 2 * s_border * sc;
        }
        render_gl_compose(framebuffer, video_get_front_layer(),
                          (int)(ox + 0.5f), (int)(dh - oy - oh + 0.5f),
                          (int)(ow + 0.5f), (int)(oh + 0.5f));
        SDL_GL_SwapWindow(s_window);
        pace_log();
        return;
    }
    if (!s_texture || !s_renderer || !framebuffer) return;

    SDL_UpdateTexture(s_texture, NULL, framebuffer, width * 4);
    {
        SDL_SetRenderDrawColor(s_renderer, 0, 0, 0, 255);
        SDL_RenderClear(s_renderer);
        if (s_border) {
            SDL_SetRenderDrawColor(s_renderer, 255, 255, 255, 255);
            SDL_RenderFillRect(s_renderer, NULL);
            SDL_Rect inner = { s_border, s_border, width, height };
            SDL_RenderCopy(s_renderer, s_texture, NULL, &inner);
        } else {
            SDL_RenderCopy(s_renderer, s_texture, NULL, NULL);
        }
        SDL_RenderPresent(s_renderer);
    }
    pace_log();
}

void platform_set_volume(int percent)
{
    s_volume = percent < 0 ? 0 : percent > 800 ? 800 : percent;
}

int platform_get_volume(void)
{
    return s_volume;
}

/*
 * Some games mix quietly - House of the Dead peaks near -18 dBFS, in MAME as
 * here, and the cabinet's amplifier made up the rest - so the volume can go
 * well past 100%. Past three quarters of full scale the gain gives way to a
 * soft knee instead of clipping: loud peaks round off rather than crackle.
 */
static int16_t apply_volume(int16_t in)
{
    const float knee = 24576.0f, room = 32767.0f - 24576.0f;
    float v = (float)in * (float)s_volume / 100.0f;
    float a = fabsf(v);
    if (a > knee) {
        float over = (a - knee) / room;
        a = knee + room * (over / (1.0f + over));
        v = v < 0 ? -a : a;
    }
    return (int16_t)v;
}

/*
 * Display pacing makes a field last one refresh instead of 1/57.5 s, so each
 * field's sound has to be squeezed to 44100/refresh samples. A linear
 * resampler does it, and its ratio is nudged by how much is queued - up to
 * half a percent either way - so a display that runs at 59.94 rather than
 * the 60 it reports, or a dropped vblank, never drains or floods the queue.
 */
static int resample(const int16_t *in, int n_in, int16_t *out, int max_out)
{
    static double pos = 0.0;                 /* into in[], carried over */
    const double target = 44100.0 * 0.05;    /* 50 ms queued */
    double queued = (double)SDL_GetQueuedAudioSize(s_audio_dev) / 4.0;
    double adjust = 1.0 + 0.005 * (target - queued) / target;
    if (adjust < 0.995) adjust = 0.995;
    if (adjust > 1.005) adjust = 1.005;
    double out_per_in = (44100.0 / s_refresh_hz) / (double)n_in * adjust;
    double step = 1.0 / out_per_in;
    int n = 0;
    while (pos < (double)n_in && n < max_out) {
        int i = (int)pos;
        double f = pos - i;
        for (int c = 0; c < 2; c++) {
            double a = in[i * 2 + c];
            double b = (i + 1 < n_in) ? in[(i + 1) * 2 + c] : in[i * 2 + c];
            out[n * 2 + c] = (int16_t)(a + (b - a) * f);
        }
        n++;
        pos += step;
    }
    pos -= (double)n_in;
    return n;
}

void platform_queue_audio(const int16_t *samples, int num_samples)
{
    if (s_audio_dev > 0 && samples && s_volume != 100) {
        static int16_t buf[8192];
        int n = num_samples * 2;
        if (n > (int)(sizeof(buf) / sizeof(buf[0]))) n = sizeof(buf) / sizeof(buf[0]);
        for (int i = 0; i < n; i++)
            buf[i] = apply_volume(samples[i]);
        samples = buf;
        num_samples = n / 2;
    }
    if (s_audio_dev > 0 && samples && s_paced) {
        static int16_t rs[8192];
        num_samples = resample(samples, num_samples, rs,
                               (int)(sizeof(rs) / sizeof(rs[0]) / 2));
        samples = rs;
    }
    if (s_audio_dev > 0 && samples) {
        /* A run faster than real time (MODEL2_FAST, or catching up after a
         * stall) would queue audio without bound and play it ever later.
         * Past a fifth of a second queued, drop the frame instead. */
        if (SDL_GetQueuedAudioSize(s_audio_dev) > 44100 / 5 * 2 * sizeof(int16_t))
            return;
        SDL_QueueAudio(s_audio_dev, samples, num_samples * 2 * sizeof(int16_t));
    }
}

/* MODEL2_FAST=1 runs the board as fast as the host can, for automated tests:
 * no vsync, no frame delay, and no wall-clock gate on the field boundary. A
 * run that takes four minutes of real time to reach attract mode takes a few
 * seconds, which is the difference between being able to bisect a boot and
 * not. Timing-dependent behaviour is not preserved - the game's own counters
 * still run in fields, but anything the host clock feeds is compressed. */
bool platform_fast_mode(void)
{
    static int fast = -1;
    if (fast < 0) {
        const char *e = getenv("MODEL2_FAST");
        fast = (e && atoi(e)) ? 1 : 0;
    }
    return fast != 0;
}

bool platform_display_paced(void)
{
    return s_paced;
}

/*
 * Fields run to the clock, at the field rate chosen in choose_pacing() -
 * 57.5 Hz, or the display's rate over a whole number of refreshes. Each
 * field's deadline is the last one plus a period, not "now" plus a period,
 * so the rate does not drift with when the field happened to end, and the
 * last millisecond or two is spun rather than slept, since SDL_Delay only
 * promises whole milliseconds and often oversleeps by one.
 *
 * This does not lean on vsync to pace anything. Whether a present waits for
 * the vblank is up to the driver and compositor - on one GNOME desktop it did
 * on the 60 Hz monitor and not on the 165 Hz one - and pacing by it ran the
 * game 15% fast there. Vsync only keeps the picture from tearing; at a whole
 * number of refreshes per field, frames land evenly anyway.
 */
void platform_frame_sync(void)
{
    if (platform_fast_mode())
        return;

    static uint64_t deadline;
    double freq = (double)SDL_GetPerformanceFrequency();
    double hz = s_paced ? s_refresh_hz : 57.5;
    uint64_t period = (uint64_t)(freq / hz);
    uint64_t now = SDL_GetPerformanceCounter();

    /* Fell more than two fields behind (a stall, a dragged window): start
     * counting again from now rather than racing to catch up. */
    if (!deadline || now > deadline + 2 * period)
        deadline = now;
    deadline += period;

    for (;;) {
        now = SDL_GetPerformanceCounter();
        if (now >= deadline) break;
        double left = (double)(deadline - now) / freq * 1000.0;
        if (left > 2.0) SDL_Delay((uint32_t)(left - 1.5));
    }
    s_frame_start = now;

    /* Whether the fields are keeping up, over two-second windows: two short
     * windows in a row - 95% of the rate or less, not a single hitch such as
     * a dragged window - and the GL renderer drops its scale a step. */
    {
        static uint64_t win_start;
        static int win_fields, short_windows;
        if (!win_start) win_start = now;
        win_fields++;
        double secs = (double)(now - win_start) / freq;
        if (secs >= 2.0) {
            if (win_fields < 0.95 * hz * secs) {
                if (++short_windows >= 2) {
                    render_gl_running_slow();
                    short_windows = 0;
                }
            } else {
                short_windows = 0;
            }
            win_start = now;
            win_fields = 0;
        }
    }
}

void platform_get_mouse(int *x, int *y, bool *left_button, bool *right_button,
                        bool *middle_button)
{
    int mx, my;
    uint32_t buttons = SDL_GetMouseState(&mx, &my);

    /* With the window unfocused the pointer is wherever the desktop left it,
     * which aims the lightgun somewhere arbitrary - and off-screen means
     * "reload" to this game. Park it in the centre instead, so a headless run
     * is repeatable. */
    if (!(SDL_GetWindowFlags(s_window) & SDL_WINDOW_MOUSE_FOCUS)) {
        if (x) *x = s_width / 2;
        if (y) *y = s_height / 2;
        if (left_button) *left_button = false;
        if (right_button) *right_button = false;
        if (middle_button) *middle_button = false;
        return;
    }

    /* Window to game coordinates, through the renderer's letterboxing: the
     * picture keeps its aspect ratio, so in a window of another shape - and
     * in fullscreen on any widescreen monitor - it does not fill the window,
     * and scaling by the window size alone aimed the gun off target. A point
     * in the bars lands outside 0..width, which the game reads as off-screen;
     * so does one on the Sinden border, which sits outside the picture. */
    float lx, ly;
    window_to_logical(mx, my, &lx, &ly);

    /* An absolute lightgun read directly (gun_evdev.c) says where it points
     * on what it sees as the screen. With the Sinden border on, that is the
     * bordered picture: the gun finds the screen by the border. Without it,
     * it is the window, which in fullscreen is the monitor. */
    {
        float u, v;
        if (gun_evdev_read(&u, &v)) {
            if (s_border) {
                lx = u * (float)(s_width + 2 * s_border);
                ly = v * (float)(s_height + 2 * s_border);
            } else {
                int ww, wh;
                SDL_GetWindowSize(s_window, &ww, &wh);
                window_to_logical((int)(u * ww), (int)(v * wh), &lx, &ly);
            }
        }
    }
    lx -= (float)s_border;
    ly -= (float)s_border;

    if (x) *x = (int)lx;
    if (y) *y = (int)ly;
    if (left_button)   *left_button   = (buttons & SDL_BUTTON_LMASK) != 0;
    if (right_button)  *right_button  = (buttons & SDL_BUTTON_RMASK) != 0;
    if (middle_button) *middle_button = (buttons & SDL_BUTTON_MMASK) != 0;
}

bool platform_key_pressed(int scancode)
{
    const uint8_t *state = SDL_GetKeyboardState(NULL);
    return state[scancode] != 0;
}
