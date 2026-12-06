/*
 * OpenGL renderer (the default; MODEL2_RENDERER=software turns it off).
 *
 * The 3D scene is drawn on the GPU at a multiple of the board's 496x384 from
 * the same polygon list the software rasterizer uses, with the rasterizer's
 * per-pixel rules - 4-bit texels through the luma and colour-translate RAM,
 * bilinear and trilinear filtering, the microtexture, the checkerboard
 * stipple and first-writer-wins coverage - done in a fragment shader. The
 * tilemaps stay in software at native resolution and are composited around
 * it, behind and in front, as video.c does.
 */
#ifndef MODEL2RECOMP_RENDER_GL_H
#define MODEL2RECOMP_RENDER_GL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Whether to use this renderer: MODEL2_RENDERER, else yes unless the video
 * driver is dummy; read once. */
bool render_gl_requested(void);
/* True once render_gl_init() has succeeded. */
bool render_gl_active(void);

/* Needs the window's GL context current. width/height: the board's picture. */
bool render_gl_init(int width, int height);
void render_gl_shutdown(void);

/* Per-polygon record the fragment shader reads: 5 ivec4s. */
#define RENDER_GL_POLY_INTS 20
typedef struct {
    float x, y;             /* projected, in board pixels, y down */
    float ooz, uoz, voz;    /* 1/z, u/z, v/z, affine in screen space */
} render_gl_vertex_t;

/* One field's scene: begin, a polygon at a time in draw order (the first to
 * cover a pixel keeps it), end. A field that does not begin keeps the last
 * scene, as the software rasterizer keeps its bitmap. */
void render_gl_begin_scene(void);
void render_gl_add_polygon(const render_gl_vertex_t *v, int nv,
                           const int32_t rec[RENDER_GL_POLY_INTS]);
void render_gl_end_scene(void);

/* Compose the back tilemaps (opaque RGBA), the scene and the front tilemaps
 * (RGBA, alpha 0 where nothing is drawn) into the window's rectangle at
 * (x, y, w, h), GL window coordinates. */
void render_gl_compose(const uint8_t *back, const uint8_t *front,
                       int x, int y, int w, int h);

/* Window-level fills around the picture (GL window coordinates): black or
 * white, for the bars and the Sinden border. */
void render_gl_clear_window(int w, int h, int white);
void render_gl_fill_rect(int x, int y, int w, int h, int white);

/* The same composition at the board's own size, read back as RGBX bytes,
 * for screenshots. */
const uint8_t *render_gl_readback(void);

/* The composed frame at the internal resolution, as a PPM. */
void render_gl_save_scaled_ppm(const char *path);

/* The game is falling behind real time: lower the automatic scale a step
 * (no effect with MODEL2_SCALE set, or at 1x). */
void render_gl_running_slow(void);

/* Internal resolution as a multiple of 496x384 (MODEL2_SCALE; 0 = fit the
 * window). */
int render_gl_scale(void);

#ifdef __cplusplus
}
#endif

#endif
