/*
 * OpenGL renderer: the 3D scene on the GPU at a multiple of the board's
 * resolution, and the frame composed around it. See render_gl.h.
 *
 * The fragment shader is geometry.c's fill_triangle and fetch_texel_bilinear
 * (from MAME's model2rd.ipp, BSD-3-Clause; see NOTICE) rewritten in GLSL,
 * operation for operation, so that at 1x it draws what the software renderer
 * draws. The pieces of state it needs live in buffer textures: both texture
 * RAMs as 32-bit words, the luma RAM, the colour-translate RAM, and a record
 * per polygon. Coverage is first-writer-wins, as the software rasterizer's
 * "already covered" test is: each polygon gets a depth one step further than
 * the last and the depth test keeps the nearest, and pixels the rasterizer
 * would skip - the checkerboard, translucent texels - are discarded before
 * they write depth. Above 1x the checkerboard is on output pixels (see
 * stipple_board).
 *
 * Functions are loaded through SDL_GL_GetProcAddress, so there is no loader
 * library to depend on.
 */
#include "model2recomp/render_gl.h"
#include "model2recomp/video.h"

#include <SDL.h>
#define GL_GLEXT_PROTOTYPES 0
#include <SDL_opengl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Loader ---- */

#define GLFUNCS(X) \
    X(PFNGLGENBUFFERSPROC, glGenBuffers) \
    X(PFNGLDELETEBUFFERSPROC, glDeleteBuffers) \
    X(PFNGLBINDBUFFERPROC, glBindBuffer) \
    X(PFNGLBUFFERDATAPROC, glBufferData) \
    X(PFNGLBUFFERSUBDATAPROC, glBufferSubData) \
    X(PFNGLTEXBUFFERPROC, glTexBuffer) \
    X(PFNGLACTIVETEXTUREPROC, glActiveTexture) \
    X(PFNGLGENFRAMEBUFFERSPROC, glGenFramebuffers) \
    X(PFNGLDELETEFRAMEBUFFERSPROC, glDeleteFramebuffers) \
    X(PFNGLBINDFRAMEBUFFERPROC, glBindFramebuffer) \
    X(PFNGLFRAMEBUFFERTEXTURE2DPROC, glFramebufferTexture2D) \
    X(PFNGLGENRENDERBUFFERSPROC, glGenRenderbuffers) \
    X(PFNGLDELETERENDERBUFFERSPROC, glDeleteRenderbuffers) \
    X(PFNGLBINDRENDERBUFFERPROC, glBindRenderbuffer) \
    X(PFNGLRENDERBUFFERSTORAGEPROC, glRenderbufferStorage) \
    X(PFNGLFRAMEBUFFERRENDERBUFFERPROC, glFramebufferRenderbuffer) \
    X(PFNGLCHECKFRAMEBUFFERSTATUSPROC, glCheckFramebufferStatus) \
    X(PFNGLCREATESHADERPROC, glCreateShader) \
    X(PFNGLSHADERSOURCEPROC, glShaderSource) \
    X(PFNGLCOMPILESHADERPROC, glCompileShader) \
    X(PFNGLGETSHADERIVPROC, glGetShaderiv) \
    X(PFNGLGETSHADERINFOLOGPROC, glGetShaderInfoLog) \
    X(PFNGLCREATEPROGRAMPROC, glCreateProgram) \
    X(PFNGLATTACHSHADERPROC, glAttachShader) \
    X(PFNGLLINKPROGRAMPROC, glLinkProgram) \
    X(PFNGLGETPROGRAMIVPROC, glGetProgramiv) \
    X(PFNGLGETPROGRAMINFOLOGPROC, glGetProgramInfoLog) \
    X(PFNGLUSEPROGRAMPROC, glUseProgram) \
    X(PFNGLGETUNIFORMLOCATIONPROC, glGetUniformLocation) \
    X(PFNGLUNIFORM1IPROC, glUniform1i) \
    X(PFNGLUNIFORM1IVPROC, glUniform1iv) \
    X(PFNGLUNIFORM2FPROC, glUniform2f) \
    X(PFNGLUNIFORM1FPROC, glUniform1f) \
    X(PFNGLGENVERTEXARRAYSPROC, glGenVertexArrays) \
    X(PFNGLBINDVERTEXARRAYPROC, glBindVertexArray) \
    X(PFNGLVERTEXATTRIBPOINTERPROC, glVertexAttribPointer) \
    X(PFNGLVERTEXATTRIBIPOINTERPROC, glVertexAttribIPointer) \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray) \
    X(PFNGLBINDATTRIBLOCATIONPROC, glBindAttribLocation) \
    X(PFNGLBINDFRAGDATALOCATIONPROC, glBindFragDataLocation)

#define DECLARE(type, name) static type p_##name;
GLFUNCS(DECLARE)
#undef DECLARE

/* Core 1.1 entry points: also loaded, so nothing links against libGL. */
typedef void (APIENTRY *PFN_VIEWPORT)(GLint, GLint, GLsizei, GLsizei);
typedef void (APIENTRY *PFN_SCISSOR)(GLint, GLint, GLsizei, GLsizei);
typedef void (APIENTRY *PFN_ENABLE)(GLenum);
typedef void (APIENTRY *PFN_CLEARCOLOR)(GLfloat, GLfloat, GLfloat, GLfloat);
typedef void (APIENTRY *PFN_CLEAR)(GLbitfield);
typedef void (APIENTRY *PFN_CLEARDEPTH)(GLdouble);
typedef void (APIENTRY *PFN_DEPTHFUNC)(GLenum);
typedef void (APIENTRY *PFN_DEPTHMASK)(GLboolean);
typedef void (APIENTRY *PFN_BLENDFUNC)(GLenum, GLenum);
typedef void (APIENTRY *PFN_DRAWARRAYS)(GLenum, GLint, GLsizei);
typedef void (APIENTRY *PFN_GENTEXTURES)(GLsizei, GLuint *);
typedef void (APIENTRY *PFN_DELETETEXTURES)(GLsizei, const GLuint *);
typedef void (APIENTRY *PFN_BINDTEXTURE)(GLenum, GLuint);
typedef void (APIENTRY *PFN_TEXIMAGE2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void *);
typedef void (APIENTRY *PFN_TEXSUBIMAGE2D)(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void *);
typedef void (APIENTRY *PFN_TEXPARAMETERI)(GLenum, GLenum, GLint);
typedef void (APIENTRY *PFN_READPIXELS)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void *);
typedef void (APIENTRY *PFN_PIXELSTOREI)(GLenum, GLint);
typedef GLenum (APIENTRY *PFN_GETERROR)(void);
typedef const GLubyte *(APIENTRY *PFN_GETSTRING)(GLenum);

static PFN_VIEWPORT p_glViewport;
static PFN_SCISSOR p_glScissor;
static PFN_ENABLE p_glEnable, p_glDisable;
static PFN_CLEARCOLOR p_glClearColor;
static PFN_CLEAR p_glClear;
static PFN_CLEARDEPTH p_glClearDepth;
static PFN_DEPTHFUNC p_glDepthFunc;
static PFN_DEPTHMASK p_glDepthMask;
static PFN_BLENDFUNC p_glBlendFunc;
static PFN_DRAWARRAYS p_glDrawArrays;
static PFN_GENTEXTURES p_glGenTextures;
static PFN_DELETETEXTURES p_glDeleteTextures;
static PFN_BINDTEXTURE p_glBindTexture;
static PFN_TEXIMAGE2D p_glTexImage2D;
static PFN_TEXSUBIMAGE2D p_glTexSubImage2D;
static PFN_TEXPARAMETERI p_glTexParameteri;
static PFN_READPIXELS p_glReadPixels;
static PFN_PIXELSTOREI p_glPixelStorei;
static PFN_GETERROR p_glGetError;
static PFN_GETSTRING p_glGetString;

static bool load_gl(void)
{
    bool ok = true;
#define LOAD(type, name) \
    if (!(p_##name = (type)SDL_GL_GetProcAddress(#name))) { \
        fprintf(stderr, "[gl] missing %s\n", #name); ok = false; }
    GLFUNCS(LOAD)
    LOAD(PFN_VIEWPORT, glViewport)
    LOAD(PFN_SCISSOR, glScissor)
    LOAD(PFN_ENABLE, glEnable)
    LOAD(PFN_ENABLE, glDisable)
    LOAD(PFN_CLEARCOLOR, glClearColor)
    LOAD(PFN_CLEAR, glClear)
    LOAD(PFN_CLEARDEPTH, glClearDepth)
    LOAD(PFN_DEPTHFUNC, glDepthFunc)
    LOAD(PFN_DEPTHMASK, glDepthMask)
    LOAD(PFN_BLENDFUNC, glBlendFunc)
    LOAD(PFN_DRAWARRAYS, glDrawArrays)
    LOAD(PFN_GENTEXTURES, glGenTextures)
    LOAD(PFN_DELETETEXTURES, glDeleteTextures)
    LOAD(PFN_BINDTEXTURE, glBindTexture)
    LOAD(PFN_TEXIMAGE2D, glTexImage2D)
    LOAD(PFN_TEXSUBIMAGE2D, glTexSubImage2D)
    LOAD(PFN_TEXPARAMETERI, glTexParameteri)
    LOAD(PFN_READPIXELS, glReadPixels)
    LOAD(PFN_PIXELSTOREI, glPixelStorei)
    LOAD(PFN_GETERROR, glGetError)
    LOAD(PFN_GETSTRING, glGetString)
#undef LOAD
    return ok;
}

/* ---- Shaders ---- */

static const char *SCENE_VS =
    "in vec2 a_pos;\n"
    "in vec3 a_tex;\n"          /* 1/z, u/z, v/z */
    "in float a_depth;\n"
    "in int a_poly;\n"
    "uniform vec2 u_size;\n"    /* the board's picture, 496x384 */
    "noperspective out vec3 v_tex;\n"
    "flat out int v_poly;\n"
    "void main() {\n"
    "    v_tex = a_tex;\n"
    "    v_poly = a_poly;\n"
    "    gl_Position = vec4(a_pos.x / u_size.x * 2.0 - 1.0,\n"
    "                       1.0 - a_pos.y / u_size.y * 2.0,\n"
    "                       a_depth * 2.0 - 1.0, 1.0);\n"
    "}\n";

static const char *SCENE_FS =
    "noperspective in vec3 v_tex;\n"
    "flat in int v_poly;\n"
    "uniform usamplerBuffer u_tex0, u_tex1;\n"   /* texture RAM, 32-bit words */
    "uniform usamplerBuffer u_luma;\n"            /* luma RAM, bytes */
    "uniform usamplerBuffer u_xlat;\n"            /* colour translate, 16-bit */
    "uniform isamplerBuffer u_polys;\n"           /* 5 ivec4 per polygon */
    "uniform int u_gamma[256];\n"
    "uniform float u_scale;\n"
    "uniform float u_height;\n"
    "uniform float u_stipple;\n"                /* checkerboard cell, in FBO pixels */
    "out vec4 o_color;\n"
    "\n"
    "/* Per-polygon state, as geometry.c's shading_t. */\n"
    "int ramp_r, ramp_g, ramp_b, lumabase, poly_luma, flags;\n"
    "uint texwidth, texheight, texx, texy, utexx, utexy;\n"
    "int texlod, max_level, sheet0, utexminlod;\n"
    "\n"
    "uint word(int sheet, uint i) {\n"
    "    return sheet == 0 ? texelFetch(u_tex0, int(i)).r : texelFetch(u_tex1, int(i)).r;\n"
    "}\n"
    "\n"
    "uint get_texel(uint base_x, uint base_y, int x, int y, int sheet) {\n"
    "    int x2 = int(base_x) + x;\n"
    "    int y2 = int(base_y) + y;\n"
    "    if (x2 >= 1024) { x2 -= 1024; y2 ^= 1024; }\n"
    "    uint offset = (uint(y2) / 2u) * 512u + uint(x2) / 2u;\n"
    "    uint texel = word(sheet, offset >> 1);\n"
    "    if ((offset & 1u) != 0u) texel >>= 16;\n"
    "    if ((y & 1) == 0) texel >>= 8;\n"
    "    if ((x & 1) == 0) texel >>= 4;\n"
    "    return texel & 15u;\n"
    "}\n"
    "\n"
    "uint texel_lerp(uint x, uint y, uint a) {\n"
    "    return (x + (((y - x) * a) >> 8)) & 0x00FF00FFu;\n"
    "}\n"
    "\n"
    "const int LOG2T[128] = int[128](\n"
    "      0,   2,   5,   8,  11,  14,  16,  19,  22,  25,  27,  30,  33,  35,  38,  40,\n"
    "     43,  46,  48,  51,  53,  56,  58,  61,  63,  65,  68,  70,  73,  75,  77,  80,\n"
    "     82,  84,  87,  89,  91,  93,  96,  98, 100, 102, 104, 106, 109, 111, 113, 115,\n"
    "    117, 119, 121, 123, 125, 127, 129, 132, 134, 136, 138, 140, 141, 143, 145, 147,\n"
    "    149, 151, 153, 155, 157, 159, 161, 162, 164, 166, 168, 170, 172, 173, 175, 177,\n"
    "    179, 181, 182, 184, 186, 188, 189, 191, 193, 194, 196, 198, 200, 201, 203, 205,\n"
    "    206, 208, 209, 211, 213, 214, 216, 218, 219, 221, 222, 224, 225, 227, 229, 230,\n"
    "    232, 233, 235, 236, 238, 239, 241, 242, 244, 245, 247, 248, 250, 251, 253, 254);\n"
    "\n"
    "int fast_log2(float value) {\n"
    "    if (value < 0.0) return 0;\n"
    "#if __VERSION__ >= 330\n"
    "    uint ival = floatBitsToUint(value) >> 16;\n"
    "    return ((int(ival >> 7) - 127) << 8) | LOG2T[ival & 127u];\n"
    "#else\n"
    /* GLSL 1.40 has no bit cast. The same two fields - the exponent and the
     * mantissa's top seven bits - come out exactly from arithmetic: log2's
     * guess at the exponent is checked against exp2 either side, and
     * dividing by a power of two and scaling by 128 are exact. */
    "    if (value == 0.0) return (-127 << 8) | LOG2T[0];\n"
    "    int e = int(floor(log2(value)));\n"
    "    if (exp2(float(e)) > value) e--;\n"
    "    if (exp2(float(e + 1)) <= value) e++;\n"
    "    int m = int((value / exp2(float(e)) - 1.0) * 128.0);\n"
    "    return (e << 8) | LOG2T[m];\n"
    "#endif\n"
    "}\n"
    "\n"
    "uint fetch(int miplevel, int u, int v) {\n"
    "    uint tw, th, tx, ty; int sheet;\n"
    "    if (miplevel < 0) {\n"
    "        tw = 128u; th = 128u; tx = utexx; ty = utexy; sheet = 1 - sheet0;\n"
    "        u <<= (1 << utexminlod);\n"
    "        v <<= (1 << utexminlod);\n"
    "    } else {\n"
    "        tw = texwidth >> miplevel; th = texheight >> miplevel;\n"
    "        tx = ((texx - 2048u) >> miplevel) & 2047u;\n"
    "        ty = ((texy - 1024u) >> miplevel) & 1023u;\n"
    "        sheet = ((miplevel & 1) == 0) ? sheet0 : 1 - sheet0;\n"
    "        u >>= miplevel; v >>= miplevel;\n"
    "    }\n"
    "    bool mirrorx = (flags & 8) != 0, mirrory = (flags & 16) != 0;\n"
    "    bool wrapx = (flags & 32) != 0, wrapy = (flags & 64) != 0;\n"
    "    bool translucent = (flags & 2) != 0;\n"
    "    if (mirrorx && (u & int(tw << 8)) != 0) u = ~u;\n"
    "    if (mirrory && (v & int(th << 8)) != 0) v = ~v;\n"
    "    u -= 0x80; v -= 0x80;\n"
    "    uint ufrac = uint(u) & 0xFFu, vfrac = uint(v) & 0xFFu;\n"
    "    uint u0 = uint(u >> 8) & (tw - 1u);\n"
    "    uint u1 = (u0 + 1u) & (tw - 1u);\n"
    "    uint v0 = uint(v >> 8) & (th - 1u);\n"
    "    uint v1 = (v0 + 1u) & (th - 1u);\n"
    "    if (!wrapx && u1 == 0u) {\n"
    "        if (ufrac >= 0x80u) { u0 = u1; u1++; ufrac = 0u; }\n"
    "        else { u1 = u0; u0--; ufrac = 0x100u; }\n"
    "    }\n"
    "    if (!wrapy && v1 == 0u) {\n"
    "        if (vfrac >= 0x80u) { v0 = 0u; v1++; vfrac = 0u; }\n"
    "        else { v1 = v0; v0--; vfrac = 0x100u; }\n"
    "    }\n"
    "    uint t00 = get_texel(tx, ty, int(u0), int(v0), sheet) << 4;\n"
    "    uint t01 = get_texel(tx, ty, int(u1), int(v0), sheet) << 4;\n"
    "    uint t10 = get_texel(tx, ty, int(u0), int(v1), sheet) << 4;\n"
    "    uint t11 = get_texel(tx, ty, int(u1), int(v1), sheet) << 4;\n"
    "    if (translucent) {\n"
    "        if (t00 != 0xF0u) t00 |= 0x00800000u;\n"
    "        if (t01 != 0xF0u) t01 |= 0x00800000u;\n"
    "        if (t10 != 0xF0u) t10 |= 0x00800000u;\n"
    "        if (t11 != 0xF0u) t11 |= 0x00800000u;\n"
    "        if (t00 == 0xF0u) t00 = t01 & 0xFFu;\n"
    "        if (t01 == 0xF0u) t01 = t00 & 0xFFu;\n"
    "        if (t10 == 0xF0u) t10 = t11 & 0xFFu;\n"
    "        if (t11 == 0xF0u) t11 = t10 & 0xFFu;\n"
    "    }\n"
    "    uint t0x = texel_lerp(t00, t01, ufrac);\n"
    "    uint t1x = texel_lerp(t10, t11, ufrac);\n"
    "    if (translucent) {\n"
    "        if (t0x == 0xF0u) t0x = t1x & 0xFFu;\n"
    "        if (t1x == 0xF0u) t1x = t0x & 0xFFu;\n"
    "    }\n"
    "    return texel_lerp(t0x, t1x, vfrac);\n"
    "}\n"
    "\n"
    "vec4 shade(uint luma) {\n"
    "    if (luma > 0x3Fu) luma = 0x3Fu;\n"
    "    int r = u_gamma[texelFetch(u_xlat, ramp_r + int(luma)).r & 0xFFu];\n"
    "    int g = u_gamma[texelFetch(u_xlat, ramp_g + int(luma)).r & 0xFFu];\n"
    "    int b = u_gamma[texelFetch(u_xlat, ramp_b + int(luma)).r & 0xFFu];\n"
    "    return vec4(float(r), float(g), float(b), 255.0) / 255.0;\n"
    "}\n"
    "\n"
    "void main() {\n"
    "    int base = v_poly * 5;\n"
    "    ivec4 r0 = texelFetch(u_polys, base + 0);\n"
    "    ivec4 r1 = texelFetch(u_polys, base + 1);\n"
    "    ivec4 r2 = texelFetch(u_polys, base + 2);\n"
    "    ivec4 r3 = texelFetch(u_polys, base + 3);\n"
    "    ivec4 r4 = texelFetch(u_polys, base + 4);\n"
    "    ramp_r = r0.x; ramp_g = r0.y; ramp_b = r0.z; lumabase = r0.w;\n"
    "    poly_luma = r1.x; flags = r1.y; texwidth = uint(r1.z); texheight = uint(r1.w);\n"
    "    texx = uint(r2.x); texy = uint(r2.y); utexx = uint(r2.z); utexy = uint(r2.w);\n"
    "    texlod = r3.x; max_level = r3.y; sheet0 = r3.z; utexminlod = r3.w;\n"
    "\n"
    "    /* The board pixel this fragment falls in, y down. */\n"
    "    vec2 p = vec2(gl_FragCoord.x, u_height * u_scale - gl_FragCoord.y) / u_scale;\n"
    "    int ix = int(floor(p.x)), iy = int(floor(p.y));\n"
    "    if (ix < r4.x || ix >= r4.y || iy < r4.z || iy >= r4.w) discard;\n"
    "    if ((flags & 4) != 0) {\n"
    "        ivec2 c = ivec2(floor(p * u_scale / u_stipple));\n"
    "        if (((c.x ^ c.y) & 1) == 0) discard;\n"
    "    }\n"
    "\n"
    "    if ((flags & 1) == 0) { o_color = shade(uint(poly_luma) >> 2); return; }\n"
    "\n"
    "    float ooz = v_tex.x;\n"
    "    if (ooz <= 0.0) discard;\n"
    "    float z = 1.0 / ooz;\n"
    "    int mml = -texlod + fast_log2(z);\n"
    "    int level = mml >> 7;\n"
    "    if (level < 0) level = 0;\n"
    "    if (level > max_level) level = max_level;\n"
    "    int u = int(v_tex.y * z * 256.0);\n"
    "    int v = int(v_tex.z * z * 256.0);\n"
    "    uint t = fetch(level, u, v);\n"
    "    if (mml > 0 && level < max_level) {\n"
    "        uint t2 = fetch(level + 1, u, v);\n"
    "        t = texel_lerp(t, t2, uint((mml & 127) << 1));\n"
    "    } else if ((flags & 128) != 0 && mml < 0) {\n"
    "        int frac = (-mml) >> utexminlod;\n"
    "        uint t2 = fetch(-1, u, v);\n"
    "        if (frac > 127) frac = 127;\n"
    "        t = texel_lerp(t, t2, uint(frac));\n"
    "    }\n"
    "    if ((flags & 2) != 0) {\n"
    "        if (t < 0x00400000u) discard;\n"
    "        t &= 0xFFu;\n"
    "    }\n"
    "    uint lr = texelFetch(u_luma, int((uint(lumabase) + (t >> 1)) & 0x7FFFu)).r;\n"
    "    o_color = shade(lr * uint(poly_luma) / 256u);\n"
    "}\n";

static const char *QUAD_VS =
    "in vec2 a_pos;\n"
    "out vec2 v_uv;\n"
    "void main() {\n"
    "    v_uv = vec2(a_pos.x, 1.0 - a_pos.y);\n"
    "    gl_Position = vec4(a_pos * 2.0 - 1.0, 0.0, 1.0);\n"
    "}\n";

static const char *QUAD_FS =
    "in vec2 v_uv;\n"
    "uniform sampler2D u_img;\n"
    "uniform int u_flip;\n"      /* the scene FBO is already bottom-up */
    "out vec4 o_color;\n"
    "void main() {\n"
    "    vec2 uv = u_flip != 0 ? vec2(v_uv.x, 1.0 - v_uv.y) : v_uv;\n"
    "    vec4 c = texture(u_img, uv);\n"
    "    if (c.a < 0.5) discard;\n"
    "    o_color = vec4(c.rgb, 1.0);\n"
    "}\n";

/* ---- State ---- */

static bool s_active;
static int  s_w, s_h;               /* board picture */
static int  s_scale = 1, s_want_scale = 1, s_fixed_scale;
static int  s_scale_cap = 8;   /* lowered by render_gl_running_slow() */

static GLuint s_scene_prog, s_quad_prog;
static GLuint s_vao, s_vbo, s_quad_vao, s_quad_vbo;
static GLuint s_buf[5], s_btex[5];  /* tex0, tex1, luma, xlat, polys */
static GLuint s_fbo, s_fbo_color, s_fbo_depth;
static GLuint s_native_fbo, s_native_color;
static GLuint s_back_tex, s_front_tex;
static GLint  s_u_size, s_u_scale, s_u_height, s_u_gamma, s_u_flip, s_u_stipple;

typedef struct {
    float x, y, ooz, uoz, voz, depth;
    int32_t poly;
} gl_vertex_t;

static gl_vertex_t *s_verts;
static size_t s_nverts, s_cap_verts;
static int32_t *s_polys;
static size_t s_npolys, s_cap_polys;

static uint8_t *s_readback;
static const uint8_t *s_last_back, *s_last_front;

/*
 * The checkerboard is the board's 50% transparency: every other pixel of the
 * polygon is skipped. At a higher scale it is done on output pixels, a
 * finer weave that reads as see-through as the original did on a CRT; at
 * 1x the two are the same. MODEL2_STIPPLE=board keeps it on the board's own
 * grid, a checker of scale x scale cells.
 */
static bool stipple_board(void)
{
    static int b = -1;
    if (b < 0) {
        const char *e = getenv("MODEL2_STIPPLE");
        b = (e && !strcmp(e, "board")) ? 1 : 0;
    }
    return b != 0;
}

bool render_gl_requested(void)
{
    static int want = -1;
    if (want < 0) {
        /* The default, except under SDL's dummy video driver (headless runs
         * and the corpus sweep), which has no GL; MODEL2_RENDERER=software
         * (or anything but gl) keeps the software rasterizer. */
        const char *e = getenv("MODEL2_RENDERER");
        const char *drv = getenv("SDL_VIDEODRIVER");
        if (e && *e) want = !strcmp(e, "gl");
        else want = !(drv && !strcmp(drv, "dummy"));
    }
    return want != 0;
}

bool render_gl_active(void) { return s_active; }

/*
 * The automatic scale is the smallest multiple that covers the picture, which
 * is more than some GPUs can draw in a field: a Raspberry Pi 5 manages 2x at
 * 74 fields/s and 3x at 41, against the 57.5 the game needs. When the game
 * keeps falling behind, platform_frame_sync() says so and the scale comes
 * down a step, for the rest of the run. MODEL2_SCALE fixes the scale and
 * turns this off.
 */
void render_gl_running_slow(void)
{
    if (!s_active || s_fixed_scale || s_scale <= 1 || s_scale_cap < s_scale) return;
    s_scale_cap = s_scale - 1;
    s_want_scale = s_scale_cap;
    printf("[gl] Falling behind at %dx; dropping to %dx\n", s_scale, s_scale_cap);
}
int render_gl_scale(void) { return s_scale; }

/*
 * The shaders are written to GLSL 1.40 - OpenGL 3.1 - and nothing later:
 * buffer textures, integer textures, texelFetch, flat and noperspective are
 * all there. A 3.3 context gets "#version 330 core" in front of them, which
 * changes nothing they do; a 3.1 one, which is what the Raspberry Pi 5's
 * V3D driver offers, gets "#version 140".
 */
static const char *s_glsl_version = "#version 330 core\n";

static GLuint compile(GLenum type, const char *src)
{
    GLuint sh = p_glCreateShader(type);
    const char *srcs[2] = { s_glsl_version, src };
    p_glShaderSource(sh, 2, srcs, NULL);
    p_glCompileShader(sh);
    GLint ok = 0;
    p_glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        p_glGetShaderInfoLog(sh, sizeof(log), NULL, log);
        fprintf(stderr, "[gl] shader: %s\n", log);
        return 0;
    }
    return sh;
}

static GLuint link(const char *vs, const char *fs, const char **attrs, int nattrs)
{
    GLuint v = compile(GL_VERTEX_SHADER, vs), f = compile(GL_FRAGMENT_SHADER, fs);
    if (!v || !f) return 0;
    GLuint p = p_glCreateProgram();
    p_glAttachShader(p, v);
    p_glAttachShader(p, f);
    for (int i = 0; i < nattrs; i++)
        p_glBindAttribLocation(p, (GLuint)i, attrs[i]);
    p_glBindFragDataLocation(p, 0, "o_color");
    p_glLinkProgram(p);
    GLint ok = 0;
    p_glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[4096];
        p_glGetProgramInfoLog(p, sizeof(log), NULL, log);
        fprintf(stderr, "[gl] link: %s\n", log);
        return 0;
    }
    return p;
}

static void make_buffer_texture(int i, GLenum fmt, size_t bytes)
{
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[i]);
    p_glBufferData(GL_TEXTURE_BUFFER, (GLsizeiptr)bytes, NULL, GL_DYNAMIC_DRAW);
    p_glBindTexture(GL_TEXTURE_BUFFER, s_btex[i]);
    p_glTexBuffer(GL_TEXTURE_BUFFER, fmt, s_buf[i]);
}

static GLuint make_tex2d(int w, int h, GLint filter)
{
    GLuint t;
    p_glGenTextures(1, &t);
    p_glBindTexture(GL_TEXTURE_2D, t);
    p_glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    p_glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    p_glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
    p_glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    p_glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return t;
}

/* The scene's framebuffer at the current scale. */
static void make_scene_fbo(void)
{
    if (s_fbo) {
        p_glDeleteFramebuffers(1, &s_fbo);
        p_glDeleteTextures(1, &s_fbo_color);
        p_glDeleteRenderbuffers(1, &s_fbo_depth);
    }
    int w = s_w * s_scale, h = s_h * s_scale;
    s_fbo_color = make_tex2d(w, h, GL_LINEAR);
    p_glGenRenderbuffers(1, &s_fbo_depth);
    p_glBindRenderbuffer(GL_RENDERBUFFER, s_fbo_depth);
    p_glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    p_glGenFramebuffers(1, &s_fbo);
    p_glBindFramebuffer(GL_FRAMEBUFFER, s_fbo);
    p_glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s_fbo_color, 0);
    p_glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, s_fbo_depth);
    if (p_glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        fprintf(stderr, "[gl] scene framebuffer incomplete at %dx\n", s_scale);
    p_glClearColor(0, 0, 0, 0);
    p_glClear(GL_COLOR_BUFFER_BIT);
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);
    printf("[gl] 3D at %dx%d (%dx)\n", w, h, s_scale);
}

bool render_gl_init(int width, int height)
{
    if (!load_gl()) return false;
    s_w = width;
    s_h = height;

    {
        const char *e = getenv("MODEL2_SCALE");
        s_fixed_scale = e ? atoi(e) : 0;
        if (s_fixed_scale < 0) s_fixed_scale = 0;
        if (s_fixed_scale > 8) s_fixed_scale = 8;
        s_scale = s_want_scale = s_fixed_scale ? s_fixed_scale : 1;
    }

    {
        int maj = 0, min = 0;
        const char *v = (const char *)p_glGetString(GL_VERSION);
        if (!v || sscanf(v, "%d.%d", &maj, &min) != 2 || maj < 3 || (maj == 3 && min < 1)) {
            fprintf(stderr, "[gl] OpenGL %s; 3.1 or later is needed\n", v ? v : "?");
            return false;
        }
        if (maj == 3 && min < 3)
            s_glsl_version = "#version 140\n";
    }

    static const char *scene_attrs[] = { "a_pos", "a_tex", "a_depth", "a_poly" };
    static const char *quad_attrs[] = { "a_pos" };
    s_scene_prog = link(SCENE_VS, SCENE_FS, scene_attrs, 4);
    s_quad_prog = link(QUAD_VS, QUAD_FS, quad_attrs, 1);
    if (!s_scene_prog || !s_quad_prog) return false;

    p_glUseProgram(s_scene_prog);
    s_u_size = p_glGetUniformLocation(s_scene_prog, "u_size");
    s_u_scale = p_glGetUniformLocation(s_scene_prog, "u_scale");
    s_u_height = p_glGetUniformLocation(s_scene_prog, "u_height");
    s_u_stipple = p_glGetUniformLocation(s_scene_prog, "u_stipple");
    s_u_gamma = p_glGetUniformLocation(s_scene_prog, "u_gamma");
    p_glUniform1i(p_glGetUniformLocation(s_scene_prog, "u_tex0"), 0);
    p_glUniform1i(p_glGetUniformLocation(s_scene_prog, "u_tex1"), 1);
    p_glUniform1i(p_glGetUniformLocation(s_scene_prog, "u_luma"), 2);
    p_glUniform1i(p_glGetUniformLocation(s_scene_prog, "u_xlat"), 3);
    p_glUniform1i(p_glGetUniformLocation(s_scene_prog, "u_polys"), 4);
    {
        const uint8_t *gam = geo_get_gamma();
        GLint g[256];
        for (int i = 0; i < 256; i++) g[i] = gam[i];
        p_glUniform1iv(s_u_gamma, 256, g);
    }
    p_glUseProgram(s_quad_prog);
    p_glUniform1i(p_glGetUniformLocation(s_quad_prog, "u_img"), 0);
    s_u_flip = p_glGetUniformLocation(s_quad_prog, "u_flip");

    p_glGenBuffers(5, s_buf);
    p_glGenTextures(5, s_btex);
    make_buffer_texture(0, GL_R32UI, 0x200000);
    make_buffer_texture(1, GL_R32UI, 0x200000);
    make_buffer_texture(2, GL_R8UI, 0x8000);
    make_buffer_texture(3, GL_R16UI, 0xC000);
    make_buffer_texture(4, GL_RGBA32I, 16);

    p_glGenVertexArrays(1, &s_vao);
    p_glBindVertexArray(s_vao);
    p_glGenBuffers(1, &s_vbo);
    p_glBindBuffer(GL_ARRAY_BUFFER, s_vbo);
    p_glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(gl_vertex_t), (void *)0);
    p_glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(gl_vertex_t), (void *)(2 * sizeof(float)));
    p_glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(gl_vertex_t), (void *)(5 * sizeof(float)));
    p_glVertexAttribIPointer(3, 1, GL_INT, sizeof(gl_vertex_t), (void *)(6 * sizeof(float)));
    for (int i = 0; i < 4; i++) p_glEnableVertexAttribArray((GLuint)i);

    {
        static const float quad[] = { 0, 0, 1, 0, 0, 1, 1, 1 };
        p_glGenVertexArrays(1, &s_quad_vao);
        p_glBindVertexArray(s_quad_vao);
        p_glGenBuffers(1, &s_quad_vbo);
        p_glBindBuffer(GL_ARRAY_BUFFER, s_quad_vbo);
        p_glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
        p_glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void *)0);
        p_glEnableVertexAttribArray(0);
    }
    p_glBindVertexArray(0);

    s_back_tex = make_tex2d(s_w, s_h, GL_NEAREST);
    s_front_tex = make_tex2d(s_w, s_h, GL_NEAREST);

    s_native_color = make_tex2d(s_w, s_h, GL_NEAREST);
    p_glGenFramebuffers(1, &s_native_fbo);
    p_glBindFramebuffer(GL_FRAMEBUFFER, s_native_fbo);
    p_glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s_native_color, 0);
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);

    make_scene_fbo();

    s_readback = (uint8_t *)malloc((size_t)s_w * s_h * 4);

    GLenum err = p_glGetError();
    if (err != GL_NO_ERROR) {
        fprintf(stderr, "[gl] init error 0x%X\n", err);
        return false;
    }
    printf("[gl] OpenGL renderer: %s (%s)\n", (const char *)p_glGetString(GL_RENDERER),
           (const char *)p_glGetString(GL_VERSION));
    s_active = true;
    return true;
}

void render_gl_shutdown(void)
{
    s_active = false;
    free(s_verts); s_verts = NULL; s_cap_verts = s_nverts = 0;
    free(s_polys); s_polys = NULL; s_cap_polys = s_npolys = 0;
    free(s_readback); s_readback = NULL;
}

/* ---- Scene ---- */

void render_gl_begin_scene(void)
{
    s_nverts = 0;
    s_npolys = 0;
}

void render_gl_add_polygon(const render_gl_vertex_t *v, int nv,
                           const int32_t rec[RENDER_GL_POLY_INTS])
{
    if (nv < 3) return;
    if (s_npolys + 1 > s_cap_polys) {
        s_cap_polys = s_cap_polys ? s_cap_polys * 2 : 4096;
        s_polys = (int32_t *)realloc(s_polys, s_cap_polys * RENDER_GL_POLY_INTS * sizeof(int32_t));
    }
    size_t need = s_nverts + (size_t)(nv - 2) * 3;
    if (need > s_cap_verts) {
        while (need > s_cap_verts) s_cap_verts = s_cap_verts ? s_cap_verts * 2 : 16384;
        s_verts = (gl_vertex_t *)realloc(s_verts, s_cap_verts * sizeof(gl_vertex_t));
    }
    int32_t id = (int32_t)s_npolys;
    memcpy(s_polys + s_npolys * RENDER_GL_POLY_INTS, rec, RENDER_GL_POLY_INTS * sizeof(int32_t));
    s_npolys++;

    for (int i = 1; i + 1 < nv; i++) {
        const render_gl_vertex_t *tri[3] = { &v[0], &v[i], &v[i + 1] };
        for (int k = 0; k < 3; k++) {
            gl_vertex_t *o = &s_verts[s_nverts++];
            o->x = tri[k]->x; o->y = tri[k]->y;
            o->ooz = tri[k]->ooz; o->uoz = tri[k]->uoz; o->voz = tri[k]->voz;
            o->depth = 0.0f;   /* set in end_scene, once the count is known */
            o->poly = id;
        }
    }
}

void render_gl_end_scene(void)
{
    if (!s_active) return;

    if (s_want_scale != s_scale) {
        s_scale = s_want_scale;
        make_scene_fbo();
    }

    /* Draw order to depth: the first polygon nearest. */
    float step = 1.0f / (float)(s_npolys + 2);
    for (size_t i = 0; i < s_nverts; i++)
        s_verts[i].depth = (float)(s_verts[i].poly + 1) * step;

    /* State the shader reads. The texture RAMs are 2MB each; only what the
     * game changed would be enough, but this is well within a frame. */
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[0]);
    p_glBufferSubData(GL_TEXTURE_BUFFER, 0, 0x200000, video_get_texture_ram(0));
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[1]);
    p_glBufferSubData(GL_TEXTURE_BUFFER, 0, 0x200000, video_get_texture_ram(1));
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[2]);
    p_glBufferSubData(GL_TEXTURE_BUFFER, 0, 0x8000, video_get_lumaram());
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[3]);
    p_glBufferSubData(GL_TEXTURE_BUFFER, 0, 0xC000, video_get_colorxlat());
    p_glBindBuffer(GL_TEXTURE_BUFFER, s_buf[4]);
    p_glBufferData(GL_TEXTURE_BUFFER,
                   (GLsizeiptr)((s_npolys ? s_npolys : 1) * RENDER_GL_POLY_INTS * sizeof(int32_t)),
                   s_npolys ? s_polys : NULL, GL_STREAM_DRAW);
    p_glBindBuffer(GL_TEXTURE_BUFFER, 0);

    p_glBindFramebuffer(GL_FRAMEBUFFER, s_fbo);
    p_glViewport(0, 0, s_w * s_scale, s_h * s_scale);
    p_glDisable(GL_SCISSOR_TEST);
    p_glDisable(GL_BLEND);
    p_glClearColor(0, 0, 0, 0);
    p_glClearDepth(1.0);
    p_glDepthMask(GL_TRUE);
    p_glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (s_nverts) {
        p_glEnable(GL_DEPTH_TEST);
        p_glDepthFunc(GL_LESS);
        p_glUseProgram(s_scene_prog);
        p_glUniform2f(s_u_size, (float)s_w, (float)s_h);
        p_glUniform1f(s_u_scale, (float)s_scale);
        p_glUniform1f(s_u_height, (float)s_h);
        p_glUniform1f(s_u_stipple, stipple_board() ? (float)s_scale : 1.0f);
        for (int i = 0; i < 5; i++) {
            p_glActiveTexture(GL_TEXTURE0 + (GLenum)i);
            p_glBindTexture(GL_TEXTURE_BUFFER, s_btex[i]);
        }
        p_glActiveTexture(GL_TEXTURE0);
        p_glBindVertexArray(s_vao);
        p_glBindBuffer(GL_ARRAY_BUFFER, s_vbo);
        p_glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(s_nverts * sizeof(gl_vertex_t)),
                       s_verts, GL_STREAM_DRAW);
        p_glDrawArrays(GL_TRIANGLES, 0, (GLsizei)s_nverts);
        p_glBindVertexArray(0);
        p_glDisable(GL_DEPTH_TEST);
    }
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

/* ---- Composition ---- */

static void draw_quad(GLuint tex, int flip)
{
    p_glActiveTexture(GL_TEXTURE0);
    p_glBindTexture(GL_TEXTURE_2D, tex);
    p_glUniform1i(s_u_flip, flip);
    p_glBindVertexArray(s_quad_vao);
    p_glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    p_glBindVertexArray(0);
}

static void upload_layers(const uint8_t *back, const uint8_t *front)
{
    p_glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    p_glBindTexture(GL_TEXTURE_2D, s_back_tex);
    p_glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, s_w, s_h, GL_RGBA, GL_UNSIGNED_BYTE, back);
    p_glBindTexture(GL_TEXTURE_2D, s_front_tex);
    p_glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, s_w, s_h, GL_RGBA, GL_UNSIGNED_BYTE, front);
}

static void compose_layers(void)
{
    p_glUseProgram(s_quad_prog);
    p_glDisable(GL_DEPTH_TEST);
    p_glDisable(GL_BLEND);
    draw_quad(s_back_tex, 0);
    draw_quad(s_fbo_color, 1);
    draw_quad(s_front_tex, 0);
}

void render_gl_compose(const uint8_t *back, const uint8_t *front,
                       int x, int y, int w, int h)
{
    if (!s_active) return;
    s_last_back = back;
    s_last_front = front;
    upload_layers(back, front);

    /* Fit the internal resolution to the picture on screen, rounding up. */
    if (!s_fixed_scale) {
        int sc = (h + s_h - 1) / s_h;
        if (sc < 1) sc = 1;
        if (sc > s_scale_cap) sc = s_scale_cap;
        s_want_scale = sc;
    }

    p_glViewport(x, y, w, h);
    compose_layers();
}

void render_gl_clear_window(int w, int h, int white)
{
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);
    p_glDisable(GL_SCISSOR_TEST);
    p_glViewport(0, 0, w, h);
    p_glClearColor(white, white, white, 1);
    p_glClear(GL_COLOR_BUFFER_BIT);
}

void render_gl_fill_rect(int x, int y, int w, int h, int white)
{
    p_glEnable(GL_SCISSOR_TEST);
    p_glScissor(x, y, w, h);
    p_glClearColor(white, white, white, 1);
    p_glClear(GL_COLOR_BUFFER_BIT);
    p_glDisable(GL_SCISSOR_TEST);
}

const uint8_t *render_gl_readback(void)
{
    if (!s_active || !s_readback) return NULL;
    p_glBindFramebuffer(GL_FRAMEBUFFER, s_native_fbo);
    p_glViewport(0, 0, s_w, s_h);
    p_glClearColor(0, 0, 0, 1);
    p_glClear(GL_COLOR_BUFFER_BIT);
    if (s_last_back) compose_layers();
    p_glPixelStorei(GL_PACK_ALIGNMENT, 4);
    /* GL rows run bottom-up; the board's top-down. */
    uint8_t *tmp = (uint8_t *)malloc((size_t)s_w * s_h * 4);
    p_glReadPixels(0, 0, s_w, s_h, GL_RGBA, GL_UNSIGNED_BYTE, tmp);
    for (int r = 0; r < s_h; r++)
        memcpy(s_readback + (size_t)r * s_w * 4,
               tmp + (size_t)(s_h - 1 - r) * s_w * 4, (size_t)s_w * 4);
    free(tmp);
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return s_readback;
}

/* The composed frame at the internal resolution, as a PPM: what the window
 * shows before it is scaled to fit. */
void render_gl_save_scaled_ppm(const char *path)
{
    if (!s_active || !s_last_back) return;
    int w = s_w * s_scale, h = s_h * s_scale;
    GLuint tex = make_tex2d(w, h, GL_NEAREST), fbo;
    p_glGenFramebuffers(1, &fbo);
    p_glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    p_glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    p_glViewport(0, 0, w, h);
    p_glClearColor(0, 0, 0, 1);
    p_glClear(GL_COLOR_BUFFER_BIT);
    compose_layers();
    uint8_t *px = (uint8_t *)malloc((size_t)w * h * 4);
    p_glPixelStorei(GL_PACK_ALIGNMENT, 4);
    p_glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px);
    p_glBindFramebuffer(GL_FRAMEBUFFER, 0);
    p_glDeleteFramebuffers(1, &fbo);
    p_glDeleteTextures(1, &tex);
    FILE *f = fopen(path, "wb");
    if (f) {
        fprintf(f, "P6\n%d %d\n255\n", w, h);
        for (int r = h - 1; r >= 0; r--)
            for (int c = 0; c < w; c++)
                fwrite(px + ((size_t)r * w + c) * 4, 1, 3, f);
        fclose(f);
    }
    free(px);
}
