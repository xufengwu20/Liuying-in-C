/* draw_gl.c: Universal adaptive OpenGL 3.3 Core / OpenGL ES 3.0 / WebGL2 renderer for Robin. */
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "draw_gl.h"
#include "shaders/robin_gl_shaders.h"

#define ROBIN_MAX_TEX 64
#define ROBIN_MAX_MAT 16
#define ROBIN_FILTER_RADIUS 1.5f

#if defined(__EMSCRIPTEN__) || defined(__ANDROID__) || defined(__OHOS__)
  #include <GLES3/gl3.h>
  #define ROBIN_GL_ES 1
  #define ROBIN_GL_NEED_LOADER 0
#elif defined(__APPLE__)
  #include <TargetConditionals.h>
  #if TARGET_OS_IPHONE
    #include <OpenGLES/ES3/gl.h>
    #define ROBIN_GL_ES 1
  #else
    #include <OpenGL/gl3.h>
    #define ROBIN_GL_ES 0
  #endif
  #define ROBIN_GL_NEED_LOADER 0
#else
  #define ROBIN_GL_ES 0
  #define ROBIN_GL_NEED_LOADER 1
  #if defined(_WIN32)
    #define WIN32_LEAN_AND_MEAN
    #ifndef NOMINMAX
      #define NOMINMAX
    #endif
    #include <windows.h>
    #define ROBIN_GL_API APIENTRY
  #else
    #define ROBIN_GL_API
  #endif
  typedef unsigned int GLenum, GLbitfield, GLuint; typedef unsigned char GLboolean, GLubyte;
  typedef int GLint, GLsizei; typedef float GLfloat; typedef double GLdouble; typedef char GLchar;
  typedef ptrdiff_t GLintptr, GLsizeiptr;
  enum {
      GL_FALSE=0, GL_TRUE=1, GL_NONE=0, GL_NO_ERROR=0, GL_ZERO=0, GL_ONE=1, GL_TRIANGLES=0x0004, GL_LESS=0x0201,
      GL_ONE_MINUS_SRC_ALPHA=0x0303, GL_FRONT=0x0404, GL_BACK=0x0405, GL_CCW=0x0901, GL_CULL_FACE=0x0B44,
      GL_DEPTH_TEST=0x0B71, GL_BLEND=0x0BE2, GL_UNPACK_ALIGNMENT=0x0CF5, GL_MAX_TEXTURE_SIZE=0x0D33,
      GL_TEXTURE_2D=0x0DE1, GL_UNSIGNED_BYTE=0x1401, GL_UNSIGNED_SHORT=0x1403, GL_UNSIGNED_INT=0x1405,
      GL_FLOAT=0x1406, GL_HALF_FLOAT=0x140B, GL_DEPTH_COMPONENT=0x1902, GL_RGB=0x1907, GL_RGBA=0x1908,
      GL_VENDOR=0x1F00, GL_RENDERER=0x1F01, GL_EXTENSIONS=0x1F03, GL_NEAREST=0x2600, GL_LINEAR=0x2601,
      GL_LINEAR_MIPMAP_LINEAR=0x2703, GL_TEXTURE_MAG_FILTER=0x2800, GL_TEXTURE_MIN_FILTER=0x2801,
      GL_TEXTURE_WRAP_S=0x2802, GL_TEXTURE_WRAP_T=0x2803, GL_REPEAT=0x2901, GL_RGBA8=0x8058,
      GL_CLAMP_TO_EDGE=0x812F, GL_TEXTURE_MAX_LEVEL=0x813D, GL_DEPTH_COMPONENT16=0x81A5, GL_DEPTH_COMPONENT24=0x81A6,
      GL_NUM_EXTENSIONS=0x821D, GL_TEXTURE0=0x84C0, GL_RGBA16F=0x881A, GL_TEXTURE_COMPARE_MODE=0x884C,
      GL_ARRAY_BUFFER=0x8892, GL_ELEMENT_ARRAY_BUFFER=0x8893, GL_STREAM_DRAW=0x88E0, GL_STATIC_DRAW=0x88E4,
      GL_DYNAMIC_DRAW=0x88E8, GL_UNIFORM_BUFFER=0x8A11, GL_FRAGMENT_SHADER=0x8B30, GL_VERTEX_SHADER=0x8B31,
      GL_COMPILE_STATUS=0x8B81, GL_LINK_STATUS=0x8B82, GL_R11F_G11F_B10F=0x8C3A,
      GL_UNSIGNED_INT_10F_11F_11F_REV=0x8C3B, GL_SRGB8_ALPHA8=0x8C43, GL_READ_FRAMEBUFFER=0x8CA8,
      GL_DRAW_FRAMEBUFFER=0x8CA9, GL_FRAMEBUFFER_COMPLETE=0x8CD5, GL_COLOR_ATTACHMENT0=0x8CE0,
      GL_DEPTH_ATTACHMENT=0x8D00, GL_FRAMEBUFFER=0x8D40, GL_RENDERBUFFER=0x8D41, GL_MAX_SAMPLES=0x8D57,
      GL_DEPTH_BUFFER_BIT=0x0100, GL_COLOR_BUFFER_BIT=0x4000
  };
  #define GL_INVALID_INDEX 0xFFFFFFFFu
  #define ROBIN_GL_PROCS(X) \
      X(void,Enable,(GLenum)) X(void,Disable,(GLenum)) X(void,Clear,(GLbitfield)) X(void,ClearColor,(GLfloat,GLfloat,GLfloat,GLfloat)) \
      X(void,ClearDepth,(GLdouble)) X(void,Viewport,(GLint,GLint,GLsizei,GLsizei)) X(void,DepthFunc,(GLenum)) X(void,DepthMask,(GLboolean)) \
      X(void,FrontFace,(GLenum)) X(void,CullFace,(GLenum)) X(void,BlendFunc,(GLenum,GLenum)) X(void,ColorMask,(GLboolean,GLboolean,GLboolean,GLboolean)) \
      X(void,PixelStorei,(GLenum,GLint)) X(void,GetIntegerv,(GLenum,GLint*)) X(void,GetFloatv,(GLenum,GLfloat*)) X(GLenum,GetError,(void)) \
      X(const GLubyte*,GetString,(GLenum)) X(const GLubyte*,GetStringi,(GLenum,GLuint)) X(void,GenBuffers,(GLsizei,GLuint*)) \
      X(void,DeleteBuffers,(GLsizei,const GLuint*)) X(void,BindBuffer,(GLenum,GLuint)) X(void,BufferData,(GLenum,GLsizeiptr,const void*,GLenum)) \
      X(void,BufferSubData,(GLenum,GLintptr,GLsizeiptr,const void*)) X(void,BindBufferBase,(GLenum,GLuint,GLuint)) \
      X(void,GenVertexArrays,(GLsizei,GLuint*)) X(void,DeleteVertexArrays,(GLsizei,const GLuint*)) X(void,BindVertexArray,(GLuint)) \
      X(void,EnableVertexAttribArray,(GLuint)) X(void,VertexAttribPointer,(GLuint,GLint,GLenum,GLboolean,GLsizei,const void*)) \
      X(void,GenTextures,(GLsizei,GLuint*)) X(void,DeleteTextures,(GLsizei,const GLuint*)) X(void,ActiveTexture,(GLenum)) \
      X(void,BindTexture,(GLenum,GLuint)) X(void,TexImage2D,(GLenum,GLint,GLint,GLsizei,GLsizei,GLint,GLenum,GLenum,const void*)) \
      X(void,TexParameteri,(GLenum,GLenum,GLint)) X(void,TexParameterf,(GLenum,GLenum,GLfloat)) X(void,GenerateMipmap,(GLenum)) \
      X(void,GenSamplers,(GLsizei,GLuint*)) X(void,DeleteSamplers,(GLsizei,const GLuint*)) X(void,BindSampler,(GLuint,GLuint)) \
      X(void,SamplerParameteri,(GLuint,GLenum,GLint)) X(void,SamplerParameterf,(GLuint,GLenum,GLfloat)) \
      X(void,GenFramebuffers,(GLsizei,GLuint*)) X(void,DeleteFramebuffers,(GLsizei,const GLuint*)) X(void,BindFramebuffer,(GLenum,GLuint)) \
      X(void,FramebufferTexture2D,(GLenum,GLenum,GLenum,GLuint,GLint)) X(void,FramebufferRenderbuffer,(GLenum,GLenum,GLenum,GLuint)) \
      X(GLenum,CheckFramebufferStatus,(GLenum)) X(void,DrawBuffers,(GLsizei,const GLenum*)) X(void,ReadBuffer,(GLenum)) \
      X(void,BlitFramebuffer,(GLint,GLint,GLint,GLint,GLint,GLint,GLint,GLint,GLbitfield,GLenum)) \
      X(void,GenRenderbuffers,(GLsizei,GLuint*)) X(void,DeleteRenderbuffers,(GLsizei,const GLuint*)) X(void,BindRenderbuffer,(GLenum,GLuint)) \
      X(void,RenderbufferStorage,(GLenum,GLenum,GLsizei,GLsizei)) X(void,RenderbufferStorageMultisample,(GLenum,GLsizei,GLenum,GLsizei,GLsizei)) \
      X(GLuint,CreateShader,(GLenum)) X(void,DeleteShader,(GLuint)) X(void,ShaderSource,(GLuint,GLsizei,const GLchar*const*,const GLint*)) \
      X(void,CompileShader,(GLuint)) X(void,GetShaderiv,(GLuint,GLenum,GLint*)) X(void,GetShaderInfoLog,(GLuint,GLsizei,GLsizei*,GLchar*)) \
      X(GLuint,CreateProgram,(void)) X(void,DeleteProgram,(GLuint)) X(void,AttachShader,(GLuint,GLuint)) X(void,LinkProgram,(GLuint)) \
      X(void,GetProgramiv,(GLuint,GLenum,GLint*)) X(void,GetProgramInfoLog,(GLuint,GLsizei,GLsizei*,GLchar*)) X(void,UseProgram,(GLuint)) \
      X(GLint,GetUniformLocation,(GLuint,const GLchar*)) X(GLuint,GetUniformBlockIndex,(GLuint,const GLchar*)) \
      X(void,UniformBlockBinding,(GLuint,GLuint,GLuint)) X(void,Uniform1i,(GLint,GLint)) X(void,Uniform4f,(GLint,GLfloat,GLfloat,GLfloat,GLfloat)) \
      X(void,DrawElements,(GLenum,GLsizei,GLenum,const void*)) X(void,DrawArrays,(GLenum,GLint,GLsizei))
  #define X_DECL(r, n, a) static r (ROBIN_GL_API *gl##n) a;
  ROBIN_GL_PROCS(X_DECL)
  #undef X_DECL
  static int gl_load_procs(RobinGlGetProc loader)
  {
      if (!loader) return -1;
      int ok = 1;
  #if defined(_WIN32)
      static HMODULE gl32 = NULL; if (!gl32) gl32 = LoadLibraryA("opengl32.dll");
    #define _WIN32_GL_FB(nm, p) if (!(p) || (uintptr_t)(p) <= 3 || (p) == (void *)(intptr_t)-1) { \
        FARPROC fp_ = gl32 ? GetProcAddress(gl32, nm) : NULL; (p) = NULL; if (fp_) memcpy(&(p), &fp_, sizeof(p)); }
  #else
    #define _WIN32_GL_FB(nm, p)
  #endif
  #define X_LOAD(r, n, a) do { void *p_ = loader("gl" #n); _WIN32_GL_FB("gl" #n, p_) memcpy(&gl##n, &p_, sizeof(gl##n)); if (!p_) ok = 0; } while (0);
      ROBIN_GL_PROCS(X_LOAD)
  #undef _WIN32_GL_FB
  #undef X_LOAD
      return ok ? 0 : -1;
  }
#endif

#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
  #define GL_TEXTURE_MAX_ANISOTROPY_EXT     0x84FE
  #define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
#endif
#ifndef GL_R11F_G11F_B10F
  #define GL_R11F_G11F_B10F                 0x8C3A
  #define GL_UNSIGNED_INT_10F_11F_11F_REV   0x8C3B
#endif
#if ROBIN_GL_ES
  #define CLEAR_DEPTH_1() glClearDepthf(1.0f)
#else
  #define CLEAR_DEPTH_1() glClearDepth(1.0)
#endif

enum { P_SHADOW, P_FLOOR, P_BODY, P_FACE, P_EYE, P_OUTLINE, P_RESOLVE, P_COUNT };

struct DrawGL {
    GeomScene sc; RobinGpuCaps caps; RobinGpuProfile profile;
    int w, h, n_tex, has_vb, shadow_valid;
    float last_light[3], *dyn_cpu;
    uint32_t n_verts, n_shell_idx;
    GLuint vao[3], vb_static, vb_dyn, ib, ib_shell, ubo_frame, ubo_mats[ROBIN_MAX_MAT];
    GLuint tex[ROBIN_MAX_TEX], tex_white, tex_neutral, samp_lin, samp_lin_nomip, samp_nearest, samp_shadow, prog[P_COUNT];
    uint8_t tex_external[ROBIN_MAX_TEX], tex_has_mip[ROBIN_MAX_TEX];
    GLint loc_taps_body, loc_taps_outline, loc_outline_is_face, loc_resolve;
    GLuint shadow_fbo, shadow_tex, msaa_fbo, msaa_color_rb, msaa_depth_rb, resolve_fbo, resolve_tex, resolve_depth_rb;
};

static void set_err(char *err, size_t n, const char *fmt, ...)
{
    if (!err || !n) return;
    va_list ap; va_start(ap, fmt); vsnprintf(err, n, fmt, ap); va_end(ap);
}

static int has_gl_ext(const char *ext)
{
    GLint n = 0; glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (GLint i = 0; i < n; i++) {
        const char *e = (const char *)glGetStringi(GL_EXTENSIONS, (GLuint)i);
        if (e && !strcmp(e, ext)) return 1;
    }
    return 0;
}

static void probe_gpu_caps(RobinGpuCaps *c)
{
    memset(c, 0, sizeof *c);
    const char *v = NULL, *r = NULL;
#ifdef __EMSCRIPTEN__
    while (glGetError() != GL_NO_ERROR) {}
    v = (const char *)glGetString(0x9245); /* GL_UNMASKED_VENDOR_WEBGL */
    r = (const char *)glGetString(0x9246); /* GL_UNMASKED_RENDERER_WEBGL */
    while (glGetError() != GL_NO_ERROR) {}
#endif
    if (!v || !v[0]) v = (const char *)glGetString(GL_VENDOR);
    if (!r || !r[0]) r = (const char *)glGetString(GL_RENDERER);
    if (v) snprintf(c->vendor, sizeof c->vendor, "%s", v);
    if (r) snprintf(c->renderer, sizeof c->renderer, "%s", r);
    GLint ms = 0, mt = 2048; glGetIntegerv(GL_MAX_SAMPLES, &ms); glGetIntegerv(GL_MAX_TEXTURE_SIZE, &mt);
    c->max_samples = (int)ms; c->max_tex_size = (int)mt;
#if ROBIN_GL_ES
    int cbf = has_gl_ext("GL_EXT_color_buffer_float") || has_gl_ext("EXT_color_buffer_float");
    c->has_r11f_rt = cbf;
    c->has_rgba16f_rt = cbf || has_gl_ext("GL_EXT_color_buffer_half_float") || has_gl_ext("EXT_color_buffer_half_float");
#else
    c->has_r11f_rt = c->has_rgba16f_rt = 1;
#endif
    c->has_aniso = has_gl_ext("GL_EXT_texture_filter_anisotropic") || has_gl_ext("EXT_texture_filter_anisotropic") ||
                   has_gl_ext("GL_ARB_texture_filter_anisotropic");
    c->max_aniso = 1.0f;
    if (c->has_aniso) { GLfloat ma = 1.0f; glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &ma); c->max_aniso = ma >= 1.0f ? (float)ma : 1.0f; }
    robin_gpu_classify(c);
}

static GLuint compile_sh(GLenum type, const char *const *parts, int n, const char *lbl, char *err, size_t el)
{
    GLuint sh = glCreateShader(type);
    if (!sh) { set_err(err, el, "glCreateShader %s", lbl); return 0; }
    glShaderSource(sh, n, parts, NULL); glCompileShader(sh);
    GLint ok = 0; glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512]; GLsizei len = 0; glGetShaderInfoLog(sh, (GLsizei)sizeof log, &len, log);
        log[sizeof log - 1] = '\0'; set_err(err, el, "shader %s: %s", lbl, log); glDeleteShader(sh); return 0;
    }
    return sh;
}

static GLuint link_prog(GLuint vs, GLuint fs, const char *lbl, char *err, size_t el)
{
    static const char *const SAMP[11] = { "t_main","t_light","t_other","t_other2","t_mc0","t_mc1","t_mc2","t_mc3","t_mc4","t_shadow","t_color" };
    GLuint p = glCreateProgram();
    if (!p) { set_err(err, el, "glCreateProgram %s", lbl); return 0; }
    glAttachShader(p, vs); glAttachShader(p, fs); glLinkProgram(p);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512]; GLsizei len = 0; glGetProgramInfoLog(p, (GLsizei)sizeof log, &len, log);
        log[sizeof log - 1] = '\0'; set_err(err, el, "program %s: %s", lbl, log); glDeleteProgram(p); return 0;
    }
    GLuint bi = glGetUniformBlockIndex(p, "Frame"); if (bi != GL_INVALID_INDEX) glUniformBlockBinding(p, bi, 0);
    bi = glGetUniformBlockIndex(p, "Mat");          if (bi != GL_INVALID_INDEX) glUniformBlockBinding(p, bi, 1);
    glUseProgram(p);
    for (int i = 0; i < 11; i++) { GLint l = glGetUniformLocation(p, SAMP[i]); if (l >= 0) glUniform1i(l, i == 10 ? 0 : i); }
    glUseProgram(0);
    return p;
}

static int create_programs(DrawGL *d, char *err, size_t el)
{
#if ROBIN_GL_ES
    const char *h = ROBIN_GL_HDR_ES3;
#else
    const char *h = ROBIN_GL_HDR_GL33;
#endif
    const struct { GLenum t; int n; const char *lbl; const char *p[5]; } S[12] = {
        {GL_VERTEX_SHADER,   4, "vs_surf",  {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_VS_ATTRIBS, ROBIN_GL_VS_SURFACE, NULL}},
        {GL_VERTEX_SHADER,   4, "vs_shell", {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_VS_ATTRIBS, ROBIN_GL_VS_SHELL, NULL}},
        {GL_VERTEX_SHADER,   4, "vs_shad",  {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_VS_ATTRIBS, ROBIN_GL_VS_SHADOW, NULL}},
        {GL_VERTEX_SHADER,   3, "vs_floor", {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_VS_FLOOR, NULL, NULL}},
        {GL_VERTEX_SHADER,   2, "vs_full",  {h, ROBIN_GL_VS_FULL, NULL, NULL, NULL}},
        {GL_FRAGMENT_SHADER, 5, "fs_body",  {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_FS_COMMON_A, ROBIN_GL_FS_COMMON_B, ROBIN_GL_FS_BODY}},
        {GL_FRAGMENT_SHADER, 5, "fs_face",  {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_FS_COMMON_A, ROBIN_GL_FS_COMMON_B, ROBIN_GL_FS_FACE}},
        {GL_FRAGMENT_SHADER, 5, "fs_eye",   {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_FS_COMMON_A, ROBIN_GL_FS_COMMON_B, ROBIN_GL_FS_EYE}},
        {GL_FRAGMENT_SHADER, 5, "fs_out",   {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_FS_COMMON_A, ROBIN_GL_FS_COMMON_B, ROBIN_GL_FS_OUTLINE}},
        {GL_FRAGMENT_SHADER, 2, "fs_shad",  {h, ROBIN_GL_FS_SHADOW, NULL, NULL, NULL}},
        {GL_FRAGMENT_SHADER, 3, "fs_floor", {h, ROBIN_GL_UBO_FRAME, ROBIN_GL_FS_FLOOR, NULL, NULL}},
        {GL_FRAGMENT_SHADER, 2, "fs_res",   {h, ROBIN_GL_FS_RESOLVE, NULL, NULL, NULL}}
    };
    static const struct { int vs, fs; const char *lbl; } P[P_COUNT] = {
        {2,9,"shadow"}, {3,10,"floor"}, {0,5,"body"}, {0,6,"face"}, {0,7,"eye"}, {1,8,"outline"}, {4,11,"resolve"}
    };
    GLuint sh[12] = {0}; int rc = -1;
    for (int i = 0; i < 12; i++) if (!(sh[i] = compile_sh(S[i].t, S[i].p, S[i].n, S[i].lbl, err, el))) goto end;
    for (int i = 0; i < P_COUNT; i++) if (!(d->prog[i] = link_prog(sh[P[i].vs], sh[P[i].fs], P[i].lbl, err, el))) goto end;
    d->loc_taps_body       = glGetUniformLocation(d->prog[P_BODY], "u_shadow_taps");
    d->loc_taps_outline    = glGetUniformLocation(d->prog[P_OUTLINE], "u_shadow_taps");
    d->loc_outline_is_face = glGetUniformLocation(d->prog[P_OUTLINE], "u_is_face");
    d->loc_resolve         = glGetUniformLocation(d->prog[P_RESOLVE], "u_resolve");
    rc = 0;
end:
    for (int i = 0; i < 12; i++) if (sh[i]) glDeleteShader(sh[i]);
    return rc;
}

static GLuint make_buf(GLenum target, GLsizeiptr sz, const void *data, GLenum usage)
{
    GLuint b = 0; glGenBuffers(1, &b); glBindBuffer(target, b); glBufferData(target, sz, data, usage); glBindBuffer(target, 0); return b;
}

static void setup_mesh_vao(GLuint vao, GLuint vb_static, GLuint vb_dyn, GLuint ib)
{
    static const struct { GLuint loc; GLint n; GLsizei st; uintptr_t off; } A[9] = {
        {0,2,64,0},{1,2,64,8},{2,4,64,16},{3,4,64,32},{4,4,64,48},{5,3,52,0},{6,3,52,12},{7,4,52,24},{8,3,52,40}
    };
    glBindVertexArray(vao); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ib);
    for (int i = 0; i < 9; i++) {
        if (i == 0 || i == 5) glBindBuffer(GL_ARRAY_BUFFER, i == 0 ? vb_static : vb_dyn);
        glEnableVertexAttribArray(A[i].loc);
        glVertexAttribPointer(A[i].loc, A[i].n, GL_FLOAT, GL_FALSE, A[i].st, (const void *)A[i].off);
    }
    glBindVertexArray(0); glBindBuffer(GL_ARRAY_BUFFER, 0);
}

static int create_geometry(DrawGL *d, const BodyPack *pk, char *err, size_t el)
{
    size_t nv = pk->n_verts; d->n_verts = pk->n_verts; d->n_shell_idx = geom_count_shell_indices(pk);
    uint32_t sh_alloc = d->n_shell_idx > 0 ? d->n_shell_idx : 3;
    float *sv = (float *)malloc(nv * 16 * sizeof(float));
    d->dyn_cpu = (float *)calloc(nv * 13, sizeof(float));
    uint32_t *ib_cpu = (uint32_t *)malloc((size_t)pk->n_tris * 3 * sizeof(uint32_t));
    uint32_t *sh_cpu = (uint32_t *)calloc(sh_alloc, sizeof(uint32_t));
    if (!sv || !d->dyn_cpu || !ib_cpu || !sh_cpu) { free(sv); free(ib_cpu); free(sh_cpu); set_err(err, el, "OOM geometry"); return -1; }
    geom_pack_static_vb(pk, sv);
    for (uint32_t m = 0; m < pk->n_meshes; m++) {
        const BodyMesh *me = &pk->meshes[m];
        for (uint32_t k = 0; k < me->n_tris * 3; k++) ib_cpu[me->tri0 * 3 + k] = pk->tris[me->tri0 * 3 + k] + me->vert0;
    }
    if (d->n_shell_idx > 0) {
        geom_pack_shell_ib(pk, sh_cpu);
        for (int s = 0; s < d->sc.n_slots; s++) {
            const SlotDraw *sd = &d->sc.slots[s];
            if (sd->pass) for (uint32_t k = 0; k < sd->index_count; k++) sh_cpu[sd->index_start + k] += (uint32_t)sd->base_vertex;
        }
    }
    d->vb_static = make_buf(GL_ARRAY_BUFFER, (GLsizeiptr)(nv * 16 * sizeof(float)), sv, GL_STATIC_DRAW);
    d->vb_dyn    = make_buf(GL_ARRAY_BUFFER, (GLsizeiptr)(nv * 13 * sizeof(float)), d->dyn_cpu, GL_STREAM_DRAW);
    d->ib        = make_buf(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)((size_t)pk->n_tris * 3 * sizeof(uint32_t)), ib_cpu, GL_STATIC_DRAW);
    d->ib_shell  = make_buf(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)((size_t)sh_alloc * sizeof(uint32_t)), sh_cpu, GL_STATIC_DRAW);
    free(sv); free(ib_cpu); free(sh_cpu);
    glGenVertexArrays(3, d->vao);
    setup_mesh_vao(d->vao[0], d->vb_static, d->vb_dyn, d->ib);
    setup_mesh_vao(d->vao[1], d->vb_static, d->vb_dyn, d->ib_shell);
    d->ubo_frame = make_buf(GL_UNIFORM_BUFFER, (GLsizeiptr)sizeof(FrameCB), NULL, GL_DYNAMIC_DRAW);
    for (int m = 0; m < d->sc.n_mats; m++)
        d->ubo_mats[m] = make_buf(GL_UNIFORM_BUFFER, (GLsizeiptr)sizeof(MatCB), &d->sc.mats[m], GL_STATIC_DRAW);
    return 0;
}

static GLuint make_sampler(GLint minf, GLint magf, GLint wrap, float aniso, int no_cmp)
{
    GLuint s = 0; glGenSamplers(1, &s);
    glSamplerParameteri(s, GL_TEXTURE_MIN_FILTER, minf); glSamplerParameteri(s, GL_TEXTURE_MAG_FILTER, magf);
    glSamplerParameteri(s, GL_TEXTURE_WRAP_S, wrap); glSamplerParameteri(s, GL_TEXTURE_WRAP_T, wrap);
#if !ROBIN_GL_ES
    if (aniso > 1.0f) glSamplerParameterf(s, GL_TEXTURE_MAX_ANISOTROPY_EXT, aniso);
#else
    (void)aniso;
#endif
    if (no_cmp) glSamplerParameteri(s, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    return s;
}

static void set_tex_nearest(int no_cmp)
{
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    if (no_cmp) glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
}

static void destroy_color_fbos(DrawGL *d)
{
    GLuint fbs[2] = {d->msaa_fbo, d->resolve_fbo}, rbs[3] = {d->msaa_color_rb, d->msaa_depth_rb, d->resolve_depth_rb};
    glDeleteFramebuffers(2, fbs); glDeleteRenderbuffers(3, rbs); glDeleteTextures(1, &d->resolve_tex);
    d->msaa_fbo = d->resolve_fbo = d->msaa_color_rb = d->msaa_depth_rb = d->resolve_depth_rb = d->resolve_tex = 0;
}

static void destroy_framebuffers(DrawGL *d)
{
    glDeleteFramebuffers(1, &d->shadow_fbo); glDeleteTextures(1, &d->shadow_tex);
    d->shadow_fbo = d->shadow_tex = 0; d->shadow_valid = 0;
    destroy_color_fbos(d);
}

static GLuint attach_depth_rb(int w, int h, int samples)
{
    GLuint rb = 0; glGenRenderbuffers(1, &rb); glBindRenderbuffer(GL_RENDERBUFFER, rb);
    if (samples >= 2) glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, w, h);
    else              glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE || glGetError() != GL_NO_ERROR) {
        while (glGetError() != GL_NO_ERROR) {}
        if (samples >= 2) glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT16, w, h);
        else              glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT16, w, h);
    }
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    return rb;
}

static int build_shadow_fbo(DrawGL *d, int ssz)
{
    glGenFramebuffers(1, &d->shadow_fbo); glGenTextures(1, &d->shadow_tex);
    glBindTexture(GL_TEXTURE_2D, d->shadow_tex); set_tex_nearest(1);
    glBindFramebuffer(GL_FRAMEBUFFER, d->shadow_fbo);
    GLenum none = GL_NONE; glDrawBuffers(1, &none); glReadBuffer(GL_NONE);
    while (glGetError() != GL_NO_ERROR) {}
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, ssz, ssz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, NULL);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, d->shadow_tex, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE || glGetError() != GL_NO_ERROR) {
        while (glGetError() != GL_NO_ERROR) {}
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT16, ssz, ssz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT, NULL);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, d->shadow_tex, 0);
    }
    int ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0); glBindTexture(GL_TEXTURE_2D, 0);
    return ok ? 0 : -1;
}

/* hdr_mode: 2 = R11F_G11F_B10F (32b HDR), 1 = RGBA16F (64b HDR), 0 = RGBA8 */
static int build_color_fbos(DrawGL *d, int w, int h, int hdr_mode, int samples)
{
    static const GLenum IFMT[3] = {GL_RGBA8, GL_RGBA16F, GL_R11F_G11F_B10F}, FMT[3] = {GL_RGBA, GL_RGBA, GL_RGB},
                        TYPE[3] = {GL_UNSIGNED_BYTE, GL_HALF_FLOAT, GL_UNSIGNED_INT_10F_11F_11F_REV};
    while (glGetError() != GL_NO_ERROR) {}
    glGenFramebuffers(1, &d->resolve_fbo); glGenTextures(1, &d->resolve_tex);
    glBindTexture(GL_TEXTURE_2D, d->resolve_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, (GLint)IFMT[hdr_mode], w, h, 0, FMT[hdr_mode], TYPE[hdr_mode], NULL);
    set_tex_nearest(0); glBindTexture(GL_TEXTURE_2D, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, d->resolve_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, d->resolve_tex, 0);
    if (samples < 2) d->resolve_depth_rb = attach_depth_rb(w, h, 0);
    int ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && glGetError() == GL_NO_ERROR;
    if (ok && samples >= 2) {
        glGenFramebuffers(1, &d->msaa_fbo); glGenRenderbuffers(1, &d->msaa_color_rb);
        glBindFramebuffer(GL_FRAMEBUFFER, d->msaa_fbo); glBindRenderbuffer(GL_RENDERBUFFER, d->msaa_color_rb);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, IFMT[hdr_mode], w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, d->msaa_color_rb);
        d->msaa_depth_rb = attach_depth_rb(w, h, samples);
        ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && glGetError() == GL_NO_ERROR;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return ok ? 0 : -1;
}

static int create_color_fbos_adaptive(DrawGL *d)
{
    destroy_color_fbos(d);
    if (d->w < 1) d->w = 1;
    if (d->h < 1) d->h = 1;
    int s = d->profile.msaa_samples;
    if (d->profile.use_hdr_f16) {
        int tries[3] = { s, s > 4 ? 4 : (s > 2 ? 2 : 0), 0 }, nt = ROBIN_GL_ES ? 1 : 3;
        for (int k = 0; k < nt; k++) {
            int ms = tries[k];
            if (k > 0 && ms == tries[k - 1]) continue;
            int allow_r11f = d->caps.has_r11f_rt && !(d->caps.is_mobile && ms >= 2);
            if (allow_r11f && build_color_fbos(d, d->w, d->h, 2, ms) == 0) { d->profile.msaa_samples = ms; return 0; }
            destroy_color_fbos(d);
            if (d->caps.has_rgba16f_rt && build_color_fbos(d, d->w, d->h, 1, ms) == 0) { d->profile.msaa_samples = ms; return 0; }
            destroy_color_fbos(d);
        }
        d->profile.use_hdr_f16 = 0;
    }
    if (build_color_fbos(d, d->w, d->h, 0, s) == 0) return 0;
    destroy_color_fbos(d);
    if (s >= 2) { d->profile.msaa_samples = 0; if (build_color_fbos(d, d->w, d->h, 0, 0) == 0) return 0; destroy_color_fbos(d); }
    return -1;
}

static int create_framebuffers(DrawGL *d)
{
    destroy_framebuffers(d);
    if (build_shadow_fbo(d, d->profile.shadow_size) || create_color_fbos_adaptive(d)) { destroy_framebuffers(d); return -1; }
    return 0;
}

DrawGL *draw_gl_create(const BodyPack *pk, const uint8_t *look_side_buf, size_t look_side_len,
                       int width, int height, RobinGpuTier tier, RobinGlGetProc gl_loader, char *err, size_t el)
{
    if (!pk) { set_err(err, el, "null BodyPack"); return NULL; }
#if ROBIN_GL_NEED_LOADER
    if (gl_load_procs(gl_loader) != 0) { set_err(err, el, "failed to load GL 3.3 procs"); return NULL; }
#else
    (void)gl_loader;
#endif
    DrawGL *d = (DrawGL *)calloc(1, sizeof(DrawGL));
    if (!d) { set_err(err, el, "OOM"); return NULL; }
    d->w = width > 0 ? width : 1; d->h = height > 0 ? height : 1;
    d->n_tex = (int)(pk->n_textures <= ROBIN_MAX_TEX ? pk->n_textures : ROBIN_MAX_TEX);
    if (geom_scene_init(&d->sc, pk, look_side_buf, look_side_len, err, el)) { draw_gl_destroy(d); return NULL; }
    probe_gpu_caps(&d->caps);
    d->profile = robin_gpu_build_profile(&d->caps, tier);
    if (create_programs(d, err, el) || create_geometry(d, pk, err, el)) { draw_gl_destroy(d); return NULL; }

    float aniso = (d->caps.has_aniso && d->caps.max_aniso > 1.0f) ? (d->caps.max_aniso > 16.0f ? 16.0f : d->caps.max_aniso) : 1.0f;
    d->samp_lin       = make_sampler(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR, GL_REPEAT, aniso, 0);
    d->samp_lin_nomip = make_sampler(GL_LINEAR, GL_LINEAR, GL_REPEAT, 1.0f, 0);
    d->samp_nearest   = make_sampler(GL_NEAREST, GL_NEAREST, GL_CLAMP_TO_EDGE, 1.0f, 0);
    d->samp_shadow    = make_sampler(GL_NEAREST, GL_NEAREST, GL_CLAMP_TO_EDGE, 1.0f, 1);

    static const uint8_t WHITE[4] = {255, 255, 255, 255}, NEUTRAL[4] = {0, 0, 0, 255};
    glGenTextures(1, &d->tex_white); glBindTexture(GL_TEXTURE_2D, d->tex_white); glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, WHITE);
    set_tex_nearest(0);
    glGenTextures(1, &d->tex_neutral); glBindTexture(GL_TEXTURE_2D, d->tex_neutral);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, NEUTRAL);
    set_tex_nearest(0); glBindTexture(GL_TEXTURE_2D, 0);
    if (create_framebuffers(d)) { set_err(err, el, "FBO init failed (%dx%d, shadow %d)", d->w, d->h, d->profile.shadow_size); draw_gl_destroy(d); return NULL; }
    return d;
}

void draw_gl_destroy(DrawGL *d)
{
    if (!d) return;
    destroy_framebuffers(d);
    for (int i = 0; i < P_COUNT; i++) if (d->prog[i]) glDeleteProgram(d->prog[i]);
    for (int i = 0; i < ROBIN_MAX_TEX; i++) if (d->tex[i] && !d->tex_external[i]) glDeleteTextures(1, &d->tex[i]);
    glDeleteTextures(1, &d->tex_white); glDeleteTextures(1, &d->tex_neutral);
    GLuint samps[4] = {d->samp_lin, d->samp_lin_nomip, d->samp_nearest, d->samp_shadow}, bufs[5] = {d->ubo_frame, d->vb_static, d->vb_dyn, d->ib, d->ib_shell};
    glDeleteSamplers(4, samps); glDeleteBuffers(5, bufs); glDeleteBuffers(ROBIN_MAX_MAT, d->ubo_mats); glDeleteVertexArrays(3, d->vao);
    free(d->dyn_cpu); geom_scene_free(&d->sc); free(d);
}

void draw_gl_bind_tex_for_upload(DrawGL *d, int ti)
{
    if (!d || ti < 0 || ti >= ROBIN_MAX_TEX) return;
    if (d->tex[ti] && d->tex_external[ti]) { d->tex[ti] = 0; d->tex_external[ti] = 0; }
    if (!d->tex[ti]) glGenTextures(1, &d->tex[ti]);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, d->tex[ti]); glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    while (glGetError() != GL_NO_ERROR) {}
}

void draw_gl_finish_tex_upload(DrawGL *d, int ti)
{
    if (!d || ti < 0 || ti >= ROBIN_MAX_TEX || !d->tex[ti]) return;
    glBindTexture(GL_TEXTURE_2D, d->tex[ti]);
    while (glGetError() != GL_NO_ERROR) {}
    glGenerateMipmap(GL_TEXTURE_2D);
    int has_mip = (glGetError() == GL_NO_ERROR);
    d->tex_has_mip[ti] = (uint8_t)has_mip;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, has_mip ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, has_mip ? 1000 : 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    if (has_mip && d->caps.has_aniso && d->caps.max_aniso > 1.0f)
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, d->caps.max_aniso > 16.0f ? 16.0f : d->caps.max_aniso);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void draw_gl_set_texture_rgba(DrawGL *d, int ti, int w, int h, int is_srgb, const uint8_t *rgba)
{
    if (!d || ti < 0 || ti >= ROBIN_MAX_TEX || w <= 0 || h <= 0 || !rgba) return;
    draw_gl_bind_tex_for_upload(d, ti);
    glTexImage2D(GL_TEXTURE_2D, 0, is_srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    if (glGetError() != GL_NO_ERROR) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
        while (glGetError() != GL_NO_ERROR) {}
    }
    draw_gl_finish_tex_upload(d, ti);
}

void draw_gl_set_external_tex(DrawGL *d, int ti, uint32_t id)
{
    if (!d || ti < 0 || ti >= ROBIN_MAX_TEX) return;
    if (d->tex[ti] && !d->tex_external[ti]) glDeleteTextures(1, &d->tex[ti]);
    d->tex[ti] = (GLuint)id; d->tex_external[ti] = id ? 1 : 0;
}

int draw_gl_upload_textures_rtex(DrawGL *d, const BodyPack *pk, char *err, size_t el)
{
    if (!d || !pk) { set_err(err, el, "null DrawGL/BodyPack"); return -1; }
    uint32_t maxp = 0, ntex = pk->n_textures <= ROBIN_MAX_TEX ? pk->n_textures : ROBIN_MAX_TEX;
    for (uint32_t i = 0; i < ntex; i++) { uint32_t p = pk->textures[i].width * pk->textures[i].height; if (p > maxp) maxp = p; }
    uint8_t *buf = (uint8_t *)malloc((size_t)maxp * 4 + 16);
    if (!buf) { set_err(err, el, "OOM texture upload"); return -1; }
    for (uint32_t i = 0; i < ntex; i++) {
        const BodyTexture *bt = &pk->textures[i];
        char path[700]; snprintf(path, sizeof path, "%s/%s", pk->dir, body_str(pk, bt->file));
        uint32_t w = 0, h = 0, fl = 0;
        if (body_texture_read(path, &w, &h, &fl, buf, (size_t)maxp * 4) != 0) { free(buf); set_err(err, el, "cannot read %s", path); return -1; }
        draw_gl_set_texture_rgba(d, (int)i, (int)w, (int)h, ((bt->flags | fl) & BODY_TEX_SRGB) != 0, buf);
    }
    free(buf); return 0;
}

int draw_gl_resize(DrawGL *d, int width, int height)
{
    if (!d) return -1;
    width = width > 0 ? width : 1; height = height > 0 ? height : 1;
    if (d->w == width && d->h == height) return 0;
    d->w = width; d->h = height;
    return create_color_fbos_adaptive(d);
}

int draw_gl_set_tier(DrawGL *d, RobinGpuTier tier) { if (!d) return -1; d->profile = robin_gpu_build_profile(&d->caps, tier); return create_framebuffers(d); }
const RobinGpuCaps    *draw_gl_caps(const DrawGL *d)    { return d ? &d->caps : NULL; }
const RobinGpuProfile *draw_gl_profile(const DrawGL *d) { return d ? &d->profile : NULL; }

static void apply_cull(int c) { if (c == CULL_NONE) glDisable(GL_CULL_FACE); else { glEnable(GL_CULL_FACE); glCullFace(c == CULL_FRONT ? GL_FRONT : GL_BACK); } }

static void bind_slot(const DrawGL *d, const SlotDraw *sd, int pt_light)
{
    glBindBufferBase(GL_UNIFORM_BUFFER, 1, d->ubo_mats[sd->material]);
    for (int i = 0; i < 9; i++) {
        glActiveTexture((GLenum)(GL_TEXTURE0 + i));
        int ti = sd->tex[i], ok = (ti >= 0 && ti < ROBIN_MAX_TEX && d->tex[ti]);
        GLuint fallback = (i == 2 || i == 3) ? d->tex_neutral : d->tex_white;
        glBindTexture(GL_TEXTURE_2D, ok ? d->tex[ti] : fallback);
        glBindSampler((GLuint)i, (i == 1 && pt_light) ? d->samp_nearest : (ok && !d->tex_has_mip[ti] ? d->samp_lin_nomip : d->samp_lin));
    }
}

static void draw_slot(const SlotDraw *sd)
{
    glDrawElements(GL_TRIANGLES, (GLsizei)sd->index_count, GL_UNSIGNED_INT, (const void *)((uintptr_t)sd->index_start * sizeof(uint32_t)));
}

int draw_gl_frame(DrawGL *d, const BodyPack *pk, const BodyFrame *fr, const DrawView *v, int pose_dirty)
{
    if (!d || !pk || !fr || !v) return -1;
    if (pose_dirty || !d->has_vb) {
        geom_scene_build_vb(&d->sc, pk, fr, d->dyn_cpu);
        GLsizeiptr vb_sz = (GLsizeiptr)((size_t)d->n_verts * 13 * sizeof(float));
        glBindBuffer(GL_ARRAY_BUFFER, d->vb_dyn);
        glBufferData(GL_ARRAY_BUFFER, vb_sz, NULL, GL_STREAM_DRAW);
        glBufferSubData(GL_ARRAY_BUFFER, 0, vb_sz, d->dyn_cpu);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        d->has_vb = 1; d->shadow_valid = 0;
    }

    FrameCB fcb;
    geom_fill_frame_cb(&d->sc, pk, fr, v, d->w, d->h, d->profile.shadow_size, 1, &fcb);
    glBindBuffer(GL_UNIFORM_BUFFER, d->ubo_frame); glBufferSubData(GL_UNIFORM_BUFFER, 0, (GLsizeiptr)sizeof(FrameCB), &fcb);
    glBindBuffer(GL_UNIFORM_BUFFER, 0); glBindBufferBase(GL_UNIFORM_BUFFER, 0, d->ubo_frame);

    /* Pass 1: Shadow map (skipped when pose and light are unchanged) */
    int light_dirty = fabsf(fcb.light[0] - d->last_light[0]) > 1e-6f || fabsf(fcb.light[1] - d->last_light[1]) > 1e-6f ||
                      fabsf(fcb.light[2] - d->last_light[2]) > 1e-6f;
    if (!d->shadow_valid || light_dirty) {
        glBindFramebuffer(GL_FRAMEBUFFER, d->shadow_fbo); glViewport(0, 0, d->profile.shadow_size, d->profile.shadow_size);
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE); glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LESS);
        glDisable(GL_CULL_FACE); glDisable(GL_BLEND); CLEAR_DEPTH_1(); glClear(GL_DEPTH_BUFFER_BIT);
        glUseProgram(d->prog[P_SHADOW]); glBindVertexArray(d->vao[0]);
        for (int s = 0; s < d->sc.n_slots; s++) {
            const SlotDraw *sd = &d->sc.slots[s];
            if ((unsigned)sd->mesh < 32 && (fr->hidden_meshes & (1u << sd->mesh))) continue;
            if (sd->pass == 0 && !sd->eye && sd->index_count) draw_slot(sd);
        }
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        memcpy(d->last_light, fcb.light, sizeof d->last_light); d->shadow_valid = 1;
    }

    /* Pass 2: Main shaded pass */
    glBindFramebuffer(GL_FRAMEBUFFER, d->profile.msaa_samples >= 2 ? d->msaa_fbo : d->resolve_fbo);
    glViewport(0, 0, d->w, d->h); glClearColor(0.95f, 0.95f, 0.96f, 1.0f); CLEAR_DEPTH_1();
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LESS); glFrontFace(GL_CCW); glDisable(GL_BLEND);
    glActiveTexture((GLenum)(GL_TEXTURE0 + 9)); glBindTexture(GL_TEXTURE_2D, d->shadow_tex); glBindSampler(9, d->samp_shadow);

    glBindVertexArray(d->vao[0]);
    for (int s = 0; s < d->sc.n_slots; s++) {
        const SlotDraw *sd = &d->sc.slots[s];
        if ((unsigned)sd->mesh < 32 && (fr->hidden_meshes & (1u << sd->mesh))) continue;
        if (sd->pass != 0 || sd->eye || !sd->index_count) continue;
        apply_cull(sd->cull); bind_slot(d, sd, 0);
        if (sd->shader == BODY_SHADER_FACE) glUseProgram(d->prog[P_FACE]);
        else { glUseProgram(d->prog[P_BODY]); if (d->loc_taps_body >= 0) glUniform1i(d->loc_taps_body, d->profile.shadow_taps); }
        draw_slot(sd);
    }

    if (d->n_shell_idx > 0) {
        glBindVertexArray(d->vao[1]); apply_cull(CULL_FRONT); glUseProgram(d->prog[P_OUTLINE]);
        if (d->loc_taps_outline >= 0) glUniform1i(d->loc_taps_outline, d->profile.shadow_taps);
        for (int s = 0; s < d->sc.n_slots; s++) {
            const SlotDraw *sd = &d->sc.slots[s];
            if ((unsigned)sd->mesh < 32 && (fr->hidden_meshes & (1u << sd->mesh))) continue;
            if (!sd->pass || !sd->index_count) continue;
            bind_slot(d, sd, 0);
            if (d->loc_outline_is_face >= 0) glUniform1i(d->loc_outline_is_face, sd->shader == BODY_SHADER_FACE ? 1 : 0);
            draw_slot(sd);
        }
    }

    glDepthMask(GL_FALSE); glEnable(GL_BLEND); glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    if (v->floor) { glDisable(GL_CULL_FACE); glUseProgram(d->prog[P_FLOOR]); glBindVertexArray(d->vao[2]); glDrawArrays(GL_TRIANGLES, 0, 6); }
    glBindVertexArray(d->vao[0]);
    glUseProgram(d->prog[P_EYE]);
    for (int s = 0; s < d->sc.n_slots; s++) {
        const SlotDraw *sd = &d->sc.slots[s];
        if ((unsigned)sd->mesh < 32 && (fr->hidden_meshes & (1u << sd->mesh))) continue;
        if (sd->pass == 0 && sd->eye && sd->index_count) { apply_cull(sd->cull); bind_slot(d, sd, 1); draw_slot(sd); }
    }
    glDepthMask(GL_TRUE); glDisable(GL_BLEND); glActiveTexture((GLenum)(GL_TEXTURE0 + 9)); glBindTexture(GL_TEXTURE_2D, 0);

    /* Pass 3: MSAA blit + EEVEE Gaussian film resolve & sRGB OETF */
    if (d->profile.msaa_samples >= 2) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, d->msaa_fbo); glBindFramebuffer(GL_DRAW_FRAMEBUFFER, d->resolve_fbo);
        glReadBuffer(GL_COLOR_ATTACHMENT0); glBlitFramebuffer(0, 0, d->w, d->h, 0, 0, d->w, d->h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0); glViewport(0, 0, d->w, d->h);
    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDisable(GL_BLEND);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, d->resolve_tex); glBindSampler(0, d->samp_nearest);
    glUseProgram(d->prog[P_RESOLVE]);
    if (d->loc_resolve >= 0) glUniform4f(d->loc_resolve, ROBIN_FILTER_RADIUS, 1.0f, (float)d->profile.film_radius_px, 0.0f);
    glBindVertexArray(d->vao[2]); glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0); glBindTexture(GL_TEXTURE_2D, 0); glUseProgram(0);
    return 0;
}
