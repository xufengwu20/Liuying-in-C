/* main_web.c: Emscripten WebAssembly + WebGL2 host for Liuying. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <emscripten.h>
#include <emscripten/html5.h>

#include "body.h"
#include "live_app.h"
#include "gpu_profile.h"
#include "draw_gl.h"

static struct {
    int ready, uploaded, loop_on, ctx_lost, w, h;
    EMSCRIPTEN_WEBGL_CONTEXT_HANDLE ctx;
    BodyPack pk;
    LiveApp app;
    DrawGL *gl;
    double last_ms, fps_since;
    int draws;
    float fps;
    char gpu_info[512];
} g;

static void refresh_gpu_info(void)
{
    const RobinGpuCaps *c = g.gl ? draw_gl_caps(g.gl) : NULL;
    const RobinGpuProfile *p = g.gl ? draw_gl_profile(g.gl) : NULL;
    const char *r = (c && c->renderer[0]) ? c->renderer : "WebGL2 GPU";
    if (p)
        snprintf(g.gpu_info, sizeof g.gpu_info,
                 "%s | %s (%dx MSAA, %s, %dpx shadow, %d-tap, max %.1fx DPR)",
                 r, robin_gpu_tier_name(p->tier), p->msaa_samples,
                 p->use_hdr_f16 ? "RGBA16F" : "RGBA8",
                 p->shadow_size, p->shadow_taps, (double)p->max_dpr);
    else
        snprintf(g.gpu_info, sizeof g.gpu_info, "%s", r);
}

static void main_loop(void)
{
    if (!g.ready || !g.uploaded || !g.gl || g.ctx_lost) return;
    double now = emscripten_get_now();
    double dt = g.last_ms > 0.0 ? (now - g.last_ms) * 0.001 : (1.0 / 60.0);
    g.last_ms = now;
    dt = dt < 0.0 ? 0.0 : (dt > 0.1 ? 0.1 : dt);
    double aspect = (double)(g.w > 0 ? g.w : 1) / (double)(g.h > 0 ? g.h : 1);
    if (live_app_step(&g.app, dt, aspect)) {
        draw_gl_frame(g.gl, &g.pk, &g.app.fr, &g.app.view, g.app.pose_dirty);
        ++g.draws;
    }
    if (now - g.fps_since >= 750.0) {
        g.fps = (float)(1000.0 * g.draws / (now - g.fps_since));
        g.draws = 0;
        g.fps_since = now;
    }
}

/* Returns 0 on success: BodyPack takes direct ownership of pack_buf (JS must NOT free it).
 * Returns <0 on failure: pack_buf is NOT freed by C (JS must free it). side_buf is never owned. */
EMSCRIPTEN_KEEPALIVE
int liuying_web_init(const uint8_t *pack_buf, int pack_len,
                   const uint8_t *side_buf, int side_len, int w, int h)
{
    if (!pack_buf || pack_len <= 0 || !side_buf || side_len <= 0) return -1;

    if (g.ready) {
        if (g.gl) { draw_gl_destroy(g.gl); g.gl = NULL; }
        live_app_free(&g.app);
        body_free(&g.pk);
        g.ready = 0;
    }

    g.w = w > 0 ? w : 1280;
    g.h = h > 0 ? h : 720;

    if (!g.ctx) {
        EmscriptenWebGLContextAttributes a;
        emscripten_webgl_init_context_attributes(&a);
        a.majorVersion = 2;
        a.minorVersion = 0;
        a.antialias = a.alpha = a.depth = a.stencil = a.preserveDrawingBuffer = 0;
        a.powerPreference = EM_WEBGL_POWER_PREFERENCE_HIGH_PERFORMANCE;
        g.ctx = emscripten_webgl_create_context("#canvas", &a);
        if (g.ctx <= 0) { g.ctx = 0; return -2; }
    }
    if (emscripten_webgl_make_context_current(g.ctx) != EMSCRIPTEN_RESULT_SUCCESS) return -3;
    emscripten_webgl_enable_extension(g.ctx, "WEBGL_debug_renderer_info");

    char err[512] = "";
    /* take_ownership = 1 avoids duplicating the pack buffer in WASM RAM */
    if (body_load_mem(&g.pk, pack_buf, (size_t)pack_len, "assets/liuying_runtime", 1, err, sizeof err) != 0) {
        fprintf(stderr, "body_load_mem failed: %s\n", err);
        return -4;
    }

    double aspect = (double)g.w / (double)g.h;
    if (live_app_init(&g.app, &g.pk, 1, 1, aspect, err, sizeof err) != 0) {
        fprintf(stderr, "live_app_init failed: %s\n", err);
        g.pk.data = NULL; /* leave pack_buf for JS to free on error */
        body_free(&g.pk);
        return -5;
    }

    g.gl = draw_gl_create(&g.pk, side_buf, (size_t)side_len, g.w, g.h,
                          ROBIN_GPU_AUTO, NULL, err, sizeof err);
    if (!g.gl) {
        fprintf(stderr, "draw_gl_create failed: %s\n", err);
        live_app_free(&g.app);
        g.pk.data = NULL;
        body_free(&g.pk);
        return -6;
    }

    g.last_ms = emscripten_get_now();
    g.fps = 0.0f;
    g.uploaded = 0;
    g.ready = 1;
    g.app.dirty = 1;
    refresh_gpu_info();

    if (!g.loop_on) {
        g.loop_on = 1;
        emscripten_set_main_loop(main_loop, 0, 0);
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE int liuying_web_tex_count(void) { return g.ready ? (int)g.pk.n_textures : 0; }
EMSCRIPTEN_KEEPALIVE const char *liuying_web_tex_file(int i) {
    return (g.ready && i >= 0 && (uint32_t)i < g.pk.n_textures)
        ? body_str(&g.pk, g.pk.textures[i].file) : "";
}
EMSCRIPTEN_KEEPALIVE int liuying_web_tex_is_srgb(int i) {
    return (g.ready && i >= 0 && (uint32_t)i < g.pk.n_textures)
        ? ((g.pk.textures[i].flags & BODY_TEX_SRGB) ? 1 : 0) : 0;
}
EM_JS(int, js_upload_bound_tex_img, (int srgb), {
    var img = window.__liuyingUploadImg;
    var ctx = (typeof GL !== 'undefined' && GL.currentContext) ? GL.currentContext.GLctx : null;
    if (!img || !ctx) return -1;
    ctx.pixelStorei(ctx.UNPACK_ALIGNMENT, 1);
    ctx.pixelStorei(ctx.UNPACK_FLIP_Y_WEBGL, 1);
    ctx.pixelStorei(ctx.UNPACK_PREMULTIPLY_ALPHA_WEBGL, 0);
    ctx.pixelStorei(ctx.UNPACK_COLORSPACE_CONVERSION_WEBGL, ctx.NONE);
    while (ctx.getError() !== ctx.NO_ERROR) {}
    ctx.texImage2D(ctx.TEXTURE_2D, 0, srgb ? ctx.SRGB8_ALPHA8 : ctx.RGBA8, ctx.RGBA, ctx.UNSIGNED_BYTE, img);
    var err = ctx.getError();
    ctx.pixelStorei(ctx.UNPACK_FLIP_Y_WEBGL, 0);
    return err === ctx.NO_ERROR ? 0 : -2;
});

EMSCRIPTEN_KEEPALIVE int liuying_web_upload_tex_img(int i, int srgb) {
    if (!g.ready || !g.gl || g.ctx_lost) return -1;
    draw_gl_bind_tex_for_upload(g.gl, i);
    int rc = js_upload_bound_tex_img(srgb);
    if (rc == 0) {
        draw_gl_finish_tex_upload(g.gl, i);
        g.app.dirty = 1;
    }
    return rc;
}
EMSCRIPTEN_KEEPALIVE void liuying_web_set_context_lost(int lost) { g.ctx_lost = lost ? 1 : 0; }
EMSCRIPTEN_KEEPALIVE void liuying_web_resize(int w, int h) {
    g.w = w > 0 ? w : 1; g.h = h > 0 ? h : 1;
    if (!g.ready || !g.gl) return;
    live_app_resize(&g.app, (double)g.w / (double)g.h);
    draw_gl_resize(g.gl, g.w, g.h);
    g.app.dirty = 1;
}
EMSCRIPTEN_KEEPALIVE void liuying_web_set_tier(int tier) {
    if (tier < ROBIN_GPU_AUTO || tier > ROBIN_GPU_LOW) tier = ROBIN_GPU_AUTO;
    if (!g.ready || !g.gl) return;
    draw_gl_set_tier(g.gl, (RobinGpuTier)tier);
    refresh_gpu_info();
    g.app.dirty = 1;
}
EMSCRIPTEN_KEEPALIVE int liuying_web_get_tier(void) {
    const RobinGpuProfile *p = (g.ready && g.gl) ? draw_gl_profile(g.gl) : NULL;
    return p ? (int)p->tier : ROBIN_GPU_AUTO;
}
EMSCRIPTEN_KEEPALIVE float liuying_web_max_dpr(void) {
    const RobinGpuProfile *p = (g.ready && g.gl) ? draw_gl_profile(g.gl) : NULL;
    return p ? p->max_dpr : 2.0f;
}
EMSCRIPTEN_KEEPALIVE const char *liuying_web_gpu_info(void) { return g.gpu_info; }
EMSCRIPTEN_KEEPALIVE void liuying_web_orbit(float dx, float dy) { if (g.ready) live_app_orbit_delta(&g.app, dx, dy); }
EMSCRIPTEN_KEEPALIVE void liuying_web_pan(float dx, float dy, int vh) { if (g.ready) live_app_pan_delta(&g.app, dx, dy, vh > 0 ? vh : 1); }
EMSCRIPTEN_KEEPALIVE void liuying_web_zoom(float n) { if (g.ready) live_app_zoom_delta(&g.app, n); }
EMSCRIPTEN_KEEPALIVE int liuying_web_expression(int preset) {
    return g.ready ? live_app_expression(&g.app,preset) : -1;
}
EMSCRIPTEN_KEEPALIVE void liuying_web_key(int k, int shift) { if (g.ready) live_app_key(&g.app, k, shift); }
EMSCRIPTEN_KEEPALIVE void liuying_web_preset(int i) { if (g.ready) live_app_preset(&g.app, i); }
EMSCRIPTEN_KEEPALIVE void liuying_web_start(void) {
    g.last_ms = g.fps_since = emscripten_get_now();
    g.draws = 0;
    g.uploaded = g.app.dirty = g.app.repose = 1;
}
EMSCRIPTEN_KEEPALIVE int liuying_web_clip_count(void) { return g.ready ? (int)g.pk.n_clips : 0; }
EMSCRIPTEN_KEEPALIVE const char *liuying_web_clip_name(int i) {
    return g.ready && (unsigned)i < g.pk.n_clips ? body_str(&g.pk,g.pk.clips[i].name) : "";
}
EMSCRIPTEN_KEEPALIVE int liuying_web_play(int i) { return g.ready ? live_app_play_clip(&g.app,i) : -1; }
EMSCRIPTEN_KEEPALIVE int liuying_web_clip(void) { return g.ready ? g.app.baked.clip : -1; }
EMSCRIPTEN_KEEPALIVE int liuying_web_frames(void) {
    int i = liuying_web_clip();
    return i < 0 ? 0 : (int)g.pk.clips[i].n_frames;
}
EMSCRIPTEN_KEEPALIVE int liuying_web_frame(void) { return (int)g.app.baked.frame; }
EMSCRIPTEN_KEEPALIVE int liuying_web_paused(void) { return g.app.paused; }
EMSCRIPTEN_KEEPALIVE int liuying_web_toggle(int key) {
    const BakedPlayer *b = &g.app.baked;
    if (key == ROBIN_KEY_T) return g.app.cam.follow;
    if (key == ROBIN_KEY_3) return b->n_props ? b->props[0].lock_fingers : -1;
    int i = key - ROBIN_KEY_1;
    return (unsigned)i < (unsigned)b->n_props ? b->props[i].visible : -1;
}
EMSCRIPTEN_KEEPALIVE float liuying_web_fps(void) { return g.fps; }
