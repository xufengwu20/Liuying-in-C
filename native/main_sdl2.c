/* main_sdl2.c: Unified cross-platform native host (Windows, macOS, Linux, Android, HarmonyOS 2-4). */
#include <SDL.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "live_app.h"
#include "draw_gl.h"

static int file_exists(const char *p) { FILE *f = (p && p[0]) ? fopen(p, "rb") : NULL; if (f) fclose(f); return f != NULL; }

static int resolve_pack(const char *arg, const char *exe_dir, char *out, size_t cap)
{
    if (arg && arg[0]) { snprintf(out, cap, "%s", arg); return file_exists(out); }
    static const char *const CANDS[] = {
        "pack/robin.pack", "assets/robin.pack", "robin.pack", "web/assets/robin.pack",
        "../web/assets/robin.pack", "../pack/robin.pack", "../../robin_live/pack/robin.pack"
    };
    for (int pass = 0; pass < 2; pass++) {
        const char *pfx = pass ? "" : (exe_dir ? exe_dir : "");
        if (!pass && !pfx[0]) continue;
        for (size_t i = 0; i < sizeof(CANDS) / sizeof(CANDS[0]); i++) {
            snprintf(out, cap, "%s%s", pfx, CANDS[i]);
            if (file_exists(out)) return 1;
        }
#ifdef __APPLE__
        if (!pass) { snprintf(out, cap, "%s../Resources/pack/robin.pack", pfx); if (file_exists(out)) return 1; }
#endif
    }
    snprintf(out, cap, "pack/robin.pack");
    return 0;
}

static RobinGpuTier parse_quality(const char *s)
{
    if (!s) return ROBIN_GPU_AUTO;
    if (robin_stristr(s, "ultra")) return ROBIN_GPU_ULTRA;
    if (robin_stristr(s, "high"))  return ROBIN_GPU_HIGH;
    if (robin_stristr(s, "med"))   return ROBIN_GPU_MEDIUM;
    if (robin_stristr(s, "low"))   return ROBIN_GPU_LOW;
    return ROBIN_GPU_AUTO;
}

static int map_sdl_key(SDL_Keycode sym)
{
    static const struct { SDL_Keycode s; int rk; } T[] = {
        {SDLK_ESCAPE, ROBIN_KEY_ESC}, {SDLK_LEFT, ROBIN_KEY_LEFT}, {SDLK_RIGHT, ROBIN_KEY_RIGHT},
        {SDLK_RETURN, ROBIN_KEY_ENTER}, {SDLK_KP_ENTER, ROBIN_KEY_ENTER}, {SDLK_g, ROBIN_KEY_G},
        {SDLK_u, ROBIN_KEY_U}, {SDLK_SPACE, ROBIN_KEY_SPACE}, {SDLK_p, ROBIN_KEY_P},
        {SDLK_h, ROBIN_KEY_H}, {SDLK_j, ROBIN_KEY_J}, {SDLK_k, ROBIN_KEY_K}, {SDLK_o, ROBIN_KEY_O},
        {SDLK_BACKSPACE, ROBIN_KEY_BACKSPACE}, {SDLK_x, ROBIN_KEY_X}, {SDLK_i, ROBIN_KEY_I},
        {SDLK_l, ROBIN_KEY_L}, {SDLK_b, ROBIN_KEY_B}, {SDLK_a, ROBIN_KEY_A}, {SDLK_f, ROBIN_KEY_F},
        {SDLK_m, ROBIN_KEY_M}, {SDLK_t, ROBIN_KEY_T}, {SDLK_HOME, ROBIN_KEY_HOME}, {SDLK_r, ROBIN_KEY_R},
        {SDLK_0, ROBIN_KEY_0}, {SDLK_F1, ROBIN_KEY_F1}, {SDLK_F2, ROBIN_KEY_F2}, {SDLK_F3, ROBIN_KEY_F3},
        {SDLK_F4, ROBIN_KEY_F4}, {SDLK_1, ROBIN_KEY_1}, {SDLK_2, ROBIN_KEY_2}, {SDLK_3, ROBIN_KEY_3},
        {SDLK_4, ROBIN_KEY_4}, {SDLK_5, ROBIN_KEY_5}, {SDLK_6, ROBIN_KEY_6}, {SDLK_7, ROBIN_KEY_7}
    };
    for (size_t i = 0; i < sizeof(T) / sizeof(T[0]); i++) if (T[i].s == sym) return T[i].rk;
    return ROBIN_KEY_NONE;
}

static void *sdl_get_proc(const char *name) { return SDL_GL_GetProcAddress(name); }

static void set_gl_attrs(int gles)
{
    SDL_GL_ResetAttributes();
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_RED_SIZE, 8); SDL_GL_SetAttribute(SDL_GL_GREEN_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_BLUE_SIZE, 8); SDL_GL_SetAttribute(SDL_GL_ALPHA_SIZE, 8);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, gles ? SDL_GL_CONTEXT_PROFILE_ES : SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, gles ? 0 : 3);
#ifdef __APPLE__
    if (!gles) SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG);
#endif
}

int main(int argc, char **argv)
{
    const char *pack_arg = NULL;
    int width = 1280, height = 720, in_place = 1, auto_blinks = 1;
    RobinGpuTier tier = ROBIN_GPU_AUTO;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--keys") || !strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
            puts("Robin Live (SDL2) — robin_live [--pack <path>] [--quality auto|ultra|high|medium|low] [--size WxH] [--root-motion] [--no-blinks]\n"
                 "  Mouse / Touch : Left/1-finger orbit | Wheel/pinch zoom | Right/Mid/2-finger pan | Double-tap preset\n"
                 "  Camera / Tier : F1-F4 (Full/Waist/Face/Behind) | Home/R/0 reset | T follow | F5-F8 Ultra/High/Med/Low\n"
                 "  Baked clips   : Left/Right change | Enter restart | Space pause | 1 sword | 2 device | 3 finger lock\n"
                 "  Gestures/Face : Left/Right select | Enter/G play | Shift+Enter hold | U release | I idle | X stop | 1-7 moods\n"
                 "                  L look | F face | B blink | A auto-blink | M mouth | H/J skirt | K/O eye | Space/P pause | Esc quit");
            return 0;
        }
        if (!strcmp(argv[i], "--pack") && i + 1 < argc) pack_arg = argv[++i];
        else if (!strcmp(argv[i], "--quality") && i + 1 < argc) tier = parse_quality(argv[++i]);
        else if (!strcmp(argv[i], "--root-motion")) in_place = 0;
        else if (!strcmp(argv[i], "--no-blinks")) auto_blinks = 0;
        else if (!strcmp(argv[i], "--size") && i + 1 < argc) {
            int w = 0, h = 0;
            if (sscanf(argv[++i], "%dx%d", &w, &h) == 2 && w >= 160 && h >= 120) { width = w; height = h; }
        }
    }

#ifdef SDL_HINT_WINDOWS_DPI_AWARENESS
    SDL_SetHint(SDL_HINT_WINDOWS_DPI_AWARENESS, "permonitorv2");
#endif
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS | SDL_INIT_TIMER) != 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError()); return 1;
    }
    char *base = SDL_GetBasePath();
    char pack_path[1024], err[512] = "";
    int found = resolve_pack(pack_arg, base, pack_path, sizeof pack_path);
    if (base) SDL_free(base);
    if (!found) { fprintf(stderr, "Could not locate robin.pack (tried '%s'). Pass --pack <path>.\n", pack_path); SDL_Quit(); return 1; }

    BodyPack pk;
    if (body_load(&pk, pack_path, err, sizeof err)) { fprintf(stderr, "body_load failed: %s\n", err); SDL_Quit(); return 1; }

    Uint32 flags = SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
#if defined(__ANDROID__) || defined(ROBIN_GLES3)
    int want_gles = 1; flags |= SDL_WINDOW_FULLSCREEN;
#else
    int want_gles = 0;
#endif
    set_gl_attrs(want_gles);
    SDL_Window *win = SDL_CreateWindow("Robin Live", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, width, height, flags);
    SDL_GLContext ctx = win ? SDL_GL_CreateContext(win) : NULL;
    if (!win || !ctx) {
        fprintf(stderr, "Window/GL init failed: %s\n", SDL_GetError());
        if (win) SDL_DestroyWindow(win);
        body_free(&pk); SDL_Quit(); return 1;
    }
    SDL_GL_MakeCurrent(win, ctx); SDL_GL_SetSwapInterval(1);

    int dw = width, dh = height;
    SDL_GL_GetDrawableSize(win, &dw, &dh);
    dw = dw > 0 ? dw : 1; dh = dh > 0 ? dh : 1;
    DrawGL *gl = draw_gl_create(&pk, NULL, 0, dw, dh, tier, sdl_get_proc, err, sizeof err);
    if (!gl) {
        fprintf(stderr, "draw_gl_create failed: %s\n", err);
        SDL_GL_DeleteContext(ctx); SDL_DestroyWindow(win); body_free(&pk); SDL_Quit(); return 1;
    }
    if (draw_gl_upload_textures_rtex(gl, &pk, err, sizeof err)) fprintf(stderr, "Warning: texture upload: %s\n", err);

    LiveApp app;
    double aspect = (double)dw / (double)dh;
    if (live_app_init(&app, &pk, in_place, auto_blinks, aspect, err, sizeof err)) {
        fprintf(stderr, "live_app_init failed: %s\n", err);
        draw_gl_destroy(gl); SDL_GL_DeleteContext(ctx); SDL_DestroyWindow(win); body_free(&pk); SDL_Quit(); return 1;
    }

    const RobinGpuCaps *c = draw_gl_caps(gl);
    const RobinGpuProfile *p = draw_gl_profile(gl);
    printf("Robin Live (SDL2)\n  Pack    : %s\n  GPU     : %s (%s)\n"
           "  Profile : %s (MSAA %dx, %s, shadow %dpx / %d taps)\n",
           pack_path, c ? c->renderer : "?", c ? c->vendor : "?",
           p ? robin_gpu_tier_name(p->tier) : "?", p ? p->msaa_samples : 0,
           (p && p->use_hdr_f16) ? "HDR" : "RGBA8", p ? p->shadow_size : 0, p ? p->shadow_taps : 0);

    int orbit = 0, pan = 0, fingers = 0, mg_on = 0, touch_preset = 0, title_dirty = 1;
    float mg_x = 0.0f, mg_y = 0.0f;
    Uint64 last_tap = 0, freq = SDL_GetPerformanceFrequency(), prev = SDL_GetPerformanceCounter();
    double title_t = 0.0;

    while (!app.closed) {
        int ww = 1, wh = 1;
        SDL_GetWindowSize(win, &ww, &wh);
        if (wh < 1) wh = 1;

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            switch (e.type) {
            case SDL_QUIT: app.closed = 1; break;
            case SDL_WINDOWEVENT:
                if (e.window.event == SDL_WINDOWEVENT_SIZE_CHANGED || e.window.event == SDL_WINDOWEVENT_RESIZED ||
                    e.window.event == SDL_WINDOWEVENT_DISPLAY_CHANGED) {
                    int ndw = dw, ndh = dh;
                    SDL_GL_GetDrawableSize(win, &ndw, &ndh);
                    ndw = ndw > 0 ? ndw : 1; ndh = ndh > 0 ? ndh : 1;
                    if (ndw != dw || ndh != dh) {
                        dw = ndw; dh = ndh; aspect = (double)dw / (double)dh;
                        draw_gl_resize(gl, dw, dh); live_app_resize(&app, aspect);
                    }
                    app.dirty = 1;
                } else if (e.window.event == SDL_WINDOWEVENT_EXPOSED) {
                    app.dirty = 1;
                }
                break;
            case SDL_KEYDOWN:
                if (!e.key.repeat) {
                    SDL_Keycode sym = e.key.keysym.sym;
                    const char *keys="zxcvbn";
                    const char *face=(sym>=SDLK_a && sym<=SDLK_z) ? strchr(keys,(int)sym) : NULL;
                    if (face && !live_app_expression(&app,(int)(face-keys))) break;
                    if (sym >= SDLK_F5 && sym <= SDLK_F8) {
                        draw_gl_set_tier(gl, (RobinGpuTier)(ROBIN_GPU_ULTRA + (int)(sym - SDLK_F5)));
                        app.dirty = title_dirty = 1;
                    } else {
                        int rk = map_sdl_key(sym);
                        if (rk != ROBIN_KEY_NONE) { live_app_key(&app, rk, (e.key.keysym.mod & KMOD_SHIFT) != 0); title_dirty = 1; }
                    }
                }
                break;
            case SDL_MOUSEBUTTONDOWN: case SDL_MOUSEBUTTONUP:
                if (e.button.which == SDL_TOUCH_MOUSEID) break;
                if (e.button.button == SDL_BUTTON_LEFT) orbit = (e.type == SDL_MOUSEBUTTONDOWN);
                else if (e.button.button == SDL_BUTTON_RIGHT || e.button.button == SDL_BUTTON_MIDDLE) pan = (e.type == SDL_MOUSEBUTTONDOWN);
                break;
            case SDL_MOUSEMOTION:
                if (e.motion.which == SDL_TOUCH_MOUSEID) break;
                if (orbit) live_app_orbit_delta(&app, (float)e.motion.xrel, (float)e.motion.yrel);
                if (pan) live_app_pan_delta(&app, (float)e.motion.xrel, (float)e.motion.yrel, wh);
                break;
            case SDL_MOUSEWHEEL:
                if (e.wheel.which != SDL_TOUCH_MOUSEID && e.wheel.y)
                    live_app_zoom_delta(&app, (float)e.wheel.y * (e.wheel.direction == SDL_MOUSEWHEEL_FLIPPED ? -1.0f : 1.0f));
                break;
            case SDL_FINGERDOWN:
                if (++fingers == 1) {
                    Uint64 t = SDL_GetTicks64();
                    if (t - last_tap < 280) { live_app_preset(&app, (touch_preset = (touch_preset + 1) % 4)); last_tap = 0; }
                    else last_tap = t;
                }
                if (fingers < 2) mg_on = 0;
                break;
            case SDL_FINGERUP: if (fingers > 0) fingers--; if (fingers < 2) mg_on = 0; break;
            case SDL_FINGERMOTION:
                if (fingers == 1) live_app_orbit_delta(&app, e.tfinger.dx * (float)ww, e.tfinger.dy * (float)wh);
                break;
            case SDL_MULTIGESTURE:
                if (e.mgesture.numFingers >= 2) {
                    if (fabsf(e.mgesture.dDist) > 1e-5f) live_app_zoom_delta(&app, e.mgesture.dDist * 14.0f);
                    if (mg_on) live_app_pan_delta(&app, (e.mgesture.x - mg_x) * (float)ww, (e.mgesture.y - mg_y) * (float)wh, wh);
                    mg_x = e.mgesture.x; mg_y = e.mgesture.y; mg_on = 1;
                }
                break;
            }
        }

        Uint64 now = SDL_GetPerformanceCounter();
        double dt = (double)(now - prev) / (double)freq; prev = now;
        dt = dt < 0.0 ? 0.0 : (dt > 0.1 ? 0.1 : dt);
        if (live_app_step(&app, dt, aspect)) { draw_gl_frame(gl, &pk, &app.fr, &app.view, app.pose_dirty); SDL_GL_SwapWindow(win); }
        else SDL_Delay(8);
        if (title_dirty || (title_t += dt) >= 0.25) {
            char st[256], title[512];
            live_app_status_text(&app, st, sizeof st);
            p = draw_gl_profile(gl);
            snprintf(title, sizeof title, "Robin Live | %s | [%s %dxMSAA] %s", st,
                     p ? robin_gpu_tier_name(p->tier) : "?", p ? p->msaa_samples : 0, (c && c->renderer[0]) ? c->renderer : "GPU");
            SDL_SetWindowTitle(win, title); title_dirty = 0; title_t = 0.0;
        }
    }
    live_app_free(&app); draw_gl_destroy(gl); SDL_GL_DeleteContext(ctx); SDL_DestroyWindow(win); body_free(&pk); SDL_Quit();
    return 0;
}
