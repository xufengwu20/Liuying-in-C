/* live_app.c: portable pure-C11 live character controller. */
#include "live_app.h"
#include "static_pose.h"
#include "rmath.h"
#include <stdio.h>

#define ORBIT_RAD_PER_PX 0.006f
#define ZOOM_PER_NOTCH 0.08f
#define CAM_EASE_S 0.6
#define MOUTH_SYL_S 0.22
#define MOUTH_REST_S 0.30

static const char *const MOUTH_KEYS[5] = {
    "Fac_Mth_AaTalk", "Fac_Mth_Ee", "Fac_Mth_Ii", "Fac_Mth_Uu", "Fac_Mth_UuOo"
};
static const float VOWEL_W[5][5] = {
    {1.0f,0,0,0,0}, {0.55f,0.35f,0,0,0}, {0,0,0.9f,0,0}, {0.2f,0,0,0,0.9f}, {0,0,0,0.6f,0.4f}
};
static const char *const EYE_BONES[4] = {
    "Skn_L_Eye", "Skn_R_Eye", "Skn_L_Highlights", "Skn_R_Highlights"
};
static const char *const MOOD_KEYS[7] = {
    "calm", "warm", "cheerful", "serious", "urgent", "concerned", "surprised"
};

static double urand(uint32_t *r) { *r = *r * 1664525u + 1013904223u; return (double)(*r >> 8) / 16777216.0; }
static void set_err(char *e, size_t n, const char *m) { if (e && n) snprintf(e, n, "%s", m ? m : ""); }

static int idle_clip(const BodyPack *pk) {
    size_t len = 0; const char *v = body_setting(pk, "motion_preview.IDLE", &len);
    char nm[160] = "";
    if (v) {
        const char *q = memchr(v, '"', len), *e = q ? memchr(q + 1, '"', len - (size_t)(q + 1 - v)) : NULL;
        if (e && (size_t)(e - q - 1) < sizeof nm) { memcpy(nm, q + 1, (size_t)(e - q - 1)); nm[e - q - 1] = '\0'; }
    }
    return nm[0] ? body_find_clip(pk, nm) : -1;
}

static void live_place(LiveApp *a, BodyFrame *fr, int track_off) {
    float tm[3] = { fr->arm_world[12], fr->arm_world[13], fr->arm_world[14] };
    if (a->in_place) {
        const float *rl = a->pk->info->rest_loc;
        float t[16] = { 1,0,0,0, 0,1,0,0, 0,0,1,0, rl[0],rl[1],rl[2],1 }, tmp[16];
        body_mat4_mul(tmp, a->pk->info->arm_parent, t);
        body_mat4_mul(fr->arm_world, tmp, a->pk->info->arm_rs);
    }
    fr->arm_world[14] -= a->ground;
    if (track_off) for (int k = 0; k < 3; k++) a->off[k] = tm[k] - fr->arm_world[12 + k];
}

/* UTF-8 names, independent of pack order and compiler code page. */
static const struct { const char *name; float weight[6]; } expressions[] = {
    {"\xe5\x9b\xb0\xe3\x82\x8b", {0.00f, 0.00f, 0.00f, 0.46f, 0.00f, 0.36f}}, /* 困る */
    {"\xe3\x81\xab\xe3\x81\x93\xe3\x82\x8a", {0.00f, 0.00f, 0.42f, 0.00f, 0.00f, 0.00f}}, /* にこり */
    {"\xe6\x80\x92\xe3\x82\x8a", {0.00f, 0.76f, 0.00f, 0.00f, 0.00f, 0.00f}}, /* 怒り */
    {"\xe4\xb8\x8a", {0.00f, 0.00f, 0.00f, 0.00f, 0.60f, 0.00f}}, /* 上 */
    {"\xe7\xac\x91\xe3\x81\x84", {0.00f, 0.00f, 0.19f, 0.10f, 0.00f, 0.00f}}, /* 笑い */
    {"\xe7\x9e\xb3\xe5\xb0\x8f", {0.00f, 0.00f, 0.00f, 0.00f, 0.10f, 0.00f}}, /* 瞳小 */
    {"\xef\xbd\xb7\xef\xbe\x98\xef\xbd\xaf", {0.00f, 0.32f, 0.00f, 0.00f, 0.00f, 0.00f}}, /* ｷﾘｯ */
    {"\xe3\x81\x98\xe3\x81\xa8\xe7\x9b\xae", {0.00f, 0.00f, 0.00f, 0.00f, 0.00f, 0.59f}}, /* じと目 */
    {"\xe3\x81\xb3\xe3\x81\xa3\xe3\x81\x8f\xe3\x82\x8a", {0.00f, 0.00f, 0.00f, 0.00f, 0.72f, 0.00f}}, /* びっくり */
    {"\xe3\x81\x82", {0.00f, 0.00f, 0.14f, 0.00f, 0.00f, 0.00f}}, /* あ */
    {"\xe5\x8f\xa3\xe6\xa8\xaa\xe7\xbc\xa9\xe3\x81\x92", {0.00f, 0.00f, 0.00f, 0.22f, 0.25f, 0.20f}}, /* 口横缩げ */
    {"\xe5\x8f\xa3\xe8\xa7\x92\xe4\xb8\x8a\xe3\x81\x92", {0.00f, 0.00f, 0.65f, 0.16f, 0.00f, 0.00f}}, /* 口角上げ */
    {"\xe5\x8f\xa3\xe8\xa7\x92\xe4\xb8\x8b\xe3\x81\x92", {0.00f, 0.38f, 0.00f, 0.00f, 0.72f, 0.35f}}, /* 口角下げ */
    {"\xe7\x85\xa7\xe3\x82\x8c", {0.00f, 0.00f, 0.00f, 1.00f, 0.00f, 0.00f}}, /* 照れ */
};
#define EXPR_KEYS (sizeof expressions / sizeof expressions[0])
#define EXPR_TIME 0.20

static void expression_init(LiveApp *a) {
    _Static_assert(EXPR_KEYS == sizeof a->expression.index / sizeof(int), "expression index size");
    for (unsigned k=0;k<EXPR_KEYS;k++) {
        unsigned i=0;
        for (;i<a->pk->n_shapes;i++)
            if (!strcmp(body_str(a->pk,a->pk->shapes[i].name),expressions[k].name)) break;
        if (i==a->pk->n_shapes) return;
        a->expression.index[k]=(int)i;
    }
    a->expression.available=1;
    a->expression.mix[0]=1;
}

int live_app_expression(LiveApp *a,int preset) {
    if (!a || !a->expression.available || (unsigned)preset>=6) return -1;
    if (preset==a->expression.target) return 0;
    memcpy(a->expression.from,a->expression.mix,sizeof a->expression.mix);
    a->expression.target=preset;
    a->expression.remaining=EXPR_TIME;
    a->dirty=1;
    return 0;
}

static void expression_step(LiveApp *a,double dt) {
    if (a->expression.remaining<=0) return;
    a->expression.remaining=fmax(0,a->expression.remaining-dt);
    if (a->expression.remaining<1e-9) a->expression.remaining=0;
    float t=(float)(1-a->expression.remaining/EXPR_TIME);
    t=t*t*(3-2*t);
    for (int j=0;j<6;j++)
        a->expression.mix[j]=(1-t)*a->expression.from[j]+t*(j==a->expression.target);
    a->dirty=a->repose=1;
}

/* Always start with fresh sampled channels, even while paused. */
static void expression_apply(const LiveApp *a,float *sv) {
    if (!a->expression.available || a->expression.mix[0]==1) return;
    for (unsigned k=0;k<EXPR_KEYS;k++) {
        int i=a->expression.index[k];
        float base=sv[i], extra=0;
        for (int j=1;j<6;j++)
            if (expressions[k].weight[j]>0)
                extra+=a->expression.mix[j]*fmaxf(0,expressions[k].weight[j]-base);
        if (extra>0) sv[i]=fminf(base+extra,a->pk->shapes[i].slider_max);
    }
}

#include "baked_player.h"

static void frame_finish(const BodyPack *pk, BodyFrame *fr) { body_skin(pk, fr); body_attach_world(pk, fr); }

static void live_pre(LiveApp *a, const float *campos) {
    if (a->look_cam && campos) {
        float p[3] = { campos[0] + a->off[0], campos[1] + a->off[1], campos[2] + a->off[2] };
        motion_look_at(a->m, p);
    }
    if (a->blinks && a->t + 1e-9 >= a->next_blink) {
        int r = motion_blink(a->m);
        a->next_blink = a->t + (r == 0 ? 2.5 + 4.0 * urand(&a->brng) : 0.5);
    }
    if (a->mouth_on) {
        double tau = a->t - a->mouth_t0, ph = fmod(tau < 0.0 ? 0.0 : tau, 5.0 * MOUTH_SYL_S + MOUTH_REST_S);
        memset(a->mval, 0, sizeof(float) * a->pk->n_shapes);
        if (ph < 5.0 * MOUTH_SYL_S) {
            int v = (int)(ph / MOUTH_SYL_S); if (v > 4) v = 4;
            double s = sin(M_PI * (ph - v * MOUTH_SYL_S) / MOUTH_SYL_S); float env = (float)(s * s);
            for (uint32_t i = 0; i < a->pk->n_shapes; i++)
                if (a->mkey[i] >= 0) a->mval[i] = VOWEL_W[v][a->mkey[i]] * env;
        }
        motion_mouth(a->m, a->mval, 1);
    }
}

static void live_out(LiveApp *a) {
    motion_step(a->m, 0.0, &a->fr);
    if (!a->pu || (!a->sq_on && !a->gl_on)) return;
    if (!a->full.chan && body_frame_init(&a->full, a->pk) != 0) return;
    pupil_step(a->pu, a->m, 0.0, &a->full);
    for (int k = 0; k < 4; k++) {
        int b = a->eye[k]; if (b < 0) continue;
        float *d = a->fr.chan + 10 * b; const float *s = a->full.chan + 10 * b;
        if (a->gl_on) memcpy(d + 3, s + 3, 16);
        if (a->sq_on) memcpy(d + 7, s + 7, 12);
    }
    body_pose(a->pk, &a->fr);
}

static void app_skirt(LiveApp *a, double dt) {
    SkirtTouch *show = a->sk_fore ? a->st_fore : a->sk_hand ? a->st_hand : NULL;
    SkirtTouch *both[2] = { a->st_hand, a->st_fore };
    if (dt > 0.0) for (int i = 0; i < 2; i++) {
        if (!both[i] || both[i] == show) continue;
        const uint32_t *pts; const float *disp;
        int n = skirt_touch_points(both[i], &pts, &disp);
        for (int k = 0; k < n; k++) memcpy(a->sk_save + 3*(size_t)k, a->fr.pos + 3*(size_t)pts[k], 12);
        skirt_touch_apply(both[i], a->pk, &a->fr, dt);
        for (int k = 0; k < n; k++) memcpy(a->fr.pos + 3*(size_t)pts[k], a->sk_save + 3*(size_t)k, 12);
    }
    if (show) skirt_touch_apply(show, a->pk, &a->fr, dt);
}

static void cam_put(LiveCam *c, const float x[5]) {
    c->o.yaw = x[0]; c->o.pitch = x[1]; c->o.zoom = r_clampf(x[2], 0.0f, 1.0f);
    c->o.pan[0] = x[3]; c->o.pan[1] = x[4];
}

static void cam_update_waist(LiveCam *c, double th, double aspect) {
    double df = c->o.dist_full, dc = c->o.dist_face, hb = c->top - c->sole;
    double zlo = c->sole + 0.50 * hb, zhi = c->top + 0.05 * hb;
    double asp = aspect > 0.0 ? aspect : 1.0;
    double dw = fmax((zhi - zlo) / (2.0 * th), c->fit_w / (0.9 * th * asp));
    c->zw = (dw > 0.0 && df > dc) ? r_clampf((float)(log(dw / df) / log(dc / df)), 0.0f, 1.0f) : 0.0f;
    double dist = (df > 0.0 && dc > 0.0) ? df * pow(dc / df, c->zw) : df;
    double k = (df > dc) ? (df - dist) / (df - dc) : 0.0;
    c->pw = (float)(0.5 * (zlo + zhi) - (c->o.center[2] + (c->o.face[2] - c->o.center[2]) * k));
}

static void cam_preset(LiveCam *c, double now, int which, double ease) {
    float cur[5] = { c->o.yaw, c->o.pitch, c->o.zoom, c->o.pan[0], c->o.pan[1] };
    float zc = r_clampf(which == ROBIN_CAM_FACE ? 1.0f : which == ROBIN_CAM_WAIST ? c->zw : 0.0f, 0.0f, 1.0f);
    float pan_y = (c->zw > 0.0f && c->zw < 1.0f)
        ? (zc <= c->zw ? c->pw * zc / c->zw : c->pw * (1.0f - zc) / (1.0f - c->zw)) : 0.0f;
    float to[5] = { which == ROBIN_CAM_BEHIND ? (float)M_PI : 0.0f, 0.0f, zc, 0.0f, pan_y };
    to[0] = cur[0] + (float)remainder(to[0] - cur[0], 2.0 * M_PI);
    if (ease <= 0.0) { cam_put(c, to); c->easing = 0; return; }
    memcpy(c->from, cur, sizeof cur); memcpy(c->to, to, sizeof to);
    c->t0 = now; c->dur = ease; c->easing = 1;
}

static void cam_view(LiveCam *c, const BodyPack *pk, const BodyFrame *fr, double aspect, double dt, DrawView *v) {
    DrawOrbit o = c->o;
    float alpha = dt > 0.0 ? (float)(1.0 - exp(-dt / 0.5)) : 0.0f, tgt[3] = {0, 0, 0};
    if (c->follow && c->head >= 0 && fr) {
        float m[16]; body_bone_world(pk, fr, c->head, m);
        for (int k = 0; k < 3; k++) tgt[k] = m[12 + k] - c->head0[k];
    }
    float s = r_clampf(o.zoom, 0.0f, 1.0f);
    for (int k = 0; k < 3; k++) { c->fo[k] += (tgt[k] - c->fo[k]) * alpha; o.center[k] += c->fo[k]*s; o.face[k] += c->fo[k]*s; }
    draw_view_orbit(pk, &o, aspect, v);
    v->floor = 1;
}

/* ------------------------------------------------------------------------------------------ */
/* Public API */

int live_app_init(LiveApp *a, const BodyPack *pk, int in_place, int auto_blinks,
                  double aspect, char *err, size_t errlen) {
    BodyFrame fit = {0};
    memset(a, 0, sizeof *a);
    a->pk = pk; a->in_place = in_place; a->cam.head = -1;
    for (int k = 0; k < 4; k++) a->eye[k] = -1;

    MotionConfig cfg; motion_config_default(&cfg);
    a->baked.clip=-1;
    size_t mode_len=0;
    const char *mode=body_setting(pk,"playback.mode",&mode_len);
    int force_baked=mode && mode_len==7 && !memcmp(mode,"\"baked\"",7);
    int ic = pk->n_clips && !force_baked ? idle_clip(pk) : -1;
    if (ic < 0) {
        set_err(a->static_reason, sizeof a->static_reason, pk->n_clips ? "missing idle clip" : "no clips");
    } else {
        a->m = motion_create(pk, &cfg, a->static_reason, sizeof a->static_reason);
        if (!a->m && strcmp(a->static_reason, "out of memory") == 0) {
            set_err(err, errlen, a->static_reason);
            goto fail;
        }
    }
    if (body_frame_init(&a->fr, pk) != 0 || body_frame_init(&fit, pk) != 0) { set_err(err, errlen, "out of memory"); goto fail; }

    if (a->m) {
        MotionLimits lim; motion_limits(a->m, &lim);
        a->ground = (float)lim.ground_m;
    }

    if (!a->m && baked_init(a,err,errlen)) goto fail;
    if (!a->m) expression_init(a);
    body_pose(pk, &fit); frame_finish(pk, &fit);
    DrawOrbit o = {0};
    if (draw_orbit_fit(pk, &fit, 1.0, &o) != 0) { set_err(err, errlen, "missing library camera or head bone"); goto fail; }
    a->sole = o.sole_z;

    if (a->m) {
        body_sample(pk, ic, 0.0, fit.chan);
        body_pose(pk, &fit); live_place(a, &fit, 0); frame_finish(pk, &fit);
    } else baked_sample(a,&fit,0);

    double asp = aspect > 0.0 ? aspect : 1.0;
    draw_orbit_reset(&a->cam.o); draw_orbit_fit(pk, &fit, asp, &a->cam.o);
    a->cam.sole = a->cam.o.sole_z = a->sole;

    const float *A = fit.arm_world;
    double b[2] = { cos(a->cam.o.base_yaw), sin(a->cam.o.base_yaw) }, r[2] = { -b[1], b[0] }, mx = 0.0, mz = 0.0;
    a->top = -1e9f;
    for (uint32_t p = 0; p < pk->n_points; p++) {
        const float *q = fit.pos + 3 * (size_t)p;
        double wx = (double)A[0]*q[0] + (double)A[4]*q[1] + (double)A[8]*q[2] + A[12];
        double wy = (double)A[1]*q[0] + (double)A[5]*q[1] + (double)A[9]*q[2] + A[13];
        double wz = (double)A[2]*q[0] + (double)A[6]*q[1] + (double)A[10]*q[2] + A[14];
        if ((float)wz > a->top) a->top = (float)wz;
        double ax = fabs((wx - a->cam.o.center[0])*r[0] + (wy - a->cam.o.center[1])*r[1]), az = fabs(wz - a->cam.o.center[2]);
        if (ax > mx) mx = ax; if (az > mz) mz = az;
    }
    a->cam.top = a->top; a->cam.fit_w = (float)mx; a->cam.fit_h = (float)mz;

    DrawView tv; draw_view_orbit(pk, &a->cam.o, asp, &tv);
    double th = tv.tan_half_y > 0.0f ? tv.tan_half_y : 0.2, ky = 1.0 / (0.9 * th), kx = ky / asp;
    double d_rem = (double)a->cam.o.dist_full - fmax(mz * ky, mx * kx);
    a->cam.fit_d = d_rem > 0.0 ? (float)d_rem : 0.0f;
    cam_update_waist(&a->cam, th, asp);

    a->cam.head = body_find_bone(pk, "Bip001 Head");
    if (a->cam.head >= 0) { float m[16]; body_bone_world(pk, &fit, a->cam.head, m); memcpy(a->cam.head0, m + 12, 12); }
    if (!a->m) {
        /* Keep the fitted first frame. Camera easing still uses cam_t. */
        body_frame_free(&a->fr);
        a->fr = fit;
        cam_view(&a->cam, pk, &a->fr, asp, 0.0, &a->view);
        a->th = a->view.tan_half_y;
        a->dirty = a->repose = a->pose_dirty = 1;
        return 0;
    }
    body_frame_free(&fit);

    a->mkey = malloc(sizeof(int) * (pk->n_shapes + 1));
    a->mval = calloc(pk->n_shapes + 1, sizeof(float));
    a->face = malloc(sizeof(int) * (pk->n_clips + 1));
    if (!a->mkey || !a->mval || !a->face) { set_err(err, errlen, "out of memory"); goto fail; }
    for (uint32_t s = 0; s < pk->n_shapes; s++) {
        a->mkey[s] = -1;
        for (int k = 0; k < 5; k++) if (strcmp(body_str(pk, pk->shapes[s].name), MOUTH_KEYS[k]) == 0) a->mkey[s] = k;
    }
    for (uint32_t c = 0; c < pk->n_clips; c++)
        if (strncmp(body_str(pk, pk->clips[c].name), "Robin_Ani_Gal_Facial_", 21) == 0) a->face[a->n_face++] = (int)c;
    a->face_cur = a->n_face;

    a->brng = cfg.seed * 2654435761u + 777u;
    a->next_blink = 1.5 + 2.0 * urand(&a->brng);
    a->blinks = auto_blinks ? 1 : 0; a->look_cam = 1;

    char e[256];
    if ((a->pu = pupil_create(pk, a->m, 1, 1, e, sizeof e)) != NULL) {
        for (int k = 0; k < 4; k++) a->eye[k] = body_find_bone(pk, EYE_BONES[k]);
        a->pu_all = 1;
    }
    if ((a->st_hand = skirt_touch_create(pk, e, sizeof e)) != NULL) {
        a->st_fore = skirt_touch_create(pk, e, sizeof e);
        if (a->st_fore && skirt_touch_forearm(a->st_fore, 1) != 0) { skirt_touch_free(a->st_fore); a->st_fore = NULL; }
    }
    const uint32_t *pts; const float *disp;
    int n_sk = a->st_hand ? skirt_touch_points(a->st_hand, &pts, &disp) : 0;
    if (a->st_fore) { int nf = skirt_touch_points(a->st_fore, &pts, &disp); if (nf > n_sk) n_sk = nf; }
    if (!(a->sk_save = malloc(sizeof(float) * 3 * (size_t)(n_sk + 1)))) { set_err(err, errlen, "out of memory"); goto fail; }

    live_out(a); live_place(a, &a->fr, 1); frame_finish(pk, &a->fr);
    cam_view(&a->cam, pk, &a->fr, asp, 0.0, &a->view);
    a->th = a->view.tan_half_y; a->view.time = (float)a->t;
    a->dirty = a->repose = a->pose_dirty = 1;
    return 0;
fail:
    body_frame_free(&fit); live_app_free(a);
    return -1;
}

void live_app_free(LiveApp *a) {
    if (!a) return;
    skirt_touch_free(a->st_hand); skirt_touch_free(a->st_fore); free(a->sk_save);
    pupil_destroy(a->pu); if (a->m) motion_destroy(a->m);
    body_frame_free(&a->fr); body_frame_free(&a->full);
    free(a->baked.props); free(a->baked.next);
    free(a->mkey); free(a->mval); free(a->face);
    memset(a, 0, sizeof *a);
}

void live_app_resize(LiveApp *a, double aspect) {
    if (!a || !a->pk) return;
    double asp = aspect > 0.0 ? aspect : 1.0;
    DrawOrbit t = a->cam.o; draw_orbit_reset(&t);
    DrawView v; draw_view_orbit(a->pk, &t, asp, &v);
    double th = v.tan_half_y > 0.0f ? v.tan_half_y : 0.2, ky = 1.0 / (0.9 * th), kx = ky / asp;
    a->cam.o.dist_full = (float)(a->cam.fit_d + fmax(a->cam.fit_h * ky, a->cam.fit_w * kx));
    a->cam.o.dist_face = (float)(0.16 / (th * fmin(1.0, asp)));
    cam_update_waist(&a->cam, th, asp);
    a->dirty = 1;
}

int live_app_step(LiveApp *a, double dt, double aspect) {
    if (!a || !a->pk) return 0;
    double clamped = r_clampd(dt, 0.0, 0.25);
    a->cam_t += clamped;
    expression_step(a,clamped);
    int running=!a->paused && (a->m || (a->baked.clip>=0 && baked_last(&a->pk->clips[a->baked.clip])>0));
    if (!running && !a->dirty && !a->cam.easing) return 0;

    double motion_dt = running ? clamped : 0.0, asp = aspect > 0.0 ? aspect : 1.0;
    if (a->cam.easing) {
        double u = (a->cam_t - a->cam.t0) / a->cam.dur;
        if (u >= 1.0) { cam_put(&a->cam, a->cam.to); a->cam.easing = 0; }
        else {
            if (u < 0.0) u = 0.0;
            float s = (float)(u * u * (3.0 - 2.0 * u)), x[5];
            for (int i = 0; i < 5; i++) x[i] = a->cam.from[i] + (a->cam.to[i] - a->cam.from[i]) * s;
            cam_put(&a->cam, x);
        }
    }
    DrawView v; cam_view(&a->cam, a->pk, &a->fr, asp, motion_dt, &v);
    a->th = v.tan_half_y;

    int need_pose = (motion_dt > 0.0) || a->repose;
    if (!a->m) {
        if (need_pose) baked_sample(a,&a->fr,motion_dt);
        if (motion_dt>0) { a->steps++; a->t+=motion_dt; }
    } else if (motion_dt > 0.0) {
        live_pre(a, v.cam + 12);
        if (a->pu_all) { pupil_step(a->pu, a->m, motion_dt, NULL); live_out(a); }
        else pupil_step(a->pu, a->m, motion_dt, &a->fr);
        a->steps++; a->t += motion_dt;
        live_place(a, &a->fr, 1);
    } else if (a->repose && a->steps > 0) {
        live_out(a); live_place(a, &a->fr, 1);
    }
    a->repose = 0;
    if (a->m && need_pose) { frame_finish(a->pk, &a->fr); app_skirt(a, motion_dt); }
    a->pose_dirty = need_pose;
    v.time = (float)a->t; a->view = v; a->dirty = 0;
    return 1;
}

void live_app_orbit_delta(LiveApp *a, float dx_px, float dy_px) {
    if (!a) return;
    a->cam.easing = 0;
    a->cam.o.yaw = fmodf(a->cam.o.yaw - dx_px * ORBIT_RAD_PER_PX, 2.0f * (float)M_PI);
    a->cam.o.pitch = r_clampf(a->cam.o.pitch + dy_px * ORBIT_RAD_PER_PX, -85.0f*(float)M_PI/180.0f, 85.0f*(float)M_PI/180.0f);
    a->dirty = 1;
}

void live_app_pan_delta(LiveApp *a, float dx_px, float dy_px, int viewport_h) {
    if (!a) return;
    DrawOrbit *o = &a->cam.o; a->cam.easing = 0;
    float dist = o->dist_full * powf(o->dist_face / o->dist_full, r_clampf(o->zoom, 0.0f, 1.0f));
    float mpp = 2.0f * dist * (a->th > 0.0f ? a->th : 0.2f) / (float)(viewport_h > 0 ? viewport_h : 1);
    o->pan[0] -= dx_px * mpp; o->pan[1] += dy_px * mpp; a->dirty = 1;
}

void live_app_zoom_delta(LiveApp *a, float notches) {
    if (!a) return;
    a->cam.easing = 0; a->cam.o.zoom = r_clampf(a->cam.o.zoom + notches * ZOOM_PER_NOTCH, 0.0f, 1.0f); a->dirty = 1;
}

void live_app_preset(LiveApp *a, int p) {
    if (!a || p < 0 || p > 3) return;
    cam_preset(&a->cam, a->cam_t, p, CAM_EASE_S); a->dirty = 1;
}

void live_app_mood(LiveApp *a, int m) {
    if (!a || !a->m || m < 0 || m > 6) return;
    motion_request_mood(a->m, MOOD_KEYS[m], 2.0); a->dirty = 1;
}

void live_app_gesture_play(LiveApp *a, int hold) {
    if (a && !a->m) { live_app_play_clip(a,a->sel); return; }
    if (!a || motion_set_count(a->m) <= 0) return;
    motion_request(a->m, motion_set_name(a->m, a->sel), hold ? -1.0 : 2.0); a->dirty = 1;
}

void live_app_key(LiveApp *a, int key, int shift_down) {
    if (!a || !a->pk) return;
    if (!a->m) {
        int n=(int)a->pk->n_clips;
        if (key==ROBIN_KEY_1 || key==ROBIN_KEY_2) {
            int i=key-ROBIN_KEY_1;
            if (i<a->baked.n_props) {
                AccessoryInstance *p=a->baked.props+i;
                live_app_set_accessory(a,i,p->attach,NULL,!p->visible,p->lock_fingers);
            }
            return;
        }
        if (key==ROBIN_KEY_3 && a->baked.n_props) {
            int lock=!a->baked.props[0].lock_fingers;
            for (int i=0;i<a->baked.n_props;i++) a->baked.props[i].lock_fingers=lock;
            a->dirty=a->repose=1;
            return;
        }
        if (n>0) {
            if (key==ROBIN_KEY_LEFT || key==ROBIN_KEY_RIGHT) {
                live_app_play_clip(a,(a->sel+n+(key==ROBIN_KEY_RIGHT?1:-1))%n);
                return;
            }
            if (key==ROBIN_KEY_ENTER || key==ROBIN_KEY_G) { live_app_play_clip(a,a->sel); return; }
            if (key==ROBIN_KEY_SPACE || key==ROBIN_KEY_P) { a->paused=!a->paused; a->dirty=1; return; }
        }
        switch (key) {
        case ROBIN_KEY_ESC: case ROBIN_KEY_T:
        case ROBIN_KEY_F1: case ROBIN_KEY_F2: case ROBIN_KEY_F3: case ROBIN_KEY_F4:
        case ROBIN_KEY_HOME: case ROBIN_KEY_R: case ROBIN_KEY_0: break;
        default: return; /* No motion, pupil or physics controller. */
        }
    }
    int nset = a->m ? motion_set_count(a->m) : 0;
    switch (key) {
    case ROBIN_KEY_ESC: a->closed = 1; return;
    case ROBIN_KEY_LEFT: case ROBIN_KEY_RIGHT:
        if (nset > 0) a->sel = ((a->sel + (key == ROBIN_KEY_RIGHT ? 1 : -1)) % nset + nset) % nset; break;
    case ROBIN_KEY_ENTER: case ROBIN_KEY_G:
        if (nset > 0) motion_request(a->m, motion_set_name(a->m, a->sel), shift_down ? -1.0 : 2.0); break;
    case ROBIN_KEY_U: motion_release(a->m); break;
    case ROBIN_KEY_SPACE: case ROBIN_KEY_P: a->paused = !a->paused; break;
    case ROBIN_KEY_H: case ROBIN_KEY_J:
        if (!(key == ROBIN_KEY_H ? a->st_hand : a->st_fore)) break;
        if (key == ROBIN_KEY_H) { a->sk_hand = !a->sk_hand; a->sk_fore = a->sk_fore && a->sk_hand; }
        else { a->sk_fore = !a->sk_fore; a->sk_hand = a->sk_hand || a->sk_fore; }
        a->repose = 1; break;
    case ROBIN_KEY_K: case ROBIN_KEY_O:
        if (!a->pu_all) break;
        a->sq_on ^= (key == ROBIN_KEY_K); a->gl_on ^= (key == ROBIN_KEY_O); a->repose = 1; break;
    case ROBIN_KEY_1: case ROBIN_KEY_2: case ROBIN_KEY_3: case ROBIN_KEY_4:
    case ROBIN_KEY_5: case ROBIN_KEY_6: case ROBIN_KEY_7:
        motion_request_mood(a->m, MOOD_KEYS[key - ROBIN_KEY_1], 2.0); break;
    case ROBIN_KEY_BACKSPACE: case ROBIN_KEY_X: motion_interrupt(a->m); break;
    case ROBIN_KEY_I: motion_idle(a->m); break;
    case ROBIN_KEY_L: a->look_cam = !a->look_cam; if (!a->look_cam) motion_look_at(a->m, NULL); break;
    case ROBIN_KEY_B: motion_blink(a->m); break;
    case ROBIN_KEY_A: a->blinks = !a->blinks; a->next_blink = a->t + 1.0; break;
    case ROBIN_KEY_F:
        if (a->n_face) {
            a->face_cur = (a->face_cur + 1) % (a->n_face + 1);
            motion_face(a->m, a->face_cur < a->n_face ? body_str(a->pk, a->pk->clips[a->face[a->face_cur]].name) : NULL, -1, -1);
        } break;
    case ROBIN_KEY_M: a->mouth_on = !a->mouth_on; a->mouth_t0 = a->t; if (!a->mouth_on) motion_mouth(a->m, NULL, 0); break;
    case ROBIN_KEY_T: a->cam.follow = !a->cam.follow; break;
    case ROBIN_KEY_F1: case ROBIN_KEY_F2: case ROBIN_KEY_F3: case ROBIN_KEY_F4:
        cam_preset(&a->cam, a->cam_t, key - ROBIN_KEY_F1, CAM_EASE_S); break;
    case ROBIN_KEY_HOME: case ROBIN_KEY_R: case ROBIN_KEY_0: draw_orbit_reset(&a->cam.o); a->cam.easing = 0; break;
    default: return;
    }
    a->dirty = 1;
}

void live_app_status_text(const LiveApp *a, char *buf, size_t cap) {
    static const char *const PH[5] = {"idle", "start", "loop", "end", "once"};
    if (!buf || !cap) return;
    if (!a || !a->pk) { buf[0] = '\0'; return; }
    if (!a->m) {
        const BakedPlayer *b=&a->baked;
        char extra[80]="";
        if (b->n_props>=2) snprintf(extra,sizeof extra," | 1 sword %s | 2 device %s | 3 grip %s",
            b->props[0].visible?"on":"off",b->props[1].visible?"on":"off",b->props[0].lock_fingers?"on":"off");
        if (b->clip>=0) snprintf(buf,cap,"Baked %s%s | frame %.1f | Left/Right clips | Space pause%s",
            body_str(a->pk,a->pk->clips[b->clip].name),a->paused?" [hold]":"",b->frame,extra);
        else snprintf(buf, cap, "Static (%s) | F1-F4 views | Home reset | Esc quit%s", a->static_reason,extra);
        return;
    }
    MotionStatus st; motion_status(a->m, &st);
    const char *fn = a->face_cur < a->n_face ? body_str(a->pk, a->pk->clips[a->face[a->face_cur]].name) + 21 : "off";
    snprintf(buf, cap,
             "Robin live%s | skirt hand %s, forearm %s | eye squash %s, glance %s | %s %s | next: %s | look %s | blinks %s | follow %s | face %s%s",
             a->paused ? " - PAUSED" : "", a->sk_hand ? "on" : "off", a->sk_fore ? "on" : "off",
             a->sq_on ? "on" : "off", a->gl_on ? "on" : "off",
             st.set[0] ? st.set : "idle", (st.phase >= 0 && st.phase < 5) ? PH[st.phase] : "?",
             live_app_selected_gesture(a), a->look_cam ? "on" : "off", a->blinks ? "auto" : "off",
             a->cam.follow ? "on" : "off", fn, a->mouth_on ? " | mouth test" : "");
}

int live_app_gesture_count(const LiveApp *a) { return a && a->pk ? (a->m ? motion_set_count(a->m) : (int)a->pk->n_clips) : 0; }
const char *live_app_gesture_name(const LiveApp *a, int idx) {
    if (!a || !a->pk) return "";
    if (!a->m) return (unsigned)idx<a->pk->n_clips ? body_str(a->pk,a->pk->clips[idx].name) : "";
    int n = motion_set_count(a->m);
    return (idx >= 0 && idx < n) ? motion_set_name(a->m, idx) : "";
}
const char *live_app_selected_gesture(const LiveApp *a) { return live_app_gesture_name(a, a ? a->sel : 0); }
void live_app_select_gesture(LiveApp *a, int idx) {
    if (!a || !a->pk) return;
    int n = live_app_gesture_count(a); if (n <= 0) return;
    a->sel = ((idx % n) + n) % n; a->dirty = 1;
}
