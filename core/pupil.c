/* pupil.c: eye squash-on-blink and idle glance driver. */
#include "pupil.h"
#include "motion_live.h"
#include "rmath.h"

#include <stdio.h>

enum {
    PUPIL_WND = 16, PUPIL_SRC_F0 = 105,
    PUPIL_GL = 8, PUPIL_GL_F0 = 139,
    PUPIL_OUT = 7, PUPIL_HOLD = 21, PUPIL_JEND = 34,
    PUPIL_AHEAD = 4, PUPIL_LOOK = 34,
    PUPIL_KMAX = 16, PUPIL_HIST = 64, PUPIL_RUN = 30,
    PUPIL_FIRST = 140, PUPIL_EVERY = 240,
    PUPIL_TMAX = 6, PUPIL_BIG = 1000000
};

typedef struct { int clip, loop, last, bt, bn; double frame, rate; } PTrack;
typedef struct { int clip, loop, last, k, n_in, n_out, out; double frame, rate, w0; } PFace;
typedef struct {
    int ntr, blink_k, own_top;
    PTrack tr[PUPIL_TMAX];
    PFace face[2];
} PSnap;

struct Pupil {
    const BodyPack *pk;
    int nb, ns, nc, sq, gl, nk, key[PUPIL_KMAX], eye[4], blink_n;
    double kc[2 * PUPIL_KMAX], hist[PUPIL_HIST], P[PUPIL_LOOK];
    float curve[PUPIL_WND * 12], glt[PUPIL_GL * 16], *bk;
    uint8_t *closed;
    int wnd, g, j, it, since, wp, wc, gp, gc, nhist;
};

static void advance_frame(double *frame, double rate, int loop, int last)
{
    *frame += rate;
    if (loop) { if (*frame >= last + 1.0) *frame -= last + 1.0; }
    else if (*frame > last) *frame = last;
}

static double snap_int(double a) { double r = nearbyint(a); return fabs(a - r) < 1e-9 ? r : a; }

static void samp_keys(const Pupil *p, int ci, double frame, int loop, int last, float *v)
{
    const BodyPack *pk = p->pk;
    const BodyClip *cl = &pk->clips[ci];
    uint32_t i0, i1;
    if (loop) {
        double per = (double)last + 1.0;
        if (!(frame >= 0.0)) frame = 0.0;
        if (frame >= per) frame = fmod(frame, per);
        i0 = (uint32_t)frame;
        if (i0 > (uint32_t)last) i0 = (uint32_t)last;
        i1 = i0 >= (uint32_t)last ? 0u : i0 + 1;
    } else {
        if (!(frame > 0.0)) frame = 0.0;
        if (frame > (double)last) frame = (double)last;
        i0 = (uint32_t)frame;
        i1 = i0 + 1 <= (uint32_t)last ? i0 + 1 : i0;
    }
    float t = (float)(frame - (double)i0);
    const float *d0 = pk->clip_dense + cl->dense0 + (uint64_t)i0 * cl->n_dense;
    const float *d1 = pk->clip_dense + cl->dense0 + (uint64_t)i1 * cl->n_dense;
    const int32_t *code = pk->clip_chan + cl->chan0 + 10 * p->nb;
    for (int k = 0; k < p->nk; k++) {
        int s = p->key[k], c = code[s];
        float x = c < 0 ? pk->clip_const[-1 - c] : d0[c] + t * (d1[c] - d0[c]);
        v[k] = r_clampf(x, pk->shapes[s].slider_min, pk->shapes[s].slider_max);
    }
}

static double open_k(const Pupil *p, const double *sv)
{
    double o0 = 1.0, o1 = 1.0;
    for (int k = 0; k < p->nk; k++) {
        int s = p->key[k];
        double v = r_clampd(sv[k], p->pk->shapes[s].slider_min, p->pk->shapes[s].slider_max);
        o0 -= v * p->kc[2 * k]; o1 -= v * p->kc[2 * k + 1];
    }
    return o0 < o1 ? o0 : o1;
}

static float raw_chan(const BodyPack *pk, int ci, int f, int chan)
{
    const BodyClip *cl = &pk->clips[ci];
    int32_t c = pk->clip_chan[cl->chan0 + (uint32_t)chan];
    return c < 0 ? pk->clip_const[-1 - c] : pk->clip_dense[cl->dense0 + (uint64_t)f * cl->n_dense + (uint32_t)c];
}

static void snap(const Motion *m, PSnap *s)
{
    memset(s, 0, sizeof *s);
    s->ntr = m->ntr;
    for (int i = 0; i < m->ntr; i++) {
        const MTrack *t = &m->tr[i];
        s->tr[i] = (PTrack){t->clip, t->loop, t->last, t->bt, t->bn, t->frame, t->rate};
    }
    for (int i = 0; i < 2; i++) {
        const MFace *f = &m->face[i];
        s->face[i] = (PFace){f->clip, f->loop, f->last, f->k, f->n_in, f->n_out, f->out, f->frame, f->rate, f->w0};
    }
    s->blink_k = m->blink_k;
    s->own_top = m->own_blink[m->tr[m->ntr - 1].clip];
}

static void sim_openness(const Pupil *p, PSnap *s, int n, double *P)
{
    const BodyPack *pk = p->pk;
    int nk = p->nk;
    double sv[PUPIL_KMAX];
    float fv[PUPIL_KMAX];
    for (int it = 0; it < n; it++) {
        for (int i = 0; i < s->ntr; i++) {
            PTrack *t = &s->tr[i];
            advance_frame(&t->frame, t->rate, t->loop, t->last);
            if (t->bt < t->bn) t->bt++;
        }
        samp_keys(p, s->tr[0].clip, s->tr[0].frame, s->tr[0].loop, s->tr[0].last, fv);
        for (int k = 0; k < nk; k++) sv[k] = (double)fv[k];
        for (int i = 1; i < s->ntr; i++) {
            const PTrack *t = &s->tr[i];
            double w = t->bt >= t->bn ? 1.0 : ml_smooth((t->bt + 1.0) / (t->bn + 1.0));
            samp_keys(p, t->clip, t->frame, t->loop, t->last, fv);
            if (w >= 1.0) { for (int k = 0; k < nk; k++) sv[k] = (double)fv[k]; }
            else { for (int k = 0; k < nk; k++) sv[k] = sv[k] * (1.0 - w) + (double)fv[k] * w; }
        }
        for (int i = 0; i < 2; i++) {
            PFace *f = &s->face[i];
            if (f->clip < 0) continue;
            double w = !f->out ? ml_smooth(fmin((f->k + 1.0) / f->n_in, 1.0))
                               : f->w0 * fmax(1.0 - (f->k + 1.0) / f->n_out, 0.0);
            samp_keys(p, f->clip, f->frame, f->loop, f->last, fv);
            const uint8_t *km = pk->clip_kmask + pk->clips[f->clip].kmask0 + p->nb;
            for (int k = 0; k < nk; k++)
                if (km[p->key[k]]) sv[k] = sv[k] * (1.0 - w) + (double)fv[k] * w;
            f->k++;
            advance_frame(&f->frame, f->rate, f->loop, f->last);
            if (f->out && f->k >= f->n_out) f->clip = -1;
        }
        if (s->blink_k >= 0) {
            double o = open_k(p, sv);
            double sc = s->own_top ? 0.0 : ml_smooth(r_clampd((o - 0.5) / 0.3, 0.0, 1.0));
            const float *off = p->bk + (size_t)s->blink_k * nk;
            if (sc > 0.0)
                for (int k = 0; k < nk; k++)
                    if (off[k] != 0.0f)
                        sv[k] = r_clampd(sv[k] + (double)off[k] * sc,
                                         pk->shapes[p->key[k]].slider_min, pk->shapes[p->key[k]].slider_max);
            if (++s->blink_k >= p->blink_n) s->blink_k = -1;
        }
        P[it] = open_k(p, sv);
    }
}

static int anchor_back(const double *P, const double *hist, int nhist, int *back)
{
    double lo = P[PUPIL_AHEAD];
    if (!(lo < 0.5)) return 0;
    for (int i = PUPIL_AHEAD - 1, n = 0; i >= -nhist; i--) {
        double v = i >= 0 ? P[i] : hist[-1 - i];
        if (v >= 0.5) { *back = n; return n + 1 < PUPIL_RUN; }
        if (!(v > lo) || ++n + 1 >= PUPIL_RUN) return 0;
    }
    return 0;
}

static int anchor_fwd(const double *P, int back)
{
    double lo = P[PUPIL_AHEAD];
    for (int i = PUPIL_AHEAD + 1, n = 0; i < PUPIL_LOOK; i++, n++) {
        if (P[i] >= 0.5) return back + 1 + n < PUPIL_RUN;
        if (!(P[i] >= lo)) return 0;
    }
    return 0;
}

static void nlerp_q(const float qa[4], const float qb[4], float w, float out[4])
{
    float sg = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3] < 0.0f ? -1.0f : 1.0f, q[4], n = 0.0f;
    for (int i = 0; i < 4; i++) { q[i] = qa[i] + w * (sg * qb[i] - qa[i]); n += q[i] * q[i]; }
    n = sqrtf(n);
    for (int i = 0; i < 4; i++) out[i] = n > 0.0f ? q[i] / n : qa[i];
}

static void apply_eye(const Pupil *p, double alpha, float *chan)
{
    float w = (float)alpha;
    if (p->wp >= 0 || p->wc >= 0) {
        for (int b = 0; b < 4; b++)
            for (int k = 0; k < 3; k++) {
                int i = 3 * b + k;
                float rc = p->wc < 0 ? 1.0f : p->curve[p->wc * 12 + i];
                float rp = p->wp < 0 ? 1.0f : p->curve[p->wp * 12 + i];
                chan[10 * p->eye[b] + 7 + k] *= alpha >= 1.0 ? rc : rp + w * (rc - rp);
            }
    }
    if (p->gp > 0 || p->gc > 0) {
        for (int b = 0; b < 4; b++) {
            const float *qa = p->glt + 16 * p->gp + 4 * b, *qb = p->glt + 16 * p->gc + 4 * b;
            float G[4];
            if (alpha >= 1.0 || p->gp == p->gc) memcpy(G, qb, sizeof G);
            else nlerp_q(qa, qb, w, G);
            if (G[0] == 1.0f && G[1] == 0.0f && G[2] == 0.0f && G[3] == 0.0f) continue;
            float *c = chan + 10 * p->eye[b] + 3;
            double gd[4] = {G[0], G[1], G[2], G[3]}, qd[4] = {c[0], c[1], c[2], c[3]}, r[4];
            mq_mul(r, gd, qd);
            for (int i = 0; i < 4; i++) c[i] = (float)r[i];
        }
    }
}

static void out_frame(const Motion *m, float *o)
{
    if (m->alpha >= 1.0) { memcpy(o, m->out_cur, sizeof(float) * m->nc); return; }
    const float *a = m->out_prev, *b = m->out_cur;
    float w = (float)m->alpha;
    for (int i = 0; i < m->nc; i++) o[i] = a[i] + w * (b[i] - a[i]);
    for (int bone = 0; bone < m->nb; bone++) nlerp_q(a + 10 * bone + 3, b + 10 * bone + 3, w, o + 10 * bone + 3);
}

static int clip_closed(const Pupil *p, const Motion *m)
{
    for (int i = 0; i < m->ntr; i++) if (p->closed[m->tr[i].clip]) return 1;
    for (int i = 0; i < 2; i++) if (m->face[i].clip >= 0 && p->closed[m->face[i].clip]) return 1;
    return 0;
}

static void pupil_tick(Pupil *p, Motion *m)
{
    int cut = !m->started, anchor = 0;
    if (p->sq && m->started) {
        PSnap s;
        snap(m, &s);
        sim_openness(p, &s, PUPIL_AHEAD + 1, p->P);
        int back = 0;
        if (anchor_back(p->P, p->hist, p->nhist, &back)) {
            sim_openness(p, &s, PUPIL_LOOK - PUPIL_AHEAD - 1, p->P + PUPIL_AHEAD + 1);
            anchor = anchor_fwd(p->P, back);
        }
    }
    m->alpha = 1.0;
    motion_step(m, 1.0 / TICK_HZ, NULL);
    int closed = clip_closed(p, m), top_idle = m->tr[m->ntr - 1].clip == m->idle;

    if (!p->sq || closed) p->wnd = -1;
    else if (anchor) p->wnd = 0;
    else if (p->wnd >= 0 && ++p->wnd >= PUPIL_WND) p->wnd = -1;

    if (!(p->gl && top_idle && !closed)) {
        p->it = 0; p->j = -1;
    } else {
        if (p->j < 0 && p->it >= PUPIL_FIRST && p->since >= PUPIL_EVERY) { p->j = 0; p->since = 0; }
        if (p->it < PUPIL_BIG) p->it++;
    }
    if (p->j >= 0) {
        p->g = p->j < PUPIL_OUT ? p->j + 1 : p->j < PUPIL_OUT + PUPIL_HOLD ? PUPIL_OUT : PUPIL_JEND - p->j;
        if (++p->j > PUPIL_JEND) p->j = -1;
    } else if (p->g > 0) {
        p->g--;
    }
    if (p->since < PUPIL_BIG) p->since++;

    p->wp = cut ? p->wnd : p->wc; p->gp = cut ? p->g : p->gc;
    p->wc = p->wnd; p->gc = p->g;

    memmove(p->hist + 1, p->hist, sizeof(double) * (PUPIL_HIST - 1));
    p->hist[0] = m->eye_open_out;
    if (p->nhist < PUPIL_HIST) p->nhist++;
}

void pupil_step(Pupil *p, Motion *m, double dt, BodyFrame *out)
{
    if (!p || (!p->sq && !p->gl)) { motion_step(m, dt, out); return; }
    if (dt > 0.0 && isfinite(dt)) {
        double a = snap_int(m->alpha + dt * TICK_HZ);
        int run = 0;
        while (a > 1.0) {
            if (run == m->cfg.max_catchup) { m->dropped += (long long)ceil(a - 1.0 - 1e-9); a = 1.0; break; }
            pupil_tick(p, m); run++;
            a = snap_int(a - 1.0);
        }
        m->alpha = a;
    }
    if (out) { out_frame(m, out->chan); apply_eye(p, m->alpha, out->chan); body_pose(m->pk, out); }
}

Pupil *pupil_create(const BodyPack *pk, const Motion *m, int squash, int glance, char *err, size_t errlen)
{
    Pupil *p = calloc(1, sizeof *p);
    if (!p) { snprintf(err, errlen, "out of memory"); return NULL; }
    p->pk = pk; p->nb = m->nb; p->ns = m->ns; p->nc = m->nc;
    p->sq = squash != 0; p->gl = glance != 0;
    p->wnd = p->j = p->wp = p->wc = -1; p->since = PUPIL_BIG;

    for (int k = 0; k < 4; k++) {
        p->eye[k] = m->eye[k];
        if (p->eye[k] < 0) { snprintf(err, errlen, "pupil: missing eye bone"); goto fail; }
    }
    for (int s = 0; s < m->ns; s++) {
        if (m->eyeC[2 * s] == 0.0 && m->eyeC[2 * s + 1] == 0.0) continue;
        if (p->nk == PUPIL_KMAX || m->is_mouth[s]) { snprintf(err, errlen, "pupil: invalid eye keys"); goto fail; }
        p->key[p->nk] = s; p->kc[2 * p->nk] = m->eyeC[2 * s]; p->kc[2 * p->nk + 1] = m->eyeC[2 * s + 1]; p->nk++;
    }
    int ui = body_find_clip(pk, "Robin_Ani_UI_Detail"), il = body_find_clip(pk, "Robin_Ani_Idle_Loop");
    if (ui < 0 || il < 0 || pk->clips[ui].n_frames < PUPIL_SRC_F0 + PUPIL_WND ||
        pk->clips[il].n_frames < PUPIL_GL_F0 + PUPIL_GL) {
        snprintf(err, errlen, "pupil: missing UI_Detail or Idle_Loop frames"); goto fail;
    }
    for (int i = 0; i < PUPIL_WND; i++)
        for (int b = 0; b < 4; b++)
            for (int k = 0; k < 3; k++)
                p->curve[i * 12 + 3 * b + k] = raw_chan(pk, ui, PUPIL_SRC_F0 + i, 10 * p->eye[b] + 7 + k);
    for (int b = 0; b < 4; b++) {
        float q0[4];
        for (int c = 0; c < 4; c++) q0[c] = raw_chan(pk, il, PUPIL_GL_F0, 10 * p->eye[b] + 3 + c);
        for (int g = 0; g < PUPIL_GL; g++) {
            float *o = p->glt + 16 * g + 4 * b, q[4];
            for (int c = 0; c < 4; c++) q[c] = raw_chan(pk, il, PUPIL_GL_F0 + g, 10 * p->eye[b] + 3 + c);
            if (g == 0 || (q[0] == q0[0] && q[1] == q0[1] && q[2] == q0[2] && q[3] == q0[3])) {
                o[0] = 1.0f; o[1] = o[2] = o[3] = 0.0f; continue;
            }
            double a[4] = {q[0], q[1], q[2], q[3]}, c0[4] = {q0[0], -(double)q0[1], -(double)q0[2], -(double)q0[3]}, r[4];
            mq_mul(r, a, c0); mq_normalize(r);
            if (r[0] < 0.0) for (int c = 0; c < 4; c++) r[c] = -r[c];
            for (int c = 0; c < 4; c++) o[c] = (float)r[c];
        }
    }
    p->closed = calloc(pk->n_clips > 0 ? pk->n_clips : 1, 1);
    if (!p->closed) { snprintf(err, errlen, "out of memory"); goto fail; }
    for (int c = 0; c < (int)pk->n_clips; c++) {
        int last = ml_clip_last(pk, c), run = 0, best = 0, all = 1;
        float fv[PUPIL_KMAX]; double sv[PUPIL_KMAX];
        for (int f = 0; f <= last; f++) {
            samp_keys(p, c, (double)f, 0, last, fv);
            for (int k = 0; k < p->nk; k++) sv[k] = (double)fv[k];
            if (open_k(p, sv) < 0.5) { if (++run > best) best = run; } else { run = 0; all = 0; }
        }
        p->closed[c] = (uint8_t)(best >= PUPIL_RUN || all);
    }
    p->blink_n = m->blink_clip >= 0 ? m->blink_n : 0;
    p->bk = calloc((size_t)(p->blink_n > 0 ? p->blink_n : 1) * (size_t)(p->nk > 0 ? p->nk : 1), sizeof(float));
    if (!p->bk) { snprintf(err, errlen, "out of memory"); goto fail; }
    for (int f = 0; f < p->blink_n; f++)
        for (int k = 0; k < p->nk; k++) p->bk[f * p->nk + k] = m->boff[f * m->ns + p->key[k]];
    if (m->tick > 0) { p->hist[0] = m->eye_open_out; p->nhist = 1; }
    return p;
fail:
    pupil_destroy(p);
    return NULL;
}

void pupil_destroy(Pupil *p) { if (!p) return; free(p->closed); free(p->bk); free(p); }
