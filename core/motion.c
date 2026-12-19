/* motion.c: fixed-60Hz clip player, state machine, adaptive crossfade, and requests. */
#include "motion_live.h"

#include <stdio.h>

#define ALLOC(p, n) do { (p) = calloc((size_t)(n) > 0 ? (size_t)(n) : 1, sizeof *(p)); if (!(p)) goto fail; } while (0)
enum { XSTEP = 2, XCAP = 600, PATH_N = 4 };
#define PATH_DEEP_M 0.02

double ml_smooth(double x) { return x * x * (3.0 - 2.0 * x); }

void mq_mul(double *o, const double *a, const double *b)
{
    double w = ((a[0] * b[0] - a[1] * b[1]) - a[2] * b[2]) - a[3] * b[3];
    double x = ((a[0] * b[1] + a[1] * b[0]) + a[2] * b[3]) - a[3] * b[2];
    double y = ((a[0] * b[2] - a[1] * b[3]) + a[2] * b[0]) + a[3] * b[1];
    double z = ((a[0] * b[3] + a[1] * b[2]) - a[2] * b[1]) + a[3] * b[0];
    o[0] = w; o[1] = x; o[2] = y; o[3] = z;
}

void mq_normalize(double *q)
{
    double n = fmax(sqrt(q4_dot(q, q)), 1e-12);
    for (int i = 0; i < 4; i++) q[i] /= n;
}

static double mq_angle_deg(const double *a, const double *b)
{
    double s = q4_dot(a, b) < 0.0 ? -1.0 : 1.0, e = 0.0;
    double na = sqrt(q4_dot(a, a)), nb = sqrt(q4_dot(b, b));
    if (na < 1e-12 || nb < 1e-12) return 0.0;
    for (int i = 0; i < 4; i++) { double t = a[i] / na - s * b[i] / nb; e += t * t; }
    double h = sqrt(e) * 0.5;
    return 4.0 * asin(h < 1.0 ? h : 1.0) * MDEG;
}

static void qslerp_py(double *o, const double *a, const double *b0, double t)
{
    double b[4], ac[4] = {a[0], -a[1], -a[2], -a[3]}, d[4], p[4];
    double dot = q4_dot(a, b0);
    for (int i = 0; i < 4; i++) b[i] = dot < 0.0 ? -b0[i] : b0[i];
    mq_mul(d, ac, b);
    if (d[0] < 0.0) for (int i = 0; i < 4; i++) d[i] = -d[i];
    double s = v3d_len(d + 1), h = atan2(s, d[0]) * t, sh = sin(h);
    p[0] = cos(h);
    for (int i = 1; i < 4; i++) p[i] = (s > 1e-9 ? d[i] / fmax(s, 1e-12) : 0.0) * sh;
    mq_mul(o, a, p);
}

int ml_clip_last(const BodyPack *pk, int ci)
{
    const BodyClip *cl = &pk->clips[ci];
    int last = (int)cl->n_frames - 1;
    if (cl->end > 0 && (int)cl->end < last) last = (int)cl->end;
    return last < 0 ? 0 : last;
}

void ml_sample_f(const Motion *m, int ci, double frame, int loop, int last, float *chan)
{
    const BodyPack *pk = m->pk;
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
    const int32_t *code = pk->clip_chan + cl->chan0;
    for (uint32_t c = 0; c < pk->n_chan; c++) {
        int32_t k = code[c];
        chan[c] = k < 0 ? pk->clip_const[-1 - k] : d0[k] + t * (d1[k] - d0[k]);
    }
    float *sv = chan + pk->n_bones * 10;
    for (uint32_t s = 0; s < pk->n_shapes; s++)
        sv[s] = r_clampf(sv[s], pk->shapes[s].slider_min, pk->shapes[s].slider_max);
}

static void idle_springs(const Motion *m, double u, double *out)
{
    int P = m->period, N = m->sp.N;
    double fl = floor(u), t = u - fl;
    long long i0 = (long long)fl;
    int m0 = (int)(((i0 % P) + P) % P), m1 = (int)((((i0 + 1) % P) + P) % P);
    for (int r = 0; r < N; r++) {
        double q[4];
        qslerp_py(q, m->idle_q + 4 * (m0 * N + r), m->idle_q + 4 * (m1 * N + r), t);
        mq_normalize(q);
        double *c = out + 10 * m->sp.sbone[r];
        const double *la = m->idle_l + 3 * (m0 * N + r), *lb = m->idle_l + 3 * (m1 * N + r);
        for (int i = 0; i < 4; i++) c[3 + i] = q[i];
        for (int i = 0; i < 3; i++) c[i] = la[i] * (1.0 - t) + lb[i] * t;
    }
}

static void mt_sample(Motion *m, const MTrack *t, double *out)
{
    ml_sample_f(m, t->clip, t->frame, t->loop, t->last, m->fs);
    for (int i = 0; i < m->nc; i++) out[i] = (double)m->fs[i];
    if (t->dyn && m->cfg.springs) idle_springs(m, t->frame * t->uscale + t->uoff, out);
}

static void blend_into(const Motion *m, double *out, const double *b, double w)
{
    int nb = m->nb;
    for (int i = 0; i < m->nc; i++) {
        int bone = i / 10, k = i % 10;
        if (bone < nb && k >= 3 && k < 7) continue;
        out[i] = out[i] * (1.0 - w) + b[i] * w;
    }
    for (int bone = 0; bone < nb; bone++) {
        double *qa = out + 10 * bone + 3, q[4];
        const double *qb = b + 10 * bone + 3;
        double sg = q4_dot(qa, qb) < 0.0 ? -1.0 : 1.0;
        for (int i = 0; i < 4; i++) q[i] = qa[i] * (1.0 - w) + sg * qb[i] * w;
        double n = sqrt(q4_dot(q, q));
        for (int i = 0; i < 4; i++) qa[i] = q[i] / n;
    }
}

double mt_weight(const MTrack *t) { return t->bt >= t->bn ? 1.0 : ml_smooth((t->bt + 1.0) / (t->bn + 1.0)); }

static void track_ahead(MTrack *t, int n)
{
    t->frame += t->rate * n;
    if (t->loop) t->frame = fmod(t->frame, t->last + 1.0);
    else if (t->frame > t->last) t->frame = t->last;
}

static void eval_ahead(Motion *m, int n, double *out, double *scratch)
{
    for (int i = 0; i < m->ntr; i++) {
        MTrack t = m->tr[i];
        if (n) { track_ahead(&t, n); t.bt += n; }
        if (i == 0) { mt_sample(m, &t, out); continue; }
        double w = mt_weight(&t);
        mt_sample(m, &t, w >= 1.0 ? out : scratch);
        if (w < 1.0) blend_into(m, out, scratch, w);
    }
}

static void eval_tracks(Motion *m, double *out) { eval_ahead(m, 0, out, m->tmp); }

static double ml_gap_deg(const Motion *m, const double *a, const double *b)
{
    double mx = 0.0;
    for (int bone = 0; bone < m->nb; bone++)
        if (!m->is_spring[bone]) mx = fmax(mx, mq_angle_deg(a + 10 * bone + 3, b + 10 * bone + 3));
    return mx;
}

static int clip_role(const Motion *m, int ci)
{
    for (int s = 0; s < m->nset; s++) {
        const MSet *st = &m->sets[s];
        if (st->start == ci) return MOTION_START;
        if (st->loop == ci) return MOTION_LOOP;
        if (st->end == ci) return MOTION_END;
        if (st->once == ci) return MOTION_ONCE;
    }
    return MOTION_IDLE;
}

static double ml_own_window(const Motion *m, const MTrack *t, int n)
{
    if (m->tab_off[t->clip] < 0) return 0.0;
    const float *own = m->own + m->tab_off[t->clip];
    double mx = 0.0, f = t->frame;
    for (int j = 0; j <= n; j++, f += t->rate) {
        int i = ml_wrap_frame((int)floor(f), t->loop, t->last);
        if (own[i] > mx) mx = own[i];
    }
    return mx;
}

int ml_plant_at(const Motion *m, int clip, double frame, int loop, int last, int foot)
{
    if (clip < 0 || m->tab_off[clip] < 0) return 0;
    int i = ml_wrap_frame((int)floor(frame + 0.5), loop, last);
    return m->plant[2 * (m->tab_off[clip] + i) + foot];
}

static void toe_fk(const Motion *m, const double *chan, double *basis, double *pose, double *toe)
{
    for (int k = 0; k < m->n_toechain; k++) {
        int b = m->toechain[k];
        mrig_basis_one(&m->rig, b, chan, basis);
        mrig_fk_one(&m->rig, b, basis, pose);
    }
    for (int j = 0; j < 2; j++) m4_pos(toe + 3 * j, pose + 16 * m->ik.toe[j]);
}

static void hand_depth(Motion *m, const double *chan, double *basis, double *pose, double d[2])
{
    ik_pose(&m->ik, chan, basis, pose);
    ik_surface(&m->ik, pose);
    for (int s = 0; s < 2; s++) {
        double g = m->ik.keep_margin - ik_hand_distance(&m->ik, pose, s, NULL, NULL);
        d[s] = g > 0.0 ? g : 0.0;
    }
}

static int build_tables(Motion *m)
{
    const BodyPack *pk = m->pk;
    int nclip = (int)pk->n_clips, total = 0, maxF = 1;
    for (int c = 0; c < nclip; c++) {
        m->tab_off[c] = -1;
        if (m->in_scope[c]) {
            int F = ml_clip_last(pk, c) + 1;
            m->tab_off[c] = total; total += F;
            if (F > maxF) maxF = F;
        }
    }
    m->ntab = total;
    m->own = calloc((size_t)total + 1, sizeof(float));
    m->toe = calloc((size_t)total * 6 + 1, sizeof(double));
    m->plant = calloc((size_t)total * 2 + 1, 1);
    m->kdep = calloc((size_t)total * 2 + 1, sizeof(float));
    double *q0 = calloc((size_t)m->nb * 4, sizeof(double)), *q1 = calloc((size_t)m->nb * 4, sizeof(double));
    double *qf = calloc((size_t)m->nb * 4, sizeof(double)), *ft = calloc((size_t)maxF * 3, sizeof(double));
    uint8_t *fl = calloc((size_t)maxF, 1);
    if (!m->own || !m->toe || !m->plant || !m->kdep || !q0 || !q1 || !qf || !ft || !fl) {
        free(q0); free(q1); free(qf); free(ft); free(fl); return -1;
    }
    for (int c = 0; c < nclip; c++) {
        if (!m->in_scope[c]) continue;
        int last = ml_clip_last(pk, c), F = last + 1, off = m->tab_off[c];
        int loop = clip_role(m, c) == MOTION_LOOP || c == m->idle;
        double lo[2] = {1e300, 1e300};
        for (int f = 0; f < F; f++) {
            ml_sample_f(m, c, (double)f, 0, last, m->fs);
            for (int i = 0; i < m->nc; i++) m->chan[i] = (double)m->fs[i];
            for (int b = 0; b < m->nb; b++) memcpy(q1 + 4 * b, m->chan + 10 * b + 3, sizeof(double) * 4);
            if (f == 0) memcpy(qf, q1, sizeof(double) * 4 * m->nb);
            if (f > 0) {
                double mx = 0.0;
                for (int b = 0; b < m->nb; b++) if (!m->is_spring[b]) mx = fmax(mx, mq_angle_deg(q0 + 4 * b, q1 + 4 * b));
                m->own[off + f - 1] = (float)mx;
            }
            memcpy(q0, q1, sizeof(double) * 4 * m->nb);
            toe_fk(m, m->chan, m->basis, m->pose, m->toe + 6 * (off + f));
            for (int j = 0; j < 2; j++) lo[j] = fmin(lo[j], m->toe[6 * (off + f) + 3 * j + 1]);
            if (m->cfg.keep_out) {
                double d[2];
                hand_depth(m, m->chan, m->basis, m->pose, d);
                for (int s = 0; s < 2; s++) m->kdep[2 * (off + f) + s] = (float)d[s];
            }
        }
        if (loop) {
            double mx = 0.0;
            for (int b = 0; b < m->nb; b++) if (!m->is_spring[b]) mx = fmax(mx, mq_angle_deg(q0 + 4 * b, qf + 4 * b));
            m->own[off + last] = (float)mx;
        }
        for (int j = 0; j < 2; j++) {
            for (int f = 0; f < F; f++) memcpy(ft + 3 * f, m->toe + 6 * (off + f) + 3 * j, sizeof(double) * 3);
            ik_planted(&m->ik, ft, F, NULL, fl);
            for (int f = 0; f < F; f++) m->plant[2 * (off + f) + j] = fl[f];
            m->low[2 * c + j] = lo[j];
        }
    }
    free(q0); free(q1); free(qf); free(ft); free(fl);
    return 0;
}

static void track_init(Motion *m, MTrack *t, int clip, int kind, int set, double frame)
{
    const BodyPack *pk = m->pk;
    memset(t, 0, sizeof *t);
    t->clip = clip; t->kind = kind; t->set = set; t->last = ml_clip_last(pk, clip);
    t->rate = (pk->clips[clip].fps > 0 ? pk->clips[clip].fps : 60.0) / TICK_HZ;
    t->loop = kind == MOTION_LOOP || kind == MOTION_IDLE;
    if (t->loop && frame >= t->last + 1.0) frame = fmod(frame, t->last + 1.0);
    t->frame = frame; t->dyn = m->dyn[clip]; t->uscale = 1.0;
    int nf = (int)pk->clips[clip].n_frames;
    if (kind == MOTION_START) t->uoff = -(double)nf;
    else if (kind == MOTION_LOOP) {
        int k = (int)lround((double)nf / m->period);
        t->uscale = (double)(k < 1 ? 1 : k) * m->period / nf;
    }
}

static void track_advance(MTrack *t)
{
    t->frame += t->rate;
    if (t->loop) { if (t->frame >= t->last + 1.0) t->frame -= t->last + 1.0; }
    else if (t->frame > t->last) t->frame = t->last;
    if (t->bt < t->bn) t->bt++;
}

static MTrack *top(Motion *m) { return &m->tr[m->ntr - 1]; }
int ml_blending(const Motion *m) { return m->tr[m->ntr - 1].bt < m->tr[m->ntr - 1].bn; }
static int ticks_of(double s) { return (int)lround(s * TICK_HZ); }

static int adapt_step(double D, double own, int lo, int hi)
{
    int need = own > 1e-9 ? (int)ceil(3.0 * D / own) - 1 : hi;
    return need > lo ? (need < hi ? need : hi) : lo;
}

static int adapt_cap(Motion *m, int game, const double *from, const MTrack *nt, int cap)
{
    if (!m->cfg.adapt) return game;
    if (cap < game) cap = game;
    mt_sample(m, nt, m->tmp3);
    double D0 = ml_gap_deg(m, from, m->tmp3);
    int bn = game;
    for (int it = 0; it < 4; it++) {
        double own = ml_own_window(m, nt, bn);
        for (int i = 0; i < m->ntr; i++) own = fmax(own, ml_own_window(m, &m->tr[i], bn));
        MTrack a = *top(m), b = *nt;
        track_ahead(&a, bn); track_ahead(&b, bn);
        mt_sample(m, &a, m->tmp3); mt_sample(m, &b, m->tmp4);
        int nb = adapt_step(fmax(D0, ml_gap_deg(m, m->tmp3, m->tmp4)), own, game, cap);
        if (nb == bn) break;
        bn = nb;
    }
    return bn;
}

static void push_track(Motion *m, int clip, int kind, int set, double frame, int game, int fixed)
{
    MTrack nt;
    track_init(m, &nt, clip, kind, set, frame);
    eval_tracks(m, m->tmp2);
    nt.bt = 0;
    nt.bn = fixed >= 0 ? fixed : adapt_cap(m, game, m->tmp2, &nt, ticks_of(m->cfg.adapt_max_s));
    m->xf_new = 1; m->xf_out = *top(m);
    if (m->ntr == MT_MAX) { memmove(&m->tr[0], &m->tr[1], sizeof(MTrack) * (MT_MAX - 1)); m->ntr--; }
    m->tr[m->ntr++] = nt;
}

static double resume_phase(const Motion *m, int c, double f, int last)
{
    double p = fmod((double)m->resume[c] - (last - f), (double)m->period);
    return p < 0.0 ? p + m->period : p;
}

static void start_set(Motion *m, int s, double hold_s, int game)
{
    const MSet *st = &m->sets[s];
    m->cur_set = s; m->release = 0; m->loop_ticks = 0;
    m->hold_ticks = hold_s < 0.0 ? -1 : ticks_of(hold_s);
    int once = st->once >= 0;
    push_track(m, once ? st->once : st->start, once ? MOTION_ONCE : MOTION_START, s, 0.0, game, -1);
    m->phase = once ? MOTION_ONCE : MOTION_START;
}

static void pop_start(Motion *m, int game)
{
    MReq r = m->q[0];
    memmove(&m->q[0], &m->q[1], sizeof(MReq) * (MQ_MAX - 1));
    m->qn--;
    start_set(m, r.set, r.hold_s, game);
}

static void go_idle(Motion *m, double phase, int game, int fixed)
{
    push_track(m, m->idle, MOTION_IDLE, -1, phase, game, fixed);
    m->phase = MOTION_IDLE; m->cur_set = -1; m->release = 0;
}

static void sm_tick(Motion *m)
{
    MTrack *t = top(m);
    int whole = t->bt >= t->bn;
    if (m->cooldown > 0.0) m->cooldown -= 1.0 / TICK_HZ;
    if (m->int_plan) {
        int plan = m->int_plan; m->int_plan = 0;
        if (plan == 1) {
            push_track(m, m->sets[m->cur_set].end, MOTION_END, m->cur_set, (double)m->int_g, m->t_l2e, m->int_bn);
            m->phase = MOTION_END;
        } else if (plan == 2) {
            go_idle(m, m->int_phase, m->t_into, m->int_bn);
        }
        return;
    }
    switch (m->phase) {
    case MOTION_IDLE:
        if (whole && m->qn > 0) pop_start(m, m->t_into);
        break;
    case MOTION_START:
        if (t->kind == MOTION_START && t->frame >= m->exit_time * t->last) {
            push_track(m, m->sets[m->cur_set].loop, MOTION_LOOP, m->cur_set, 0.0, m->t_s2l, -1);
            m->phase = MOTION_LOOP; m->loop_ticks = 0;
        }
        break;
    case MOTION_LOOP:
        if (m->hold_ticks >= 0 && m->loop_ticks >= m->hold_ticks) m->release = 1;
        m->loop_ticks++;
        if (m->release && whole) {
            push_track(m, m->sets[m->cur_set].end, MOTION_END, m->cur_set, 0.0, m->t_l2e, -1);
            m->phase = MOTION_END;
        }
        break;
    case MOTION_END:
    case MOTION_ONCE: {
        if (t->kind != MOTION_END && t->kind != MOTION_ONCE) break;
        int c = t->clip;
        if (m->int_exit >= 0) {
            if (whole && t->frame >= m->int_exit - 1e-9) {
                double ph = fmod(m->int_exit_ph + (t->frame - m->int_exit), (double)m->period);
                m->int_exit = -1; go_idle(m, ph, m->t_e2i, m->int_exit_bn);
            }
        } else if (m->qn > 0) {
            if (t->frame >= t->last - m->t_into + 1) pop_start(m, m->t_into);
        } else {
            int bn = m->e2i_bn[c] > 0 ? m->e2i_bn[c] : m->t_e2i;
            if (t->frame >= t->last - bn + 1) go_idle(m, resume_phase(m, c, t->frame, t->last), m->t_e2i, bn);
        }
        break;
    }
    default: break;
    }
}

static void tick(Motion *m)
{
    int first = !m->started;
    m->xf_new = m->seam = 0;
    if (first) {
        track_init(m, &m->tr[0], m->idle, MOTION_IDLE, -1, 0.0);
        m->ntr = 1; m->started = 1;
    } else {
        double f0 = top(m)->frame;
        for (int i = 0; i < m->ntr; i++) track_advance(&m->tr[i]);
        if (top(m)->loop && top(m)->frame < f0) m->seam = 1;
        for (int i = m->ntr - 1; i > 0; i--)
            if (m->tr[i].bt >= m->tr[i].bn) {
                memmove(&m->tr[0], &m->tr[i], sizeof(MTrack) * (size_t)(m->ntr - i));
                m->ntr -= i; break;
            }
        sm_tick(m);
    }
    eval_tracks(m, m->chan);
    ml_layers(m, m->chan, first);
    float *o = m->out_prev; m->out_prev = m->out_cur; m->out_cur = o;
    for (int i = 0; i < m->nc; i++) o[i] = (float)m->chan[i];
    if (first) memcpy(m->out_prev, m->out_cur, sizeof(float) * m->nc);
    m->tick++;
}

static int build_exits(Motion *m)
{
    const BodyPack *pk = m->pk;
    int nclip = (int)pk->n_clips, nc = m->nc, pst = 4, np = (m->period + pst - 1) / pst;
    m->xbn = malloc(sizeof(int16_t) * ((size_t)m->ntab + 1));
    m->xph = malloc(sizeof(int16_t) * ((size_t)m->ntab + 1));
    double *is = malloc(sizeof(double) * (size_t)np * nc);
    if (!m->xbn || !m->xph || !is) { free(is); return -1; }
    for (int i = 0; i < m->ntab; i++) m->xbn[i] = m->xph[i] = -1;
    MTrack a, b, a2, b2;
    for (int k = 0; k < np; k++) {
        track_init(m, &b, m->idle, MOTION_IDLE, -1, (double)(k * pst));
        mt_sample(m, &b, is + (size_t)k * nc);
    }
    for (int c = 0; c < nclip; c++) {
        int role = m->tab_off[c] >= 0 ? clip_role(m, c) : MOTION_IDLE;
        if (role != MOTION_END && role != MOTION_ONCE) continue;
        int last = ml_clip_last(pk, c), off = m->tab_off[c];
        for (int f = 0; f <= last; f++) {
            if (f % XSTEP && f != last) continue;
            track_init(m, &a, c, role, -1, (double)f);
            mt_sample(m, &a, m->tmp);
            double best = 1e300; int bp = 0;
            for (int k = 0; k < np; k++) {
                double g = ml_gap_deg(m, m->tmp, is + (size_t)k * nc);
                if (g < best) { best = g; bp = k * pst; }
            }
            for (int d = -pst + 1; d < pst; d++) {
                if (d == 0) continue;
                int p = ((bp + d) % m->period + m->period) % m->period;
                track_init(m, &b, m->idle, MOTION_IDLE, -1, (double)p);
                mt_sample(m, &b, m->tmp2);
                double g = ml_gap_deg(m, m->tmp, m->tmp2);
                if (g < best) { best = g; bp = p; }
            }
            track_init(m, &b, m->idle, MOTION_IDLE, -1, (double)bp);
            int bn = m->t_e2i;
            for (int it = 0; it < 6 && m->cfg.adapt; it++) {
                double own = fmax(ml_own_window(m, &a, bn), ml_own_window(m, &b, bn));
                a2 = a; b2 = b; track_ahead(&a2, bn); track_ahead(&b2, bn);
                mt_sample(m, &a2, m->tmp2); mt_sample(m, &b2, m->tmp3);
                double D = fmax(best, ml_gap_deg(m, m->tmp2, m->tmp3));
                int nb2 = adapt_step(D, own, m->t_e2i, XCAP);
                if (nb2 == bn) break;
                bn = nb2;
            }
            m->xbn[off + f] = (int16_t)bn; m->xph[off + f] = (int16_t)bp;
        }
    }
    free(is);
    return 0;
}

static int int_cap(const Motion *m) { int cap = ticks_of(m->cfg.interrupt_end_max_s); return cap < m->t_into ? m->t_into : cap; }

static double exit_pick(const Motion *m, int c, double fmin, double rate, int *fx, int *bx, double *ph)
{
    int last = ml_clip_last(m->pk, c), off = m->tab_off[c], cap = int_cap(m);
    int f0 = (int)ceil(fmin - 1e-9);
    f0 = f0 < 0 ? 0 : f0 > last ? last : f0;
    int bnN = m->e2i_bn[c] > 0 ? m->e2i_bn[c] : m->t_e2i;
    int fN = last - bnN + 1 < f0 ? f0 : last - bnN + 1;
    double best = fmax(0.0, ceil((fN - fmin) / rate - 1e-9)) + bnN;
    *fx = fN; *bx = bnN; *ph = resume_phase(m, c, (double)fN, last);
    for (int f = f0; f < last; f++) {
        int bn = m->xbn[off + f];
        if (bn < 0 || bn > cap) continue;
        double t = fmax(0.0, ceil((f - fmin) / rate - 1e-9)) + bn;
        if (t < best) { best = t; *fx = f; *bx = bn; *ph = (double)m->xph[off + f]; }
    }
    return best;
}

static double path_excess(Motion *m, const MTrack *nt, int bn)
{
    if (!m->cfg.keep_out || bn < 2) return 0.0;
    double *pa = m->pbuf, *pb = pa + m->nc, *pc = pb + m->nc, *ps = pc + m->nc, worst = 0.0;
    for (int k = 1; k < PATH_N; k++) {
        int n = (int)lround((double)bn * k / PATH_N);
        MTrack b = *nt; track_ahead(&b, n);
        eval_ahead(m, n, pa, ps); mt_sample(m, &b, pb);
        double w = ml_smooth((n + 1.0) / (bn + 1.0)), da[2], db[2], dc[2];
        memcpy(pc, pa, sizeof(double) * m->nc);
        blend_into(m, pc, pb, w);
        hand_depth(m, pa, m->pbasis, m->ppose, da);
        hand_depth(m, pb, m->pbasis, m->ppose, db);
        hand_depth(m, pc, m->pbasis, m->ppose, dc);
        for (int s = 0; s < 2; s++) worst = fmax(worst, dc[s] - ((1.0 - w) * da[s] + w * db[s]));
    }
    return worst;
}

static double plan_cost(double ticks, int pop, double deep)
{
    return ticks + (pop ? 1e7 : 0.0) + (deep > PATH_DEEP_M ? 1e5 + 1e5 * deep : 0.0);
}

static int interrupt_worst(Motion *m)
{
    int acap = ticks_of(m->cfg.adapt_max_s), icap = int_cap(m);
    if (acap < m->t_into) acap = m->t_into;
    int worst = 1 + icap;
    for (int c = 0; c < (int)m->pk->n_clips; c++) {
        int off = m->tab_off[c];
        if (off < 0 || m->xbn[off] < 0) continue;
        MTrack t;
        int last = ml_clip_last(m->pk, c), fx, bx, role = clip_role(m, c), wc = 0;
        double ph;
        track_init(m, &t, c, role, -1, 0.0);
        for (int f = 0; f <= last; f++) {
            int x = (int)exit_pick(m, c, (double)f, t.rate, &fx, &bx, &ph);
            if (x > wc) wc = x;
        }
        int b = 2 + (role == MOTION_END ? (icap > acap ? icap : acap) : acap) + wc;
        if (b > worst) worst = b;
    }
    return worst;
}

void motion_config_default(MotionConfig *c)
{
    *c = (MotionConfig){.springs = 1, .feet = 1, .keep_out = 1, .adapt = 1,
                        .adapt_max_s = 1.0, .step_min_m = 0.005, .cooldown_s = 6.0,
                        .interrupt_end_max_s = 2.0, .max_catchup = 8, .seed = 1};
}

static const char *short_name(const char *n)
{
    return strncmp(n, "Authored_", 9) == 0 ? n + 9 : strncmp(n, "Robin_Ani_", 10) == 0 ? n + 10 : n;
}

static int find_set(const Motion *m, const char *name)
{
    for (int s = 0; s < m->nset; s++)
        if (strcmp(m->sets[s].name, name) == 0 || strcmp(m->sets[s].shortname, name) == 0) return s;
    return -1;
}

static int clip_prop(const BodyPack *pk, int ci, const char *key, char *buf, size_t cap)
{
    const BodyClip *cl = &pk->clips[ci];
    for (uint32_t i = 0; i < cl->n_props; i++) {
        const BodyClipProp *p = &pk->clip_props[cl->prop0 + i];
        if (strcmp(body_str(pk, p->key), key) != 0) continue;
        const char *v = body_str(pk, p->value);
        size_t n = strlen(v);
        if (n >= 2 && v[0] == '"' && v[n - 1] == '"') { v++; n -= 2; }
        if (n >= cap) n = cap - 1;
        memcpy(buf, v, n); buf[n] = 0;
        return 1;
    }
    return 0;
}

Motion *motion_create(const BodyPack *pk, const MotionConfig *cfg, char *err, size_t errlen)
{
    Motion *m = calloc(1, sizeof *m);
    if (!m) { snprintf(err, errlen, "out of memory"); return NULL; }
    m->pk = pk;
    if (cfg) m->cfg = *cfg; else motion_config_default(&m->cfg);
    if (m->cfg.max_catchup < 1) m->cfg.max_catchup = 1;
    m->nb = (int)pk->n_bones; m->ns = (int)pk->n_shapes; m->nc = (int)pk->n_chan;

    uint32_t x = m->cfg.seed * 0x9E3779B9u + 0x7F4A7C15u;
    x ^= x >> 16; x *= 0x85EBCA6Bu; x ^= x >> 13; x *= 0xC2B2AE35u; x ^= x >> 16;
    m->rng = x ? x : 1u;

    if (mrig_init(&m->rig, pk) || mik_init(&m->ik, pk, &m->rig) || msp_init(&m->sp, pk, &m->rig) ||
        msp_in_alloc(&m->sp, &m->in[0]) || msp_in_alloc(&m->sp, &m->in[1])) {
        snprintf(err, errlen, "springs or IK init failed");
        motion_destroy(m); return NULL;
    }
    if (mik_live(&m->ik, 0.02, 0.01) < 0) goto fail;
    m->ik.nth = 2; m->ik_ready = 1;

    char nm[128];
    m->idle = ml_setting_str(pk, "motion_preview.IDLE", nm, sizeof nm) && nm[0] ? body_find_clip(pk, nm) : -1;
    if (m->idle < 0) { snprintf(err, errlen, "missing idle clip"); motion_destroy(m); return NULL; }
    m->period = ml_clip_last(pk, m->idle) + 1;

    for (uint32_t i = 0; i < pk->n_clip_sets && m->nset < MSET_MAX; i++) {
        const BodyClipSet *cs = &pk->clip_sets[i];
        const char *n = body_str(pk, cs->name);
        if (strncmp(n, "Robin_Ani_Gal_", 14) != 0 && strncmp(n, "Authored_", 9) != 0) continue;
        int full = cs->start >= 0 && cs->loop >= 0 && cs->end >= 0;
        if (!full && cs->once < 0) continue;
        m->sets[m->nset++] = (MSet){n, short_name(n), full ? cs->start : -1, full ? cs->loop : -1,
                                    full ? cs->end : -1, full ? -1 : cs->once};
    }

    m->t_into = ticks_of(rsetting_num(pk, "game_controller.dialogue", "into_pose_s", -1, 0.2));
    m->t_s2l = ticks_of(rsetting_num(pk, "game_controller.dialogue", "start_to_loop_s", -1, 0.1));
    m->t_l2e = ticks_of(rsetting_num(pk, "game_controller.dialogue", "loop_to_end_s", -1, 0.2));
    m->t_e2i = ticks_of(rsetting_num(pk, "game_controller.dialogue", "end_to_idle_s", -1, 0.1));
    m->exit_time = rsetting_num(pk, "game_controller.dialogue", "start_exit_time", -1, 0.9);
    m->t_mouth = ticks_of(0.1);

    int nclip = (int)pk->n_clips, nb = m->nb, nc = m->nc, N = m->sp.N;
    ALLOC(m->in_scope, nclip); ALLOC(m->dyn, nclip); ALLOC(m->tab_off, nclip);
    ALLOC(m->resume, nclip); ALLOC(m->e2i_bn, nclip); ALLOC(m->low, 2 * nclip);
    ALLOC(m->is_spring, nb); ALLOC(m->fs, nc); ALLOC(m->chan, nc);
    ALLOC(m->tmp, nc); ALLOC(m->tmp2, nc); ALLOC(m->tmp3, nc); ALLOC(m->tmp4, nc);
    ALLOC(m->outbuf, 2 * nc); ALLOC(m->basis, 16 * nb); ALLOC(m->pose, 16 * nb);
    ALLOC(m->pbuf, 4 * nc); ALLOC(m->pbasis, 16 * nb); ALLOC(m->ppose, 16 * nb);
    ALLOC(m->qout, 4 * (N > 0 ? N : 1)); ALLOC(m->idle_q, 4 * N * m->period);
    ALLOC(m->idle_l, 3 * N * m->period); ALLOC(m->toechain, nb);
    m->out_prev = m->outbuf; m->out_cur = m->outbuf + nc;

    for (int r = 0; r < N; r++) m->is_spring[m->sp.sbone[r]] = 1;
    m->in_scope[m->idle] = 1;
    for (int s = 0; s < m->nset; s++) {
        int cs[4] = {m->sets[s].start, m->sets[s].loop, m->sets[s].end, m->sets[s].once};
        for (int k = 0; k < 4; k++) if (cs[k] >= 0) m->in_scope[cs[k]] = 1;
    }
    for (int c = 0; c < nclip; c++) {
        char buf[16];
        m->dyn[c] = (uint8_t)(clip_prop(pk, c, "zzz_dynamics", buf, sizeof buf) &&
                              (strcmp(buf, "1") == 0 || strcmp(buf, "true") == 0 || strcmp(buf, "True") == 0));
    }
    for (int f = 0; f < m->period; f++) {
        ml_sample_f(m, m->idle, (double)f, 1, m->period - 1, m->fs);
        for (int r = 0; r < N; r++) {
            int b = m->sp.sbone[r], con = (pk->bones[b].flags & BODY_BONE_CONNECTED) != 0;
            double *q = m->idle_q + 4 * (f * N + r), *l = m->idle_l + 3 * (f * N + r);
            for (int i = 0; i < 4; i++) q[i] = (double)m->fs[10 * b + 3 + i];
            mq_normalize(q);
            for (int i = 0; i < 3; i++) l[i] = con ? 0.0 : (double)m->fs[10 * b + i];
        }
    }
    uint8_t *mark = calloc((size_t)nb, 1);
    if (!mark) goto fail;
    for (int j = 0; j < 2; j++) for (int b = m->ik.toe[j]; b >= 0; b = m->rig.parent[b]) mark[b] = 1;
    for (int b = 0; b < nb; b++) if (mark[b]) m->toechain[m->n_toechain++] = b;
    free(mark);

    if (build_tables(m)) goto fail;

    for (int c = 0; c < nclip; c++) {
        int role = m->in_scope[c] ? clip_role(m, c) : MOTION_IDLE;
        if (role != MOTION_END && role != MOTION_ONCE) continue;
        int last = ml_clip_last(pk, c);
        m->resume[c] = m->dyn[c] ? last % m->period : 0;
        int bn = m->t_e2i, cap = ticks_of(m->cfg.adapt_max_s);
        for (int it = 0; it < 4 && m->cfg.adapt; it++) {
            MTrack a, b;
            track_init(m, &a, c, role, -1, (double)(last - bn + 1 > 0 ? last - bn + 1 : 0));
            track_init(m, &b, m->idle, MOTION_IDLE, -1, resume_phase(m, c, a.frame, last));
            double own = fmax(ml_own_window(m, &a, bn), ml_own_window(m, &b, bn));
            mt_sample(m, &a, m->tmp); mt_sample(m, &b, m->tmp2);
            int nb2 = adapt_step(ml_gap_deg(m, m->tmp, m->tmp2), own, m->t_e2i, cap);
            if (nb2 == bn) break;
            bn = nb2;
        }
        m->e2i_bn[c] = bn;
    }
    if (build_exits(m)) goto fail;
    m->int_exit = -1; m->phase = MOTION_IDLE; m->cur_set = -1;
    if (ml_init(m, err, errlen)) { motion_destroy(m); return NULL; }
    m->lim.interrupt_max_s = interrupt_worst(m) / TICK_HZ;
    tick(m); m->alpha = 1.0;
    return m;
fail:
    snprintf(err, errlen, "out of memory");
    motion_destroy(m);
    return NULL;
}

void motion_destroy(Motion *m)
{
    if (!m) return;
    ml_free(m);
    msp_in_free(&m->in[0]); msp_in_free(&m->in[1]);
    msp_free(&m->sp); mik_free(&m->ik); mrig_free(&m->rig);
    void *ps[] = {m->in_scope, m->dyn, m->tab_off, m->own, m->toe, m->plant, m->kdep, m->resume,
                  m->e2i_bn, m->xbn, m->xph, m->low, m->is_spring, m->fs, m->chan, m->tmp, m->tmp2,
                  m->tmp3, m->tmp4, m->outbuf, m->basis, m->pose, m->pbuf, m->pbasis, m->ppose,
                  m->qout, m->idle_q, m->idle_l, m->toechain};
    for (size_t i = 0; i < sizeof ps / sizeof ps[0]; i++) free(ps[i]);
    free(m);
}

static void write_out(const Motion *m, float *o)
{
    if (m->alpha >= 1.0) { memcpy(o, m->out_cur, sizeof(float) * m->nc); return; }
    const float *a = m->out_prev, *b = m->out_cur;
    float w = (float)m->alpha;
    for (int i = 0; i < m->nc; i++) o[i] = a[i] + w * (b[i] - a[i]);
    for (int bone = 0; bone < m->nb; bone++) {
        const float *qa = a + 10 * bone + 3, *qb = b + 10 * bone + 3;
        float s = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3] < 0.0f ? -1.0f : 1.0f, q[4], n = 0.0f;
        for (int i = 0; i < 4; i++) { q[i] = qa[i] + w * (s * qb[i] - qa[i]); n += q[i] * q[i]; }
        n = sqrtf(n);
        for (int i = 0; i < 4; i++) o[10 * bone + 3 + i] = n > 0.0f ? q[i] / n : qa[i];
    }
}

void motion_step(Motion *m, double dt, BodyFrame *out)
{
    if (dt > 0.0 && isfinite(dt)) {
        double a = m->alpha + dt * TICK_HZ, r = nearbyint(a);
        if (fabs(a - r) < 1e-9) a = r;
        int run = 0;
        while (a > 1.0) {
            if (run == m->cfg.max_catchup) { m->dropped += (long long)ceil(a - 1.0 - 1e-9); a = 1.0; break; }
            tick(m); run++;
            a -= 1.0; r = nearbyint(a);
            if (fabs(a - r) < 1e-9) a = r;
        }
        m->alpha = a;
    }
    if (out) { write_out(m, out->chan); body_pose(m->pk, out); }
}

static int request_set(Motion *m, int s, double hold_s)
{
    if ((m->phase == MOTION_START || m->phase == MOTION_LOOP) && m->cur_set == s && m->qn == 0) {
        m->release = 0;
        int h = hold_s < 0.0 ? -1 : ticks_of(hold_s);
        m->hold_ticks = h < 0 ? -1 : (m->phase == MOTION_LOOP ? m->loop_ticks + h : h);
        return MOTION_STARTED;
    }
    if (m->qn >= MQ_MAX) return MOTION_FULL;
    m->q[m->qn++] = (MReq){s, hold_s};
    if (m->phase == MOTION_IDLE && !ml_blending(m) && m->qn == 1 && !m->int_plan && m->int_exit < 0)
        return MOTION_STARTED;
    if (m->phase == MOTION_START || m->phase == MOTION_LOOP) m->release = 1;
    return MOTION_QUEUED;
}

int motion_request(Motion *m, const char *set, double hold_s)
{
    if (!set) return MOTION_UNKNOWN;
    if (strcmp(set, "idle") == 0) { motion_idle(m); return MOTION_STARTED; }
    int s = find_set(m, set);
    return s < 0 ? MOTION_UNKNOWN : request_set(m, s, hold_s);
}

static const struct { const char *mood; const char *fam[4]; } MOODS[] = {
    {"cheerful",  {"Gal_Happy", "Wave", NULL, NULL}},
    {"warm",      {"Gal_Happy", "Gal_Shy", NULL, NULL}},
    {"surprised", {"Gal_Surprise", NULL, NULL, NULL}},
    {"concerned", {"Gal_Think", NULL, NULL, NULL}},
    {"serious",   {"Gal_Think", NULL, NULL, NULL}},
    {"urgent",    {"Gal_Surprise", NULL, NULL, NULL}},
    {"calm",      {"Gal_Think", NULL, NULL, NULL}},
};

int motion_request_mood(Motion *m, const char *mood, double hold_s)
{
    if (!mood) return MOTION_UNKNOWN;
    int k = -1;
    for (size_t i = 0; i < sizeof MOODS / sizeof MOODS[0]; i++)
        if (strcmp(MOODS[i].mood, mood) == 0) k = (int)i;
    if (k < 0) return MOTION_UNKNOWN;
    int cand[4], n = 0;
    for (int i = 0; i < 4 && MOODS[k].fam[i]; i++) {
        int s = find_set(m, MOODS[k].fam[i]);
        if (s >= 0) cand[n++] = s;
    }
    if (n == 0) return MOTION_NONE;
    if (m->phase != MOTION_IDLE || ml_blending(m) || m->qn > 0 || m->int_plan || m->int_exit >= 0) return MOTION_BUSY;
    if (m->cooldown > 1e-9) return MOTION_COOLDOWN;
    uint32_t x = m->rng; x ^= x << 13; x ^= x >> 17; x ^= x << 5; m->rng = x;
    m->cooldown = m->cfg.cooldown_s;
    return request_set(m, cand[x % (uint32_t)n], hold_s);
}

void motion_release(Motion *m) { if (m->phase == MOTION_START || m->phase == MOTION_LOOP) m->release = 1; }
void motion_idle(Motion *m) { m->qn = 0; motion_release(m); }

static int best_frame(Motion *m, int clip, int role, int set, int limit, int step, const double *ref)
{
    double best = 1e300;
    int bf = 0;
    MTrack nt;
    for (int f = 0; f < limit; f += step) {
        track_init(m, &nt, clip, role, set, (double)f);
        mt_sample(m, &nt, m->tmp);
        double g = ml_gap_deg(m, ref, m->tmp);
        if (g < best) { best = g; bf = f; }
    }
    return bf;
}

double motion_interrupt(Motion *m)
{
    m->qn = 0; ml_interrupt_layers(m);
    double mouth_s = m->t_mouth / TICK_HZ, ticks = 0.0;
    MTrack *t = top(m);
    m->int_plan = 0; m->int_exit = -1;
    if (m->phase == MOTION_IDLE) {
        ticks = ml_blending(m) ? t->bn - t->bt : 0;
    } else if ((m->phase == MOTION_END || m->phase == MOTION_ONCE) &&
               (t->kind == MOTION_END || t->kind == MOTION_ONCE) && m->tab_off[t->clip] >= 0) {
        int rem = t->bn - t->bt < 1 ? 1 : t->bn - t->bt, fx = t->last, bx = m->t_e2i;
        double ph = 0.0;
        ticks = rem + exit_pick(m, t->clip, t->frame + t->rate * rem, t->rate, &fx, &bx, &ph);
        m->int_exit = fx; m->int_exit_bn = bx; m->int_exit_ph = ph; m->release = 0;
    } else {
        int s = m->cur_set, cap = int_cap(m), end = s >= 0 ? m->sets[s].end : -1;
        double bestc = 1e300;
        eval_tracks(m, m->tmp2);
        MTrack nt;
        if (end >= 0 && m->tab_off[end] >= 0) {
            int last = ml_clip_last(m->pk, end), g = best_frame(m, end, MOTION_END, s, last + 1, 3, m->tmp2);
            int cg[2] = {g, 0}, ncg = (m->phase == MOTION_LOOP && g != 0) ? 2 : 1;
            for (int k = 0; k < ncg; k++) {
                track_init(m, &nt, end, MOTION_END, s, (double)cg[k]);
                int bj = adapt_cap(m, m->t_l2e, m->tmp2, &nt, cap);
                int pop = adapt_cap(m, m->t_l2e, m->tmp2, &nt, XCAP) > cap, fx = last, bx = m->t_e2i;
                double ph = 0.0, tot = 1 + bj + exit_pick(m, end, cg[k] + nt.rate * bj, nt.rate, &fx, &bx, &ph);
                double cost = plan_cost(tot, pop, path_excess(m, &nt, bj));
                if (cost < bestc) {
                    bestc = cost; ticks = tot; m->int_plan = 1; m->int_g = cg[k];
                    m->int_bn = bj; m->int_exit = fx; m->int_exit_bn = bx; m->int_exit_ph = ph;
                }
            }
        }
        int bp = best_frame(m, m->idle, MOTION_IDLE, -1, m->period, 2, m->tmp2);
        double iph = (double)((bp + 1) % m->period);
        track_init(m, &nt, m->idle, MOTION_IDLE, -1, iph);
        int bS = adapt_cap(m, m->t_into, m->tmp2, &nt, cap);
        int popS = adapt_cap(m, m->t_into, m->tmp2, &nt, XCAP) > cap;
        if (plan_cost(1 + bS, popS, path_excess(m, &nt, bS)) < bestc) {
            ticks = 1 + bS; m->int_plan = 2; m->int_phase = iph; m->int_bn = bS; m->int_exit = -1;
        } else if (m->int_plan != 1) {
            m->int_exit = -1;
        }
        m->release = 0;
    }
    double s = ticks / TICK_HZ;
    return s > mouth_s ? s : mouth_s;
}

void motion_status(const Motion *m, MotionStatus *st)
{
    memset(st, 0, sizeof *st);
    const MTrack *t = &m->tr[m->ntr - 1];
    st->phase = m->phase; st->set = m->cur_set >= 0 ? m->sets[m->cur_set].name : ""; st->clip = t->clip;
    double f = t->frame + (m->alpha - 1.0) * t->rate;
    if (t->loop && f < 0.0) f += t->last + 1.0;
    st->frame = f < 0.0 ? 0.0 : f;
    st->prev_frame = t->frame - t->rate < 0.0 ? (t->loop ? t->frame - t->rate + t->last + 1.0 : 0.0) : t->frame - t->rate;
    st->blending = t->bt < t->bn; st->blend_w = mt_weight(t); st->blend_ticks = t->bn;
    st->queued = m->qn; st->tick = m->tick; st->alpha = m->alpha;
    st->look_w = m->look_w; st->look_yaw = m->look_yaw_applied; st->look_pitch = m->look_pitch_applied;
    st->cooldown_left = m->cooldown > 0.0 ? m->cooldown : 0.0;
    st->seam = m->seam; st->lock[0] = m->lk[0]; st->lock[1] = m->lk[1];
    st->dropped_ticks = m->dropped; st->face_w = m->face[1].clip >= 0 ? m->face[1].w : 0.0;
    st->blink_scale = m->blink_scale; st->body_blinks = m->own_blink[t->clip]; st->eye_open = m->eye_open_out;
}

int motion_set_count(const Motion *m) { return m->nset; }
const char *motion_set_name(const Motion *m, int i) { return i >= 0 && i < m->nset ? m->sets[i].name : NULL; }
