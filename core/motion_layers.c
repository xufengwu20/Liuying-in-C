/* motion_layers.c: face, blink, mouth, look-at, foot plant lock, hand keep-out, and springs. */
#include "motion_live.h"

#include <stdio.h>

#define LALLOC(p, n) do { (p) = calloc((size_t)(n) > 0 ? (size_t)(n) : 1, sizeof *(p)); if (!(p)) goto fail; } while (0)

#define LOOK_HL          0.12
#define LOOK_SLOW_HL     0.3
#define LOOK_HEAD_SHARE  0.7
#define LOOK_MARGIN      3.0
#define LOOK_KNEE        2.5
#define LOOK_YIELD_LO    0.5
#define LOOK_YIELD_HI    1.0
#define KEEP_DECAY_TICKS 4.0
#define KEEP_RISE_TICKS  2.0

static const struct { const char *name; double l, r; } EYE_C[] = {
    {"Fac_Eye_Close", 0.884, 0.884},    {"Fac_Eye_HalfClose", 0.214, 0.214},
    {"Fac_Eye_L_Wink", 0.762, 0.0},     {"Fac_Eye_R_Wink", 0.0, 0.759},
    {"Fac_Eye_L_Open", -0.175, 0.0},    {"Fac_Eye_R_Open", 0.0, -0.175},
    {"Fac_Eye_MidDown", 0.191, 0.191},  {"Fac_Eye_Angry", 0.259, 0.259},
    {"Fac_Eye_Sad", 0.099, 0.099},      {"Fac_Eye_LowlidUp", 0.061, 0.061},
    {"Fac_Eye_MidUp", 0.007, 0.007},
};

static double open_of(const Motion *m, const double *sv)
{
    double o0 = 1.0, o1 = 1.0;
    for (int s = 0; s < m->ns; s++) {
        double cl = m->eyeC[2 * s], cr = m->eyeC[2 * s + 1];
        if (cl == 0.0 && cr == 0.0) continue;
        double v = r_clampd(sv[s], m->pk->shapes[s].slider_min, m->pk->shapes[s].slider_max);
        o0 -= v * cl; o1 -= v * cr;
    }
    return o0 < o1 ? o0 : o1;
}

static void rot_of(const double *M, double *R)
{
    for (int c = 0; c < 3; c++) {
        double n = fmax(sqrt(M[c] * M[c] + M[4 + c] * M[4 + c] + M[8 + c] * M[8 + c]), 1e-12);
        for (int r = 0; r < 3; r++) R[3 * r + c] = M[4 * r + c] / n;
    }
}

static void m3tv(double *o, const double *R, const double *v)
{
    double r[3];
    for (int i = 0; i < 3; i++) r[i] = R[i] * v[0] + R[3 + i] * v[1] + R[6 + i] * v[2];
    memcpy(o, r, sizeof r);
}

static void m3mul_t(double *o, const double *a, const double *b)
{
    double r[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r[3 * i + j] = a[3 * i] * b[3 * j] + a[3 * i + 1] * b[3 * j + 1] + a[3 * i + 2] * b[3 * j + 2];
    memcpy(o, r, sizeof r);
}

static void yaw_pitch(const double *d, double *yaw, double *pitch)
{
    double n = fmax(v3d_len(d), 1e-12);
    *yaw = atan2(d[0], d[2]) * MDEG;
    *pitch = asin(r_clampd(d[1] / n, -1.0, 1.0)) * MDEG;
}

static void turn_rel(const double *Rb, const double *Rb_rest, const double *Rref, const double *Rref_rest,
                     double *yaw, double *pitch)
{
    double v[3] = {Rb_rest[6], Rb_rest[7], Rb_rest[8]};
    ein3(v, Rb, 3, v); m3tv(v, Rref, v); ein3(v, Rref_rest, 3, v);
    yaw_pitch(v, yaw, pitch);
}

static void turn_mat(double *R, double cy, double cp, double ny, double np)
{
    double a = ny * MRAD, b = (cp - np) * MRAD, c = -cy * MRAD;
    double Ra[9] = {cos(a), 0, sin(a), 0, 1, 0, -sin(a), 0, cos(a)};
    double Rb[9] = {1, 0, 0, 0, cos(b), -sin(b), 0, sin(b), cos(b)};
    double Rc[9] = {cos(c), 0, sin(c), 0, 1, 0, -sin(c), 0, cos(c)};
    mm3(R, Ra, Rb); mm3(R, R, Rc);
}

static void turn_bone(Motion *m, double *chan, int b, const double *A)
{
    double R[9], qp[4], qa[4], t[4], u[4];
    rot_of(m->pose + 16 * b, R); m3_to_quat(qp, R); m3_to_quat(qa, A);
    double *qc = chan + 10 * b + 3, qn[4] = {qc[0], qc[1], qc[2], qc[3]}, qpc[4] = {qp[0], -qp[1], -qp[2], -qp[3]};
    mq_normalize(qn); mq_mul(t, qa, qp); mq_mul(u, qpc, t); mq_mul(t, qn, u); mq_normalize(t);
    memcpy(qc, t, sizeof t);
}

static void follow(MFollow *f, double goal, double hl, double maxd)
{
    double dt = 1.0 / TICK_HZ, y = 2.0 * 0.6931471805599453 / hl;
    double j0 = f->x - goal, j1 = f->v + j0 * y, e = exp(-y * dt);
    double x = e * (j0 + j1 * dt) + goal, v = e * (f->v - j1 * y * dt);
    if (maxd > 0.0 && fabs(x - f->x) > maxd) { x = f->x + (x > f->x ? maxd : -maxd); v = (x - f->x) / dt; }
    f->x = x; f->v = v;
}

static int cmp_d(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

static double p99(double *v, int n)
{
    if (n <= 0) return 0.0;
    qsort(v, (size_t)n, sizeof *v, cmp_d);
    int i = (int)ceil(0.99 * n) - 1;
    return v[i < 0 ? 0 : i >= n ? n - 1 : i];
}

static void gaze_of(const Motion *m, double *hy, double *hp, double *ey, double *ep)
{
    double Rc[9], Rh[9], Re[9];
    rot_of(m->pose + 16 * m->chest, Rc); rot_of(m->pose + 16 * m->head, Rh);
    turn_rel(Rh, m->Rrest[1], Rc, m->Rrest[0], hy, hp);
    if (m->eye[0] >= 0) { rot_of(m->pose + 16 * m->eye[0], Re); turn_rel(Re, m->Rrest[2], Rh, m->Rrest[1], ey, ep); }
    else *ey = *ep = 0.0;
}

int ml_init(Motion *m, char *err, size_t errlen)
{
    const BodyPack *pk = m->pk;
    int ns = m->ns, nb = m->nb, nclip = (int)pk->n_clips;
    double *acc = NULL;
    m->head = body_find_bone(pk, "Bip001 Head");
    m->chest = body_find_bone(pk, "Bip001 Spine2");
    if (m->chest < 0) m->chest = body_find_bone(pk, "Bip001 Spine1");
    static const char *en[4] = {"Skn_L_Eye", "Skn_R_Eye", "Skn_L_Highlights", "Skn_R_Highlights"};
    for (int k = 0; k < 4; k++) m->eye[k] = body_find_bone(pk, en[k]);
    if (m->head < 0 || m->chest < 0) { snprintf(err, errlen, "missing Head or Spine2"); return -1; }

    LALLOC(m->own_blink, nclip); LALLOC(m->is_mouth, ns); LALLOC(m->mouth_idx, ns);
    LALLOC(m->eyeC, 2 * ns); LALLOC(m->mouth_val, ns); LALLOC(m->mouth_last, ns);
    for (int s = 0; s < ns; s++) {
        const char *n = body_str(pk, pk->shapes[s].name);
        if (strncmp(n, "Fac_Mth_", 8) == 0 || strncmp(n, "Fac_Tooth_", 10) == 0) {
            m->is_mouth[s] = 1; m->mouth_idx[m->n_mouth++] = s;
        }
        for (size_t k = 0; k < sizeof EYE_C / sizeof EYE_C[0]; k++)
            if (strcmp(n, EYE_C[k].name) == 0) { m->eyeC[2 * s] = EYE_C[k].l; m->eyeC[2 * s + 1] = EYE_C[k].r; }
    }

    char nm[160];
    m->blink_clip = ml_setting_str(pk, "motion_preview.BLINK", nm, sizeof nm) ? body_find_clip(pk, nm) : -1;
    m->blink_k = -1;
    if (m->blink_clip >= 0) {
        int last = ml_clip_last(pk, m->blink_clip);
        m->blink_n = last + 1;
        LALLOC(m->boff, m->blink_n * ns);
        for (int f = 0; f <= last; f++) {
            ml_sample_f(m, m->blink_clip, (double)f, 0, last, m->fs);
            for (int s = 0; s < ns; s++) m->boff[f * ns + s] = m->fs[10 * nb + s];
        }
        for (int s = 0; s < ns; s++) {
            float lo = 1e30f, hi = -1e30f, base = m->boff[s];
            for (int f = 0; f <= last; f++) {
                float x = m->boff[f * ns + s];
                if (x < lo) lo = x;
                if (x > hi) hi = x;
            }
            for (int f = last; f >= 0; f--)
                m->boff[f * ns + s] = (hi - lo < 0.02f || m->is_mouth[s]) ? 0.0f : m->boff[f * ns + s] - base;
        }
    }

    for (int c = 0; c < nclip; c++) {
        if (!m->in_scope[c]) continue;
        int last = ml_clip_last(pk, c), run = 0, own = 0;
        for (int f = 0; f <= last + 1; f++) {
            int closed = 0;
            if (f <= last) {
                ml_sample_f(m, c, (double)f, 0, last, m->fs);
                for (int s = 0; s < ns; s++) m->tmp[s] = (double)m->fs[10 * nb + s];
                closed = open_of(m, m->tmp) < 0.5;
            }
            if (closed) run++;
            else { if (run > 0 && run < (int)lround(0.5 * TICK_HZ)) own = 1; run = 0; }
        }
        m->own_blink[c] = (uint8_t)own;
    }

    int bs[4] = {m->chest, m->head, m->eye[0], m->eye[1]};
    for (int k = 0; k < 4; k++) {
        if (bs[k] < 0) { memset(m->Rrest[k], 0, sizeof m->Rrest[k]); m->Rrest[k][0] = m->Rrest[k][4] = m->Rrest[k][8] = 1.0; }
        else rot_of(m->rig.rest + 16 * bs[k], m->Rrest[k]);
    }

    int n = m->ntab > 0 ? m->ntab : 1, k = 0, ks = 0;
    acc = calloc((size_t)n * 6, sizeof(double));
    if (!acc) goto fail;
    double *ay = acc, *ap = acc + n, *by = acc + 2 * n, *bp = acc + 3 * n, *sh = acc + 4 * n, *se = acc + 5 * n;
    for (int c = 0; c < nclip; c++) {
        if (!m->in_scope[c]) continue;
        int last = ml_clip_last(pk, c);
        double fps = pk->clips[c].fps > 0 ? pk->clips[c].fps : 60.0, py = 0, pp = 0, qy = 0, qp = 0;
        for (int f = 0; f <= last && k < n; f++) {
            ml_sample_f(m, c, (double)f, 0, last, m->fs);
            for (int i = 0; i < m->nc; i++) m->tmp[i] = (double)m->fs[i];
            ik_pose(&m->ik, m->tmp, m->basis, m->pose);
            double hy, hp, ey, ep;
            gaze_of(m, &hy, &hp, &ey, &ep);
            ay[k] = fabs(hy); ap[k] = fabs(hp); by[k] = fabs(ey); bp[k] = fabs(ep); k++;
            if (f > 0) {
                sh[ks] = sqrt((hy - py) * (hy - py) + (hp - pp) * (hp - pp)) * fps;
                se[ks] = sqrt((ey - qy) * (ey - qy) + (ep - qp) * (ep - qp)) * fps;
                ks++;
            }
            py = hy; pp = hp; qy = ey; qp = ep;
        }
    }
    m->lim.head_yaw = p99(ay, k); m->lim.head_pitch = p99(ap, k);
    m->lim.eye_yaw = p99(by, k);  m->lim.eye_pitch = p99(bp, k);
    m->lim.head_speed = p99(sh, ks); m->lim.eye_speed = p99(se, ks);
    if (m->lim.eye_speed < 1.0) m->lim.eye_speed = m->lim.head_speed;
    free(acc); acc = NULL;

    double g = 1e300;
    for (int j = 0; j < 2; j++) g = fmin(g, m->low[2 * m->idle + j] - m->rig.rest[16 * m->ik.toe[j] + 7]);
    m->lim.ground_m = g;
    m->face[0].clip = m->face[1].clip = -1;
    m->lk[0] = m->lk[1] = LK_FREE;
    return 0;
fail:
    free(acc);
    snprintf(err, errlen, "out of memory");
    return -1;
}

void ml_free(Motion *m)
{
    void *ps[] = {m->own_blink, m->is_mouth, m->mouth_idx, m->eyeC, m->mouth_val, m->mouth_last, m->boff};
    for (size_t i = 0; i < sizeof ps / sizeof ps[0]; i++) free(ps[i]);
}

static void face_layers(Motion *m, double *chan)
{
    const BodyPack *pk = m->pk;
    int ns = m->ns, nb = m->nb;
    double *sv = chan + 10 * nb;

    for (int i = 0; i < 2; i++) {
        MFace *f = &m->face[i];
        if (f->clip < 0) continue;
        f->w = !f->out ? ml_smooth(fmin((f->k + 1.0) / f->n_in, 1.0))
                       : f->w0 * fmax(1.0 - (f->k + 1.0) / f->n_out, 0.0);
        ml_sample_f(m, f->clip, f->frame, f->loop, f->last, m->fs);
        const uint8_t *km = pk->clip_kmask + pk->clips[f->clip].kmask0 + nb;
        for (int s = 0; s < ns; s++)
            if (km[s] && !(m->speaking && m->is_mouth[s]))
                sv[s] = sv[s] * (1.0 - f->w) + (double)m->fs[10 * nb + s] * f->w;
        f->k++; f->frame += f->rate;
        if (f->loop) { if (f->frame >= f->last + 1.0) f->frame -= f->last + 1.0; }
        else if (f->frame > f->last) f->frame = f->last;
        if (f->out && f->k >= f->n_out) f->clip = -1;
    }

    m->blink_scale = 0.0;
    if (m->blink_k >= 0) {
        double o = open_of(m, sv);
        double sc = m->own_blink[m->tr[m->ntr - 1].clip] ? 0.0 : ml_smooth(r_clampd((o - 0.5) / 0.3, 0.0, 1.0));
        const float *off = m->boff + m->blink_k * ns;
        if (sc > 0.0)
            for (int s = 0; s < ns; s++)
                if (off[s] != 0.0f)
                    sv[s] = r_clampd(sv[s] + (double)off[s] * sc, pk->shapes[s].slider_min, pk->shapes[s].slider_max);
        m->blink_scale = sc;
        if (++m->blink_k >= m->blink_n) m->blink_k = -1;
    }

    if (m->speaking) {
        for (int i = 0; i < m->n_mouth; i++) {
            int s = m->mouth_idx[i];
            sv[s] = m->mouth_last[s] = r_clampd((double)m->mouth_val[s], pk->shapes[s].slider_min, pk->shapes[s].slider_max);
        }
    } else if (m->mouth_k > 0) {
        double w = (double)(m->mouth_k - 1) / (m->t_mouth > 0 ? m->t_mouth : 1);
        for (int i = 0; i < m->n_mouth; i++) {
            int s = m->mouth_idx[i];
            sv[s] = sv[s] * (1.0 - w) + m->mouth_last[s] * w;
        }
        m->mouth_k--;
    }
    m->eye_open_out = open_of(m, sv);
}

static void target_arm(const Motion *m, const double *chan, double *p)
{
    const BodyInfo *in = m->pk->info;
    const double *root = chan + 10 * m->nb + m->ns;
    double P[16], T[16], R[16], t1[16], W[16], Wi[16];
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++) {
            P[4 * r + c] = in->arm_parent[4 * c + r]; R[4 * r + c] = in->arm_rs[4 * c + r]; T[4 * r + c] = (r == c);
        }
    T[3] = root[0]; T[7] = root[1]; T[11] = root[2];
    mm4(t1, P, T); mm4(W, t1, R); m4_inverse_affine(Wi, W);
    for (int i = 0; i < 3; i++)
        p[i] = Wi[4 * i] * m->look_pt[0] + Wi[4 * i + 1] * m->look_pt[1] + Wi[4 * i + 2] * m->look_pt[2] + Wi[4 * i + 3];
}

static double head_total(double clip, double add, double lim)
{
    double a = lim - LOOK_MARGIN, k2 = LOOK_KNEE * LOOK_KNEE;
    double hi = 0.5 * (a + clip + sqrt((a - clip) * (a - clip) + k2));
    double lo = -0.5 * (a - clip + sqrt((a + clip) * (a + clip) + k2));
    double r = add >= 0.0 ? hi - clip : clip - lo;
    return clip + r * tanh(add / r);
}

static void apply_gaze_turn(Motion *m, double *chan, int ref_b, const double *Rref_rest,
                            double cy, double cp, double dy, double dp, int b0, int b1)
{
    double Rref[9], F[9], Ra[9], A[9];
    rot_of(m->pose + 16 * ref_b, Rref); m3mul_t(F, Rref, Rref_rest);
    turn_mat(Ra, cy, cp, cy + dy, cp + dp);
    mm3(A, F, Ra); m3mul_t(A, A, F);
    turn_bone(m, chan, b0, A);
    if (b1 >= 0) turn_bone(m, chan, b1, A);
    ik_pose(&m->ik, chan, m->basis, m->pose);
}

static void look_layer(Motion *m, double *chan)
{
    const MotionLimits *L = &m->lim;
    double hy, hp, ey, ep;
    gaze_of(m, &hy, &hp, &ey, &ep);
    if (!m->look_ready) {
        m->lslow[0].x = hy; m->lslow[1].x = hp; m->lslow[2].x = ey; m->lslow[3].x = ep;
        m->look_ready = 1;
    }
    follow(&m->lslow[0], hy, LOOK_SLOW_HL, 0.0); follow(&m->lslow[1], hp, LOOK_SLOW_HL, 0.0);
    follow(&m->lslow[2], ey, LOOK_SLOW_HL, 0.0); follow(&m->lslow[3], ep, LOOK_SLOW_HL, 0.0);

    double gy[4] = {0};
    int engaged = 0;
    if (m->look_on) {
        double p[3], mid[3], d[3], Rc[9], C[9];
        target_arm(m, chan, p);
        int e0 = m->eye[0] >= 0 ? m->eye[0] : m->head, e1 = m->eye[1] >= 0 ? m->eye[1] : m->head;
        for (int i = 0; i < 3; i++) mid[i] = 0.5 * (m->pose[16 * e0 + 4 * i + 3] + m->pose[16 * e1 + 4 * i + 3]);
        v3sub(d, p, mid);
        rot_of(m->pose + 16 * m->chest, Rc); m3mul_t(C, Rc, m->Rrest[0]); m3tv(d, C, d);
        double dist = v3d_len(d), ty, tp;
        yaw_pitch(d, &ty, &tp);
        double k = m->look_engaged ? 1.15 : 1.0;
        engaged = dist > 0.2 && fabs(ty) <= k * (L->head_yaw + L->eye_yaw) &&
                  fabs(tp) <= k * (L->head_pitch + L->eye_pitch);
        if (engaged) {
            double sey = r_clampd((1.0 - LOOK_HEAD_SHARE) * ty, -L->eye_yaw, L->eye_yaw);
            double sep = r_clampd((1.0 - LOOK_HEAD_SHARE) * tp, -L->eye_pitch, L->eye_pitch);
            double hdy = r_clampd(ty - sey, -L->head_yaw, L->head_yaw);
            double hdp = r_clampd(tp - sep, -L->head_pitch, L->head_pitch);
            double s = fmax(fabs(m->lslow[0].x) / L->head_yaw, fabs(m->lslow[1].x) / L->head_pitch);
            double yl = 1.0 - ml_smooth(r_clampd((s - LOOK_YIELD_LO) / (LOOK_YIELD_HI - LOOK_YIELD_LO), 0.0, 1.0));
            gy[0] = (hdy - m->lslow[0].x) * yl; gy[1] = (hdp - m->lslow[1].x) * yl;
            double hfy = head_total(hy, m->lf[0].x, L->head_yaw), hfp = head_total(hp, m->lf[1].x, L->head_pitch);
            gy[2] = r_clampd(ty - hfy, -L->eye_yaw, L->eye_yaw) - m->lslow[2].x;
            gy[3] = r_clampd(tp - hfp, -L->eye_pitch, L->eye_pitch) - m->lslow[3].x;
        }
    }
    m->look_engaged = engaged;
    follow(&m->lw, engaged ? 1.0 : 0.0, LOOK_HL, 0.0);
    double hmax = L->head_speed / TICK_HZ, emax = L->eye_speed / TICK_HZ;
    follow(&m->lf[0], gy[0], LOOK_HL, hmax); follow(&m->lf[1], gy[1], LOOK_HL, hmax);
    follow(&m->lf[2], gy[2], LOOK_HL, emax); follow(&m->lf[3], gy[3], LOOK_HL, emax);
    m->look_w = m->lw.x;
    double ay = head_total(hy, m->lf[0].x, L->head_yaw) - hy, ap = head_total(hp, m->lf[1].x, L->head_pitch) - hp;
    m->look_yaw_applied = ay + m->lf[2].x; m->look_pitch_applied = ap + m->lf[3].x;
    if (fabs(ay) + fabs(ap) + fabs(m->lf[2].x) + fabs(m->lf[3].x) < 1e-9) return;
    if (fabs(ay) + fabs(ap) > 1e-9)
        apply_gaze_turn(m, chan, m->chest, m->Rrest[0], hy, hp, ay, ap, m->head, -1);
    if (fabs(m->lf[2].x) + fabs(m->lf[3].x) > 1e-9 && m->eye[0] >= 0)
        apply_gaze_turn(m, chan, m->head, m->Rrest[1], ey, ep, m->lf[2].x, m->lf[3].x, m->eye[0], m->eye[1]);
}

static void toes_of(const Motion *m, double t[2][3])
{
    for (int j = 0; j < 2; j++) m4_pos(t[j], m->pose + 16 * m->ik.toe[j]);
}

static void feet_layer(Motion *m, double *chan, int cut)
{
    toes_of(m, m->toe_pre);
    if (!m->cfg.feet || cut) {
        m->lk[0] = m->lk[1] = LK_FREE;
        memcpy(m->toe_shown, m->toe_pre, sizeof m->toe_shown);
        if (!m->cfg.feet) return;
    }
    const MIk *ik = &m->ik;
    int pushed = m->xf_new, settled = !ml_blending(m) && !pushed, any = 0;
    double target[2][3];
    for (int j = 0; j < 2; j++) {
        if (pushed) {
            const MTrack *o = &m->xf_out;
            int planted = ml_plant_at(m, o->clip, o->frame, o->loop, o->last, j);
            if ((m->lk[j] == LK_FREE && planted) || m->lk[j] == LK_STEP || m->lk[j] == LK_SLIDE) {
                m->lk[j] = LK_HOLD; memcpy(m->lk_pos[j], m->toe_shown[j], sizeof m->lk_pos[j]);
            }
        }
        if (m->lk[j] == LK_HOLD && settled) {
            double r[3]; v3sub(r, m->lk_pos[j], m->toe_pre[j]);
            double len = v3d_len(r);
            memcpy(m->lk_r[j], r, sizeof r); m->lk_k[j] = 0;
            if (len > m->cfg.step_min_m) {
                m->lk[j] = LK_STEP; m->lk_n[j] = (int)nearbyint(ik->step_time * TICK_HZ); m->lk_lift[j] = ik->step_lift[1] * len;
            } else {
                m->lk[j] = len > 1e-5 ? LK_SLIDE : LK_FREE;
            }
        }
        switch (m->lk[j]) {
        case LK_HOLD: memcpy(target[j], m->lk_pos[j], sizeof target[j]); break;
        case LK_STEP: {
            double u = (m->lk_k[j] + 1.0) / m->lk_n[j], w = ml_smooth(u), sn = sin(M_PI * u);
            for (int c = 0; c < 3; c++)
                target[j][c] = m->toe_pre[j][c] + m->lk_r[j][c] * (1.0 - w) + ik->up[c] * m->lk_lift[j] * sn;
            if (++m->lk_k[j] >= m->lk_n[j]) m->lk[j] = LK_FREE;
            break;
        }
        case LK_SLIDE: {
            double g = pow(0.5, (double)m->lk_k[j] / (ik->halflife * TICK_HZ));
            for (int c = 0; c < 3; c++) target[j][c] = m->toe_pre[j][c] + m->lk_r[j][c] * g;
            m->lk_k[j]++;
            if (v3d_len(m->lk_r[j]) * g < 1e-5) m->lk[j] = LK_FREE;
            break;
        }
        default: memcpy(target[j], m->toe_pre[j], sizeof target[j]); break;
        }
        for (int c = 0; c < 3; c++) any |= target[j][c] != m->toe_pre[j][c];
    }
    if (any) ik_hold_feet(&m->ik, chan, m->basis, m->pose, &target[0][0]);
    toes_of(m, m->toe_shown);
}

static double track_kdep(const Motion *m, const MTrack *t, int s)
{
    if (t->clip < 0 || m->tab_off[t->clip] < 0) return 0.0;
    const float *k = m->kdep + 2 * m->tab_off[t->clip];
    int i = (int)floor(t->frame);
    double u = t->frame - i;
    int i0 = ml_wrap_frame(i, t->loop, t->last), i1 = ml_wrap_frame(i + 1, t->loop, t->last);
    return k[2 * i0 + s] * (1.0 - u) + k[2 * i1 + s] * u;
}

static void keep_layer(Motion *m, double *chan, int cut)
{
    if (!m->cfg.keep_out) return;
    if (cut) memset(m->keep_s, 0, sizeof m->keep_s);
    double need[2][3] = {{0}, {0}};
    if (ml_blending(m)) {
        double d0[2] = {1.0, 1.0}, base[2] = {0}, rem = 1.0;
        for (int i = m->ntr - 1; i >= 0 && rem > 0.0; i--) {
            double w = i == 0 ? 1.0 : mt_weight(&m->tr[i]), wt = rem * w;
            for (int s = 0; s < 2; s++) base[s] += wt * track_kdep(m, &m->tr[i], s);
            rem *= 1.0 - w;
        }
        ik_keep_need(&m->ik, chan, m->basis, m->pose, 3, 1, base, need, d0);
        for (int s = 0; s < 2; s++) {
            double k = keep_share(m->ik.keep_margin, d0[s], base[s]);
            for (int c = 0; c < 3; c++) need[s][c] *= k;
        }
    }
    const double g = pow(0.5, 1.0 / KEEP_DECAY_TICKS), gr = pow(0.5, 1.0 / KEEP_RISE_TICKS);
    int any = 0;
    for (int s = 0; s < 2; s++) {
        double n2 = v3d_dot(need[s], need[s]), s2 = v3d_dot(m->keep_s[s], m->keep_s[s]);
        for (int c = 0; c < 3; c++)
            m->keep_s[s][c] = need[s][c] + (m->keep_s[s][c] - need[s][c]) * (n2 >= s2 ? gr : g);
        if (v3d_len(m->keep_s[s]) < 1e-6) memset(m->keep_s[s], 0, sizeof m->keep_s[s]);
        else any = 1;
    }
    if (any) ik_keep_apply(&m->ik, chan, m->basis, m->pose, 3, (const double (*)[3])m->keep_s);
}

static void spring_layer(Motion *m, double *chan, int cut)
{
    if (!m->cfg.springs || m->sp.N == 0) return;
    int cur = m->in_cur;
    msp_inputs(&m->sp, m->pose, &m->in[cur]);
    if (cut || !m->sp_started) {
        msp_reset(&m->sp, &m->in[cur], 60);
        msp_frame(&m->sp, &m->in[cur], &m->in[cur]);
        m->sp_started = 1;
    } else {
        msp_frame(&m->sp, &m->in[cur ^ 1], &m->in[cur]);
    }
    m->in_cur = cur ^ 1;
    msp_bake(&m->sp, m->basis, m->pose, m->sp.x, m->qout);
    for (int r = 0; r < m->sp.N; r++) memcpy(chan + 10 * m->sp.sbone[r] + 3, m->qout + 4 * r, sizeof(double) * 4);
}

void ml_layers(Motion *m, double *chan, int first)
{
    face_layers(m, chan);
    int need_pose = m->cfg.feet || m->cfg.keep_out || m->cfg.springs || m->look_on ||
                    fabs(m->lf[0].x) + fabs(m->lf[1].x) + fabs(m->lf[2].x) + fabs(m->lf[3].x) > 0.0;
    if (!need_pose) return;
    ik_pose(&m->ik, chan, m->basis, m->pose);
    look_layer(m, chan);
    feet_layer(m, chan, first);
    keep_layer(m, chan, first);
    spring_layer(m, chan, first);
}

void ml_interrupt_layers(Motion *m) { if (m->speaking) { m->speaking = 0; m->mouth_k = m->t_mouth; } }

int motion_face(Motion *m, const char *clip, double in_s, double out_s)
{
    int c = clip ? body_find_clip(m->pk, clip) : -1;
    if (clip && c < 0) return -1;
    MFace *nf = &m->face[1];
    if (nf->clip >= 0 && !nf->out) { m->face[0] = *nf; m->face[0].out = 1; m->face[0].k = 0; m->face[0].w0 = nf->w; }
    nf->clip = -1;
    if (c < 0) return 0;
    int n_in = (int)lround((in_s < 0 ? 0.15 : in_s) * TICK_HZ);
    int n_out = out_s < 0 ? 2 : (int)lround(out_s * TICK_HZ);
    memset(nf, 0, sizeof *nf);
    nf->clip = c; nf->last = ml_clip_last(m->pk, c);
    nf->loop = (m->pk->clips[c].flags & BODY_CLIP_LOOP) != 0;
    nf->rate = (m->pk->clips[c].fps > 0 ? m->pk->clips[c].fps : 60.0) / TICK_HZ;
    nf->n_in = n_in < 1 ? 1 : n_in; nf->n_out = n_out < 1 ? 1 : n_out;
    return c;
}

int motion_blink(Motion *m)
{
    if (m->blink_clip < 0 || m->own_blink[m->tr[m->ntr - 1].clip]) return 1;
    if (m->blink_k >= 0) return 2;
    m->blink_k = 0;
    return 0;
}

void motion_mouth(Motion *m, const float *values, int speaking)
{
    if (speaking) {
        if (values) memcpy(m->mouth_val, values, sizeof(float) * m->ns);
        m->speaking = 1; m->mouth_k = 0;
    } else if (m->speaking) {
        m->speaking = 0; m->mouth_k = m->t_mouth;
    }
}

void motion_look_at(Motion *m, const float *p)
{
    if (!p) { m->look_on = 0; return; }
    m->look_pt[0] = p[0]; m->look_pt[1] = p[1]; m->look_pt[2] = p[2]; m->look_on = 1;
}

void motion_limits(const Motion *m, MotionLimits *lim) { *lim = m->lim; }
