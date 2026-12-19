/* motion_live.h: shared Motion struct and internal helpers for motion.c, motion_layers.c, pupil.c. */
#ifndef MOTION_LIVE_H
#define MOTION_LIVE_H

#include "motion.h"
#include "motion_internal.h"

#define TICK_HZ 60.0
#define MT_MAX 6
#define MQ_MAX 4
#define MSET_MAX 64
#define MDEG 57.29577951308232
#define MRAD 0.017453292519943295

enum { LK_FREE = 0, LK_HOLD = 1, LK_STEP = 2, LK_SLIDE = 3 };

typedef struct MSet { const char *name, *shortname; int start, loop, end, once; } MSet;
typedef struct MTrack { int clip, kind, set; double frame, rate; int loop, last, dyn; double uscale, uoff; int bt, bn; } MTrack;
typedef struct MReq { int set; double hold_s; } MReq;
typedef struct MFollow { double x, v; } MFollow;
typedef struct MFace { int clip; double frame, rate; int last, loop, k, n_in, n_out, out; double w, w0; } MFace;

struct Motion {
    const BodyPack *pk;
    MotionConfig cfg;
    int nb, ns, nc;
    MRig rig;
    MIk ik;
    MSpring sp;
    MSpIn in[2];
    int in_cur, sp_started, ik_ready;

    int nset;
    MSet sets[MSET_MAX];
    int idle, period, t_into, t_s2l, t_l2e, t_e2i, t_mouth;
    double exit_time;

    uint8_t *in_scope, *dyn, *own_blink, *plant, *is_spring;
    int *tab_off, *resume, *e2i_bn, ntab, *toechain, n_toechain;
    float *own, *kdep;
    double *toe, *low, *idle_q, *idle_l;

    int ntr, xf_new, phase, cur_set, release, hold_ticks, loop_ticks, qn;
    MTrack tr[MT_MAX], xf_out;
    MReq q[MQ_MAX];
    double cooldown;
    uint32_t rng;
    int int_plan, int_bn, int_g, int_exit, int_exit_bn;
    double int_phase, int_exit_ph;
    int16_t *xbn, *xph;

    int started, seam;
    double alpha;
    long long tick, dropped;

    float *fs, *outbuf, *out_prev, *out_cur;
    double *chan, *tmp, *tmp2, *tmp3, *tmp4;
    double *basis, *pose, *pbuf, *pbasis, *ppose, *qout;

    int head, chest, eye[4], n_mouth, *mouth_idx;
    uint8_t *is_mouth;
    double *eyeC;
    MFace face[2];
    float *boff, *mouth_val;
    int blink_clip, blink_n, blink_k, speaking, mouth_k;
    double blink_scale, eye_open_out, *mouth_last;
    int look_on, look_engaged, look_ready;
    double look_pt[3], look_yaw_applied, look_pitch_applied, look_w;
    MFollow lf[4], lw, lslow[4];
    MotionLimits lim;
    double Rrest[4][9];
    int lk[2], lk_k[2], lk_n[2];
    double lk_pos[2][3], lk_r[2][3], lk_lift[2], toe_pre[2][3], toe_shown[2][3], keep_s[2][3];
};

double ml_smooth(double x);
int ml_clip_last(const BodyPack *pk, int ci);
void ml_sample_f(const Motion *m, int ci, double frame, int loop, int last, float *chan);
double mt_weight(const MTrack *t);
int ml_plant_at(const Motion *m, int clip, double frame, int loop, int last, int foot);
int ml_blending(const Motion *m);
void mq_mul(double *o, const double *a, const double *b);
void mq_normalize(double *q);

static inline int ml_wrap_frame(int i, int loop, int last)
{
    if (loop) { int per = last + 1; return ((i % per) + per) % per; }
    return i < 0 ? 0 : i > last ? last : i;
}

static inline int ml_setting_str(const BodyPack *pk, const char *key, char *buf, size_t cap)
{
    size_t len = 0;
    const char *v = body_setting(pk, key, &len);
    buf[0] = 0;
    if (!v) return 0;
    if (len >= 2 && v[0] == '"') { v++; len -= 2; }
    if (len >= cap) len = cap - 1;
    memcpy(buf, v, len); buf[len] = 0;
    return 1;
}

int ml_init(Motion *m, char *err, size_t errlen);
void ml_free(Motion *m);
void ml_layers(Motion *m, double *chan, int first);
void ml_interrupt_layers(Motion *m);

#endif
