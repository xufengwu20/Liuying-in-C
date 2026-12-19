/* motion_internal.h: double-precision rig, spring, and IK internals (row-major 3x3 / 4x4). */
#ifndef MOTION_INTERNAL_H
#define MOTION_INTERNAL_H

#include "rmath.h"
#include <stdint.h>
#ifdef _MSC_VER
#include <intrin.h>
#endif

static inline int ctz64(uint64_t x)
{
#if defined(_MSC_VER)
    unsigned long idx = 0;
    _BitScanForward64(&idx, x);
    return (int)idx;
#elif defined(__GNUC__) || defined(__clang__)
    return __builtin_ctzll(x);
#else
    int n = 0;
    while (x && !(x & 1ull)) { x >>= 1; n++; }
    return n;
#endif
}

#define MSP_MAXW 4
#define MSP_NBIN 64
#define MIK_GRID_MAX 40

static inline void v3sub(double *o, const double *a, const double *b) { o[0] = a[0] - b[0]; o[1] = a[1] - b[1]; o[2] = a[2] - b[2]; }
static inline double q4_dot(const double *a, const double *b) { return ((a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]) + a[3] * b[3]; }
static inline void m4_pos(double *o, const double *m) { o[0] = m[3]; o[1] = m[7]; o[2] = m[11]; }
static inline void m4_rot3(double *R, const double *m)
{
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[i * 3 + j] = m[i * 4 + j];
}
static inline void aabb_add(double box[6], const double p[3])
{
    for (int i = 0; i < 3; i++) {
        if (p[i] < box[i]) box[i] = p[i];
        if (p[i] > box[3 + i]) box[3 + i] = p[i];
    }
}
static inline void ein3(double *o, const double *m, int rs, const double *v)
{
    double r[3];
    for (int i = 0; i < 3; i++) r[i] = (m[i * rs] * v[0] + m[i * rs + 2] * v[2]) + m[i * rs + 1] * v[1];
    o[0] = r[0]; o[1] = r[1]; o[2] = r[2];
}
static inline void mm3s(double *c, int cs, const double *a, int as, const double *b, int bs)
{
    double r[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r[i * 3 + j] = fma(a[i * as + 2], b[2 * bs + j], fma(a[i * as + 1], b[bs + j], a[i * as] * b[j]));
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) c[i * cs + j] = r[i * 3 + j];
}
static inline void mm3(double *c, const double *a, const double *b) { mm3s(c, 3, a, 3, b, 3); }
static inline void mm4(double *c, const double *a, const double *b)
{
    double r[16];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r[i * 4 + j] = fma(a[i * 4 + 3], b[12 + j], fma(a[i * 4 + 2], b[8 + j],
                               fma(a[i * 4 + 1], b[4 + j], a[i * 4] * b[j])));
    for (int i = 0; i < 16; i++) c[i] = r[i];
}
static inline void quat_to_m3(double *m, int rs, const double *q0)
{
    double n = sqrt(q4_dot(q0, q0));
    double d = n > 1e-12 ? n : 1e-12, w = q0[0] / d, x = q0[1] / d, y = q0[2] / d, z = q0[3] / d;
    m[0] = 1 - 2 * (y * y + z * z);      m[1] = 2 * (x * y - w * z);      m[2] = 2 * (x * z + w * y);
    m[rs] = 2 * (x * y + w * z);         m[rs + 1] = 1 - 2 * (x * x + z * z); m[rs + 2] = 2 * (y * z - w * x);
    m[2 * rs] = 2 * (x * z - w * y);     m[2 * rs + 1] = 2 * (y * z + w * x); m[2 * rs + 2] = 1 - 2 * (x * x + y * y);
}
static inline void compose4(double *m, const double *loc, const double *q, const double *s)
{
    quat_to_m3(m, 4, q);
    for (int i = 0; i < 3; i++) {
        m[i * 4 + 0] *= s[0]; m[i * 4 + 1] *= s[1]; m[i * 4 + 2] *= s[2]; m[i * 4 + 3] = loc[i];
    }
    m[12] = m[13] = m[14] = 0.0; m[15] = 1.0;
}

void m3_to_quat(double *q, const double *m);
void rotation_between(double *r, const double *a, const double *b);
int m3_inverse(double *o, const double *m);
void m4_inverse_affine(double *o, const double *m);

typedef struct MRig {
    int nb, *parent;
    uint8_t *connected;
    double *rel, *rest, *rest_inv, *blen;
} MRig;

int mrig_init(MRig *r, const BodyPack *pk);
void mrig_free(MRig *r);
void mrig_basis(const MRig *r, const double *chan, double *basis);
void mrig_fk(const MRig *r, const double *basis, double *pose);

static inline void mrig_basis_one(const MRig *r, int b, const double *chan, double *basis)
{
    const double *c = chan + 10 * b;
    double loc[3] = {r->connected[b] ? 0.0 : c[0], r->connected[b] ? 0.0 : c[1], r->connected[b] ? 0.0 : c[2]};
    compose4(basis + 16 * b, loc, c + 3, c + 7);
}
static inline void mrig_fk_one(const MRig *r, int b, const double *basis, double *pose)
{
    double m[16];
    mm4(m, r->rel + 16 * b, basis + 16 * b);
    int p = r->parent[b];
    if (p >= 0) mm4(pose + 16 * b, pose + 16 * p, m);
    else memcpy(pose + 16 * b, m, sizeof m);
}

typedef struct MSpIn { double *anim, *ca, *cb, *force, *rot; } MSpIn;

typedef struct MSpring {
    const BodyPack *pk;
    const MRig *rig;
    int P, N, C, K, Q, nb, sub, iters;
    double side_step, max_step, down[3];
    int *par, *ref, *pbone, *att;
    uint8_t *ptail;
    double *keep, *pull, *maxlen, *grav, *bendk;
    int nlev, *lev_off, *lev, nbend, *bend, *pairs, npin, *pin;
    int *sbone, *end_off, *ends, *kid_off, *kids, *bone_row;
    double *kid_off3;
    int *cbone;
    double *cla, *clb, *taper;
    int *sh, *k_off, *A_off, *A_col, *prow;
    double *A_w, *soff, *lever;
    int nw, ncl, *cl_off, *cl_p, *clc_off, *clc_c, *clq;
    double *clc_max;
    uint64_t *clmask;
    int *ge_off, *ge_p;
    double *ge_con, *ge_cap;
    uint8_t *ge_side;
    int nrow, *rows, *rc_off, *rc_c, *rcq;
    double *rc_max;
    uint64_t *rcmask;
    int *re_off, *re_k;
    double *re_con, *re_cap;
    double *creach, bin_o[3], bin_w[3];
    uint64_t *bins;
    double *x, *xp, *rest_len, *pair_len;
    double *a, *ca, *cb, *v, *vt, *da, *corr, *move, *segbox, *acc, *spos, *ps;
    uint8_t *rowon, *phit, *khit;
} MSpring;

int msp_init(MSpring *s, const BodyPack *pk, const MRig *rig);
void msp_free(MSpring *s);
int msp_in_alloc(const MSpring *s, MSpIn *in);
void msp_in_free(MSpIn *in);
void msp_inputs(const MSpring *s, const double *pose, MSpIn *in);
void msp_reset(MSpring *s, const MSpIn *in, int preroll);
void msp_frame(MSpring *s, const MSpIn *f0, const MSpIn *f1);
void msp_bake(const MSpring *s, const double *basis, double *pose, const double *x, double *q_out);

typedef struct MIkGrid {
    double lo[3], h;
    int dim[3], ncell, *start, *pt, *pc;
    double *gp;
    uint64_t *col;
} MIkGrid;

typedef struct MIk {
    const BodyPack *pk;
    const MRig *rig;
    int nb, K, arm[2][3], leg[2][3], toe[2], pelvis, neck, nth;
    double keep_margin, pair_near, pair_far;
    double plant_speed, plant_height, halflife, step_time, step_lift[2], up[3], fps;
    int n_torso, n_skirt, n_hand[2], np, h0[2];
    double *co, *nrm, *w;
    int *idx;
    uint8_t *dep, *in_arm;
    int skirt_dep, n_dbone, *dbone, n_dbone_arm, *dbone_arm, sub_off[13], *sub;
    double *deform, *P, *N, *pp, *X, *S;
    int nP, *near;
    MIkGrid grid;
    double *c0, *b0, *p0;
    uint64_t *gnear, *gtmp;
    int *hgrp, ngrp, *goff, gside[3], *gbone;
    double *gsph;
    uint8_t *gfar;
} MIk;

int mik_init(MIk *ik, const BodyPack *pk, const MRig *rig);
void mik_free(MIk *ik);
int mik_live(MIk *ik, double vs, double vh);
void ik_pose(const MIk *ik, const double *chan, double *basis, double *pose);
void ik_hold_feet(MIk *ik, double *chan, double *basis, double *pose, const double *target);
void ik_planted(const MIk *ik, const double *toe, int F, const double *lo, uint8_t *flags);
void ik_surface(MIk *ik, const double *pose);
double ik_hand_distance(MIk *ik, const double *pose, int side, double *n, double *x);
void ik_keep_need(MIk *ik, double *chan, double *basis, double *pose, int sides, int pair, const double base[2],
                  double tot[2][3], double d0[2]);
void ik_keep_apply(MIk *ik, double *chan, double *basis, double *pose, int sides, const double mv[2][3]);

static inline double keep_share(double margin, double d0, double base)
{
    double raw = margin - d0 > 0.0 ? margin - d0 : 0.0;
    return raw > 1e-9 ? r_clampd((raw - base) / raw, 0.0, 1.0) : 0.0;
}

#endif
