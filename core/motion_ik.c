/* motion_ik.c: two-bone arm/leg IK, foot plant detection, and hand keep-out surface solver. */
#include "motion_internal.h"

#include <stdio.h>

#define ALLOC(p, n) do { (p) = calloc((size_t)(n) > 0 ? (size_t)(n) : 1, sizeof *(p)); if (!(p)) return -1; } while (0)

static int msettings_index(const BodyPack *pk, const char *key, const char *name)
{
    size_t len = 0, nl = strlen(name);
    const char *v = body_setting(pk, key, &len);
    if (!v) return -1;
    const char *e = v + len, *p = v;
    for (int idx = 0; p < e; ) {
        if (*p == '"') {
            const char *q = p + 1;
            while (q < e && *q != '"') q++;
            if ((size_t)(q - p - 1) == nl && memcmp(p + 1, name, nl) == 0) return idx;
            idx++; p = q + 1;
        } else {
            p++;
        }
    }
    return -1;
}

static void two_bone_ik(const double *s, const double *e, const double *w, const double *wt,
                        const double *pole, double *elbow, double *wt_out)
{
    double es[3], we[3], dv[3], u[3], pv[3], perp[3], cur[3];
    v3sub(es, e, s); v3sub(we, w, e); v3sub(dv, wt, s);
    double a = v3d_len(es), b = v3d_len(we), d0 = v3d_len(dv), dd = fmax(d0, 1e-9);
    for (int i = 0; i < 3; i++) u[i] = dv[i] / dd;
    double d = r_clampd(d0, fabs(a - b) + 1e-4, a + b - 1e-4);
    double wt2[3];
    for (int i = 0; i < 3; i++) wt2[i] = s[i] + u[i] * d;
    double x = ((a * a - b * b) + d * d) / (2.0 * d), h = sqrt(fmax(a * a - x * x, 0.0));
    v3sub(pv, pole, s);
    double pu = v3d_dot(pv, u), cu = v3d_dot(es, u);
    for (int i = 0; i < 3; i++) { perp[i] = pv[i] - pu * u[i]; cur[i] = es[i] - cu * u[i]; }
    if (!(v3d_len(perp) > 1e-6)) memcpy(perp, cur, sizeof perp);
    double pn = fmax(v3d_len(perp), 1e-9);
    for (int i = 0; i < 3; i++) elbow[i] = (s[i] + u[i] * x) + (perp[i] / pn) * h;
    memcpy(wt_out, wt2, sizeof wt2);
}

static int bone(const BodyPack *pk, const char *side, const char *name)
{
    char buf[96];
    snprintf(buf, sizeof buf, side ? "Bip001 %s %s" : "Bip001 %s%s", side ? side : "", name);
    return body_find_bone(pk, buf);
}

int mik_init(MIk *ik, const BodyPack *pk, const MRig *rig)
{
    memset(ik, 0, sizeof *ik);
    ik->pk = pk; ik->rig = rig;
    int nb = ik->nb = rig->nb, K = ik->K = (int)pk->max_infl;
    static const char *sides[2] = {"L", "R"}, *armn[3] = {"UpperArm", "Forearm", "Hand"}, *legn[3] = {"Thigh", "Calf", "Foot"};
    for (int s = 0; s < 2; s++) {
        for (int j = 0; j < 3; j++) {
            ik->arm[s][j] = bone(pk, sides[s], armn[j]);
            ik->leg[s][j] = bone(pk, sides[s], legn[j]);
            if (ik->arm[s][j] < 0 || ik->leg[s][j] < 0) return -1;
        }
        ik->toe[s] = bone(pk, sides[s], "Toe0");
        if (ik->toe[s] < 0) ik->toe[s] = ik->leg[s][2];
    }
    ik->pelvis = bone(pk, NULL, "Pelvis");
    ik->neck = bone(pk, NULL, "Neck");
    if (ik->pelvis < 0 || ik->neck < 0) return -1;

    double nth = rsetting_num(pk, "motion_ik.NTH", NULL, -1, 3);
    if (!(nth >= 1 && nth <= 8)) return -1;
    ik->nth = (int)nth;
    ik->keep_margin = rsetting_num(pk, "motion_ik.KEEP_MARGIN", NULL, -1, 0.001);
    ik->pair_near = rsetting_num(pk, "motion_ik.KEEP_PAIR_NEAR", NULL, -1, 0.15);
    ik->pair_far = rsetting_num(pk, "motion_ik.KEEP_PAIR_FAR", NULL, -1, 0.25);
    ik->plant_speed = rsetting_num(pk, "motion_ik.PLANT_SPEED", NULL, -1, 0.15);
    ik->plant_height = rsetting_num(pk, "motion_ik.PLANT_HEIGHT", NULL, -1, 0.015);
    ik->halflife = rsetting_num(pk, "motion_ik.HALFLIFE", NULL, -1, 0.10);
    ik->step_time = rsetting_num(pk, "motion_ik.STEP_TIME", NULL, -1, 0.35);
    for (int i = 0; i < 2; i++) ik->step_lift[i] = rsetting_num(pk, "motion_ik.STEP_LIFT", NULL, i, i ? 0.25 : 0.025);
    for (int i = 0; i < 3; i++) ik->up[i] = rsetting_num(pk, "motion_ik.UP", NULL, i, i == 1 ? 1.0 : 0.0);
    ik->fps = rsetting_num(pk, "motion_bend.FPS", NULL, -1, 60);
    if (!(ik->step_time >= 0 && ik->step_time <= 10) || !(ik->fps >= 0 && ik->fps <= 1000)) return -1;

    ALLOC(ik->in_arm, nb); ALLOC(ik->sub, 12 * nb);
    uint8_t *mk;
    ALLOC(mk, nb);
    int n = 0;
    for (int c = 0; c < 12; c++) {
        int root = c < 6 ? ik->arm[c / 3][c % 3] : ik->leg[(c - 6) / 3][c % 3];
        memset(mk, 0, (size_t)nb);
        mk[root] = 1; ik->sub_off[c] = n;
        for (int b = root; b < nb; b++) {
            if (b != root && !(rig->parent[b] >= 0 && mk[rig->parent[b]])) continue;
            mk[b] = 1; ik->sub[n++] = b;
            if (c == 0 || c == 3) ik->in_arm[b] = 1;
        }
    }
    ik->sub_off[12] = n;
    free(mk);
    for (int c = 0; c < 12; c++)
        for (int k = ik->sub_off[c] + 1; k < ik->sub_off[c + 1]; k++)
            if (rig->parent[ik->sub[k]] >= ik->sub[k]) return -1;

    const BodyArray *ap = body_find_array(pk, "point_part"), *af = body_find_array(pk, "point_facing");
    const BodyArray *an = body_find_array(pk, "point_normal");
    if (!ap || !af || !an || ap->dtype != BODY_ARRAY_U8 || af->dtype != BODY_ARRAY_U8 || an->dtype != BODY_ARRAY_F32 ||
        ap->shape[0] != pk->n_points || af->shape[0] != pk->n_points || an->shape[0] != pk->n_points) return -1;
    const uint8_t *part = pk->array_data + ap->offset, *face = pk->array_data + af->offset;
    const float *pnrm = (const float *)(pk->array_data + an->offset);
    static const char *pnames[4] = {"torso", "skirt", "hand_L", "hand_R"};
    int pid[4];
    for (int g = 0; g < 4; g++) if ((pid[g] = msettings_index(pk, "dynamics.part_names", pnames[g])) < 0) return -1;

    int NP = (int)pk->n_points, cnt[4] = {0};
    for (int i = 0; i < NP; i++)
        for (int g = 0; g < 4; g++)
            if (part[i] == pid[g] && (g >= 2 || face[i])) cnt[g]++;
    ik->n_torso = cnt[0]; ik->n_skirt = cnt[1];
    ik->n_hand[0] = cnt[2]; ik->n_hand[1] = cnt[3];
    ik->h0[0] = cnt[0] + cnt[1]; ik->h0[1] = ik->h0[0] + cnt[2]; ik->np = ik->h0[1] + cnt[3];
    if (!cnt[2] || !cnt[3]) return -1;

    int np = ik->np;
    ALLOC(ik->co, 3 * np); ALLOC(ik->nrm, 3 * np); ALLOC(ik->w, K * np); ALLOC(ik->idx, K * np); ALLOC(ik->dep, np);
    for (int g = 0, k = 0; g < 4; g++)
        for (int i = 0; i < NP; i++) {
            if (part[i] != pid[g] || (g < 2 && !face[i])) continue;
            for (int c = 0; c < 3; c++) { ik->co[3 * k + c] = pk->pt_pos[3 * i + c]; ik->nrm[3 * k + c] = pnrm[3 * i + c]; }
            for (int j = 0; j < K; j++) {
                uint16_t b = pk->pt_bone[K * i + j];
                ik->idx[K * k + j] = b == BODY_NO_BONE ? -1 : (int)b;
                ik->w[K * k + j] = pk->pt_wgt[K * i + j];
                if (b != BODY_NO_BONE && (int)b < nb && ik->in_arm[b]) ik->dep[k] = 1;
            }
            if (g == 1 && ik->dep[k]) ik->skirt_dep = 1;
            k++;
        }

    uint8_t *used;
    ALLOC(used, nb);
    for (int i = 0; i < K * np; i++) {
        if (ik->idx[i] >= nb) { free(used); return -1; }
        if (ik->idx[i] >= 0) used[ik->idx[i]] = 1;
    }
    for (int b = 0; b < nb; b++) { ik->n_dbone += used[b]; ik->n_dbone_arm += used[b] && ik->in_arm[b]; }
    ALLOC(ik->dbone, ik->n_dbone); ALLOC(ik->dbone_arm, ik->n_dbone_arm);
    for (int b = 0, i = 0, j = 0; b < nb; b++)
        if (used[b]) { ik->dbone[i++] = b; if (ik->in_arm[b]) ik->dbone_arm[j++] = b; }
    free(used);

    int ns = ik->n_torso + ik->n_skirt, nh = ik->n_hand[0] > ik->n_hand[1] ? ik->n_hand[0] : ik->n_hand[1];
    ALLOC(ik->deform, 16 * nb); ALLOC(ik->P, 3 * ns); ALLOC(ik->N, 3 * ns); ALLOC(ik->pp, ns);
    ALLOC(ik->X, 3 * nh); ALLOC(ik->S, nh); ALLOC(ik->near, nh);
    ALLOC(ik->grid.start, MIK_GRID_MAX * MIK_GRID_MAX * MIK_GRID_MAX + 1);
    ALLOC(ik->grid.pt, ns); ALLOC(ik->grid.gp, 4 * (size_t)ns);
    ALLOC(ik->grid.col, MIK_GRID_MAX * MIK_GRID_MAX); ALLOC(ik->grid.pc, ns);
    ALLOC(ik->c0, 10 * nb); ALLOC(ik->b0, 16 * nb); ALLOC(ik->p0, 16 * nb);
    return 0;
}

void mik_free(MIk *ik)
{
    void *ps[] = {ik->in_arm, ik->sub, ik->co, ik->nrm, ik->w, ik->idx, ik->dep, ik->dbone, ik->dbone_arm,
                  ik->deform, ik->P, ik->N, ik->pp, ik->X, ik->S, ik->near, ik->grid.start, ik->grid.pt,
                  ik->grid.gp, ik->grid.col, ik->grid.pc, ik->c0, ik->b0, ik->p0, ik->gnear,
                  ik->gtmp, ik->hgrp, ik->goff, ik->gbone, ik->gsph, ik->gfar};
    for (size_t i = 0; i < sizeof ps / sizeof ps[0]; i++) free(ps[i]);
    memset(ik, 0, sizeof *ik);
}

static void move_pt(MIk *ik, int d, int i)
{
    int K = ik->K;
    memmove(ik->co + 3 * d, ik->co + 3 * i, sizeof(double) * 3);
    memmove(ik->nrm + 3 * d, ik->nrm + 3 * i, sizeof(double) * 3);
    memmove(ik->w + K * d, ik->w + K * i, sizeof(double) * K);
    memmove(ik->idx + K * d, ik->idx + K * i, sizeof(int) * K);
    ik->dep[d] = ik->dep[i];
}

static int thin_range(MIk *ik, int a, int b, int dst, double v)
{
    int n = b - a, kept = 0;
    if (n <= 0) return 0;
    if (!(v > 0.0)) { for (int i = a; i < b; i++, kept++) move_pt(ik, dst + kept, i); return kept; }
    int cap = 1;
    while (cap < 2 * n) cap <<= 1;
    uint64_t *tab = malloc(sizeof(uint64_t) * cap);
    if (!tab) return -1;
    for (int i = 0; i < cap; i++) tab[i] = UINT64_MAX;
    for (int i = a; i < b; i++) {
        uint64_t key = 0;
        for (int c = 0; c < 3; c++) {
            long long q = (long long)floor(ik->co[3 * i + c] / v) + (1 << 20);
            key = (key << 21) | ((uint64_t)q & 0x1FFFFF);
        }
        int slot = (int)((key * 0x9E3779B97F4A7C15ull) >> 40) & (cap - 1), fresh = 0;
        for (;;) {
            if (tab[slot] == UINT64_MAX) { tab[slot] = key; fresh = 1; break; }
            if (tab[slot] == key) break;
            slot = (slot + 1) & (cap - 1);
        }
        if (fresh) move_pt(ik, dst + kept++, i);
    }
    free(tab);
    return kept;
}

static int hand_groups(MIk *ik)
{
    int K = ik->K, nb = ik->nb, np = ik->np;
    int *map = malloc(sizeof(int) * (nb > 0 ? nb : 1)), *mark = malloc(sizeof(int) * (nb > 0 ? nb : 1));
    ik->hgrp = malloc(sizeof(int) * (np > 0 ? np : 1));
    if (!map || !mark || !ik->hgrp) { free(map); free(mark); return -1; }
    for (int i = 0; i < np; i++) ik->hgrp[i] = -1;
    int G = 0;
    for (int s = 0; s < 2; s++) {
        ik->gside[s] = G;
        for (int b = 0; b < nb; b++) map[b] = -1;
        for (int j = 0; j < ik->n_hand[s]; j++) {
            int i = ik->h0[s] + j, best = -1, ok = 1;
            const int *I = ik->idx + K * i;
            const double *W = ik->w + K * i;
            double total = 0.0;
            for (int k = 0; k < K; k++) {
                if (I[k] < 0) continue;
                ok &= W[k] >= 0.0;
                total += W[k];
                if (best < 0 || W[k] > W[best]) best = k;
            }
            if (!ok || !(total > 1e-4) || best < 0) continue;
            if (map[I[best]] < 0) map[I[best]] = G++;
            ik->hgrp[i] = map[I[best]];
        }
    }
    ik->gside[2] = ik->ngrp = G;
    int ne = 0;
    for (int g = 0; g < G; g++) {
        memset(mark, 0, sizeof(int) * (size_t)nb);
        for (int i = 0; i < np; i++)
            if (ik->hgrp[i] == g)
                for (int k = 0; k < K; k++)
                    if (ik->idx[K * i + k] >= 0 && !mark[ik->idx[K * i + k]]) { mark[ik->idx[K * i + k]] = 1; ne++; }
    }
    ik->goff = malloc(sizeof(int) * (G + 1));
    ik->gbone = malloc(sizeof(int) * (ne > 0 ? ne : 1));
    ik->gsph = malloc(sizeof(double) * 4 * (ne > 0 ? ne : 1));
    ik->gfar = malloc((size_t)(G > 0 ? G : 1));
    if (!ik->goff || !ik->gbone || !ik->gsph || !ik->gfar) { free(map); free(mark); return -1; }
    int e = 0;
    for (int g = 0; g < G; g++) {
        ik->goff[g] = e;
        memset(mark, 0, sizeof(int) * (size_t)nb);
        for (int i = 0; i < np; i++)
            if (ik->hgrp[i] == g)
                for (int k = 0; k < K; k++) {
                    int b = ik->idx[K * i + k];
                    if (b < 0 || mark[b]) continue;
                    mark[b] = 1;
                    double box[6] = {1e300, 1e300, 1e300, -1e300, -1e300, -1e300}, r2 = 0.0;
                    for (int pass = 0; pass < 2; pass++)
                        for (int i2 = 0; i2 < np; i2++) {
                            if (ik->hgrp[i2] != g) continue;
                            int uses = 0;
                            for (int k2 = 0; k2 < K; k2++) uses |= (ik->idx[K * i2 + k2] == b);
                            if (!uses) continue;
                            const double *p = ik->co + 3 * i2;
                            if (pass == 0) {
                                aabb_add(box, p);
                            } else {
                                double d2 = 0.0;
                                for (int c = 0; c < 3; c++) { double d = p[c] - 0.5 * (box[c] + box[3 + c]); d2 += d * d; }
                                if (d2 > r2) r2 = d2;
                            }
                        }
                    ik->gbone[e] = b;
                    for (int c = 0; c < 3; c++) ik->gsph[4 * e + c] = 0.5 * (box[c] + box[3 + c]);
                    ik->gsph[4 * e + 3] = sqrt(r2) * (1.0 + 1e-9) + 1e-9;
                    e++;
                }
    }
    ik->goff[G] = e;
    free(map); free(mark);
    return 0;
}

int mik_live(MIk *ik, double vs, double vh)
{
    int s0 = ik->n_torso, h0 = s0 + ik->n_skirt, h1 = ik->h0[1], end = ik->np;
    int nt = thin_range(ik, 0, s0, 0, vs);
    int ns = nt < 0 ? -1 : thin_range(ik, s0, h0, nt, vs);
    int nl = ns < 0 ? -1 : thin_range(ik, h0, h1, nt + ns, vh);
    int nr = nl < 0 ? -1 : thin_range(ik, h1, end, nt + ns + nl, vh);
    if (nr < 0) return -1;
    ik->n_torso = nt; ik->n_skirt = ns; ik->n_hand[0] = nl; ik->n_hand[1] = nr;
    ik->h0[0] = nt + ns; ik->h0[1] = nt + ns + nl; ik->np = nt + ns + nl + nr;
    ik->skirt_dep = 0;
    for (int k = nt; k < nt + ns; k++) ik->skirt_dep |= ik->dep[k];
    size_t nc = (size_t)MIK_GRID_MAX * MIK_GRID_MAX;
    ik->gnear = calloc(nc, sizeof(uint64_t));
    ik->gtmp = calloc(nc, sizeof(uint64_t));
    if (!ik->gnear || !ik->gtmp) return -1;
    return hand_groups(ik) ? -1 : ik->np;
}

void ik_pose(const MIk *ik, const double *chan, double *basis, double *pose)
{
    mrig_basis(ik->rig, chan, basis);
    mrig_fk(ik->rig, basis, pose);
}

static void fk_slot(const MIk *ik, int slot, const double *chan, double *basis, double *pose)
{
    mrig_basis_one(ik->rig, ik->sub[ik->sub_off[slot]], chan, basis);
    for (int k = ik->sub_off[slot]; k < ik->sub_off[slot + 1]; k++)
        mrig_fk_one(ik->rig, ik->sub[k], basis, pose);
}

static void set_rot(const MIk *ik, double *chan, const double *pose, int b, const double *R)
{
    const MRig *r = ik->rig;
    int p = r->parent[b];
    double A[9], B[9], AB[9], L[9], q[4];
    static const double I3[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            A[i * 3 + j] = r->rel[16 * b + j * 4 + i];
            B[i * 3 + j] = p >= 0 ? pose[16 * p + j * 4 + i] : I3[j * 3 + i];
        }
    mm3(AB, A, B); mm3(L, AB, R); m3_to_quat(q, L);
    double *cq = chan + 10 * b + 3;
    double d = q4_dot(q, cq);
    for (int i = 0; i < 4; i++) cq[i] = d < 0.0 ? -q[i] : q[i];
}

static int slot_of(const MIk *ik, int b)
{
    for (int c = 0; c < 12; c++) if (ik->sub[ik->sub_off[c]] == b) return c;
    return -1;
}

static void ik_two_bone(MIk *ik, double *chan, double *basis, double *pose, const int *bones,
                        const double *dW, const double *dE)
{
    int U = bones[0], M = bones[1], E = bones[2];
    int sU = slot_of(ik, U), sM = slot_of(ik, M), sE = slot_of(ik, E);
    double s[3], m[3], e[3], wt[3], pole[3], m2[3], e2[3], end[9], Ru[9], Rb[9], R[9], a[3], b[3];
    m4_pos(s, pose + 16 * U); m4_pos(m, pose + 16 * M); m4_pos(e, pose + 16 * E);
    for (int i = 0; i < 3; i++) { wt[i] = e[i] + dW[i]; pole[i] = m[i] + (dE ? dE[i] : 0.0); }
    two_bone_ik(s, m, e, wt, pole, m2, e2);
    m4_rot3(end, pose + 16 * E);
    v3sub(a, m, s); v3sub(b, m2, s); rotation_between(Rb, a, b);
    m4_rot3(Ru, pose + 16 * U); mm3(R, Rb, Ru); set_rot(ik, chan, pose, U, R); fk_slot(ik, sU, chan, basis, pose);
    double m1[3], e1[3];
    m4_pos(m1, pose + 16 * M); m4_pos(e1, pose + 16 * E);
    v3sub(a, e1, m1); v3sub(b, e2, m1); rotation_between(Rb, a, b);
    m4_rot3(Ru, pose + 16 * M); mm3(R, Rb, Ru); set_rot(ik, chan, pose, M, R); fk_slot(ik, sM, chan, basis, pose);
    set_rot(ik, chan, pose, E, end); fk_slot(ik, sE, chan, basis, pose);
}

void ik_hold_feet(MIk *ik, double *chan, double *basis, double *pose, const double *target)
{
    for (int j = 0; j < 2; j++) {
        double t[3], d[3];
        m4_pos(t, pose + 16 * ik->toe[j]); v3sub(d, target + 3 * j, t);
        if (fmax(fabs(d[0]), fmax(fabs(d[1]), fabs(d[2]))) >= 1e-6)
            ik_two_bone(ik, chan, basis, pose, ik->leg[j], d, d);
    }
}

void ik_planted(const MIk *ik, const double *toe, int F, const double *lo, uint8_t *flags)
{
    double low = lo ? *lo : 0.0;
    if (!lo) for (int f = 0; f < F; f++) if (f == 0 || toe[3 * f + 1] < low) low = toe[3 * f + 1];
    for (int f = 0; f < F; f++) {
        double v = 0.0;
        if (F > 1) { int g = f == 0 ? 1 : f; double d[3]; v3sub(d, toe + 3 * g, toe + 3 * (g - 1)); v = v3d_len(d) * ik->fps; }
        flags[f] = (uint8_t)((v < ik->plant_speed) && (toe[3 * f + 1] <= low + ik->plant_height));
    }
}

static void deform_bones(MIk *ik, const double *pose, const int *bones, int n)
{
    for (int k = 0; k < n; k++) { int b = bones[k]; mm4(ik->deform + 16 * b, pose + 16 * b, ik->rig->rest_inv + 16 * b); }
}

static void skin_pt(const MIk *ik, int i, double *out, double *nout)
{
    int K = ik->K;
    const int *I = ik->idx + K * i;
    const double *W = ik->w + K * i, *co = ik->co + 3 * i, *nr = ik->nrm + 3 * i;
    double o[3] = {0}, n[3] = {0}, total = 0.0, r[3];
    for (int k = 0; k < K; k++) total += I[k] >= 0 ? W[k] : 0.0;
    for (int k = 0; k < K; k++) {
        if (I[k] < 0) continue;
        const double *D = ik->deform + 16 * I[k];
        ein3(r, D, 4, co);
        for (int c = 0; c < 3; c++) o[c] += W[k] * (r[c] + D[c * 4 + 3]);
        if (nout) { ein3(r, D, 4, nr); for (int c = 0; c < 3; c++) n[c] += W[k] * r[c]; }
    }
    int bad = total <= 1e-4;
    for (int c = 0; c < 3; c++) out[c] = bad ? co[c] : o[c] / total;
    if (nout) {
        if (bad) memcpy(n, nr, sizeof n);
        double nn = fmax(v3d_len(n), 1e-12);
        for (int c = 0; c < 3; c++) nout[c] = n[c] / nn;
    }
}

static inline int grid_idx(const MIkGrid *g, int a, double x)
{
    int v = (int)floor((x - g->lo[a]) / g->h);
    return v < 0 ? 0 : v >= g->dim[a] ? g->dim[a] - 1 : v;
}

static void grid_build(MIk *ik)
{
    MIkGrid *g = &ik->grid;
    int n = ik->nP;
    double box[6] = {1e300, 1e300, 1e300, -1e300, -1e300, -1e300};
    for (int j = 0; j < n; j++) aabb_add(box, ik->P + 3 * j);
    if (n == 0) memset(box, 0, sizeof box);
    double h = 0.03, ext = 0.0;
    for (int c = 0; c < 3; c++) if (box[3 + c] - box[c] > ext) ext = box[3 + c] - box[c];
    if (ext / h > MIK_GRID_MAX - 1) h = ext / (MIK_GRID_MAX - 1);
    if (!(h > 0.0)) h = 0.03;
    g->h = h; g->ncell = 1;
    for (int c = 0; c < 3; c++) {
        g->lo[c] = box[c];
        int d = (int)floor((box[3 + c] - box[c]) / h) + 1;
        g->dim[c] = d < 1 ? 1 : d > MIK_GRID_MAX ? MIK_GRID_MAX : d;
        g->ncell *= g->dim[c];
    }
    int ncol = g->dim[0] * g->dim[1];
    memset(g->start, 0, sizeof(int) * (g->ncell + 1));
    memset(g->col, 0, sizeof(uint64_t) * (size_t)ncol);
    for (int j = 0; j < n; j++) {
        int ci[3];
        for (int c = 0; c < 3; c++) ci[c] = grid_idx(g, c, ik->P[3 * j + c]);
        int cell = (ci[0] * g->dim[1] + ci[1]) * g->dim[2] + ci[2];
        g->pc[j] = cell; g->start[cell]++;
        g->col[ci[0] * g->dim[1] + ci[1]] |= 1ull << ci[2];
    }
    for (int k = 1; k < g->ncell; k++) g->start[k] += g->start[k - 1];
    g->start[g->ncell] = n;
    for (int j = n - 1; j >= 0; j--) g->pt[--g->start[g->pc[j]]] = j;
    for (int t = 0; t < n; t++) {
        int j = g->pt[t];
        double *e = g->gp + 4 * (size_t)t;
        e[0] = ik->P[3 * j]; e[1] = ik->P[3 * j + 1]; e[2] = ik->P[3 * j + 2]; e[3] = ik->pp[j];
    }
    int D0 = g->dim[0], D1 = g->dim[1];
    uint64_t keep = g->dim[2] >= 64 ? ~0ull : (1ull << g->dim[2]) - 1;
    uint64_t *a = ik->gnear, *b = ik->gtmp;
    for (int cc = 0; cc < ncol; cc++) {
        uint64_t m = g->col[cc], d = m;
        for (int s = 1; s <= 4; s++) d |= m << s | m >> s;
        a[cc] = d & keep;
    }
    for (int i = 0; i < D0; i++)
        for (int j = 0; j < D1; j++) {
            uint64_t d = 0;
            for (int jj = j - 4 < 0 ? 0 : j - 4; jj <= j + 4 && jj < D1; jj++) d |= a[i * D1 + jj];
            b[i * D1 + j] = d;
        }
    for (int i = 0; i < D0; i++)
        for (int j = 0; j < D1; j++) {
            uint64_t d = 0;
            for (int ii = i - 4 < 0 ? 0 : i - 4; ii <= i + 4 && ii < D0; ii++) d |= b[ii * D1 + j];
            a[i * D1 + j] = d;
        }
}

void ik_surface(MIk *ik, const double *pose)
{
    deform_bones(ik, pose, ik->dbone, ik->n_dbone);
    double a[3], b[3], ba[3];
    m4_pos(a, pose + 16 * ik->pelvis); m4_pos(b, pose + 16 * ik->neck); v3sub(ba, b, a);
    double den = fmax(v3d_dot(ba, ba), 1e-12);
    int n = 0;
    for (int i = 0; i < ik->n_torso; i++, n++) skin_pt(ik, i, ik->P + 3 * n, ik->N + 3 * n);
    for (int i = ik->n_torso; i < ik->n_torso + ik->n_skirt; i++) {
        double x[3], nn[3], xa[3], d[3];
        skin_pt(ik, i, x, nn); v3sub(xa, x, a);
        double t = r_clampd(fma(xa[2], ba[2], fma(xa[0], ba[0], xa[1] * ba[1])) / den, 0.0, 1.0);
        for (int c = 0; c < 3; c++) d[c] = x[c] - (a[c] + t * ba[c]);
        if (!(v3d_dot(d, nn) > 0.0)) continue;
        memcpy(ik->P + 3 * n, x, sizeof x); memcpy(ik->N + 3 * n, nn, sizeof nn); n++;
    }
    ik->nP = n;
    for (int j = 0; j < n; j++) ik->pp[j] = v3d_dot(ik->P + 3 * j, ik->P + 3 * j);
    grid_build(ik);
}

static void surface_update(MIk *ik, const double *pose)
{
    if (ik->skirt_dep) { ik_surface(ik, pose); return; }
    deform_bones(ik, pose, ik->dbone_arm, ik->n_dbone_arm);
    int moved = 0;
    for (int j = 0; j < ik->n_torso; j++)
        if (ik->dep[j]) {
            skin_pt(ik, j, ik->P + 3 * j, ik->N + 3 * j);
            ik->pp[j] = v3d_dot(ik->P + 3 * j, ik->P + 3 * j);
            moved = 1;
        }
    if (moved) grid_build(ik);
}

static inline double nn_f(const MIk *ik, const double *q, int j)
{
    const double *p = ik->P + 3 * j;
    return ik->pp[j] - 2.0 * fma(q[2], p[2], fma(q[1], p[1], q[0] * p[0]));
}

static inline double gp_f(const MIkGrid *g, const double *q, int t)
{
    const double *e = g->gp + 4 * (size_t)t;
    return e[3] - 2.0 * fma(q[2], e[2], fma(q[1], e[1], q[0] * e[0]));
}

static int nearest_grid(MIk *ik, const double *q, int seed)
{
    const MIkGrid *g = &ik->grid;
    if (ik->nP == 0) return -1;
    double qq = v3d_dot(q, q);
    int c[3];
    for (int a = 0; a < 3; a++) c[a] = grid_idx(g, a, q[a]);
    if (!(ik->gnear[c[0] * g->dim[1] + c[1]] >> c[2] & 1)) return -1;
    int bi = -1;
    double bf = 0.0;
    if (seed >= 0 && seed < ik->nP) { bi = seed; bf = nn_f(ik, q, seed); }

    double dd[3][MIK_GRID_MAX];
    for (int r = 0; r <= 4; r++) {
        for (int a = 0; a < 3; a++)
            for (int side = 0; side < (r ? 2 : 1); side++) {
                int v = side ? c[a] + r : c[a] - r;
                if (v < 0 || v >= g->dim[a]) continue;
                double lo = g->lo[a] + v * g->h, hi = lo + g->h;
                double d = q[a] < lo ? lo - q[a] : q[a] > hi ? q[a] - hi : 0.0;
                dd[a][v] = d * d;
            }
        int lo0 = c[0] - r < 0 ? 0 : c[0] - r, hi0 = c[0] + r >= g->dim[0] ? g->dim[0] - 1 : c[0] + r;
        int lo1 = c[1] - r < 0 ? 0 : c[1] - r, hi1 = c[1] + r >= g->dim[1] ? g->dim[1] - 1 : c[1] + r;
        int lo2 = c[2] - r < 0 ? 0 : c[2] - r, hi2 = c[2] + r >= g->dim[2] ? g->dim[2] - 1 : c[2] + r;
        uint64_t edge_m = ((1ull << (hi2 - lo2 + 1)) - 1) << lo2, face_m = 0;
        if (c[2] - r >= 0) face_m |= 1ull << (c[2] - r);
        if (c[2] + r < g->dim[2]) face_m |= 1ull << (c[2] + r);
        for (int i = lo0; i <= hi0; i++)
            for (int j = lo1; j <= hi1; j++) {
                int edge = abs(i - c[0]) == r || abs(j - c[1]) == r;
                uint64_t m = g->col[i * g->dim[1] + j] & (edge ? edge_m : face_m);
                while (m) {
                    int k = ctz64(m); m &= m - 1;
                    int cell = (i * g->dim[1] + j) * g->dim[2] + k;
                    if (bi >= 0 && ((dd[0][i] + dd[1][j] + dd[2][k]) - qq) - 1e-9 > bf) continue;
                    for (int t = g->start[cell]; t < g->start[cell + 1]; t++) {
                        int s = g->pt[t];
                        double f = gp_f(g, q, t);
                        if (bi < 0 || f < bf || (f == bf && s < bi)) { bf = f; bi = s; }
                    }
                }
            }
        double lb = 1e300;
        int faces = 0;
        for (int a = 0; a < 3; a++) {
            if (c[a] - r > 0) { double d = q[a] - (g->lo[a] + (c[a] - r) * g->h); if (d < lb) lb = d; faces = 1; }
            if (c[a] + r < g->dim[a] - 1) { double d = (g->lo[a] + (c[a] + r + 1) * g->h) - q[a]; if (d < lb) lb = d; faces = 1; }
        }
        if (!faces || (bi >= 0 && (fmax(lb, 0.0) * fmax(lb, 0.0) - qq) - 1e-9 > bf)) break;
    }
    return bi;
}

static void hand_far_groups(MIk *ik, int side)
{
    const MIkGrid *g = &ik->grid;
    for (int gi = ik->gside[side]; gi < ik->gside[side + 1]; gi++) {
        double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
        for (int e = ik->goff[gi]; e < ik->goff[gi + 1]; e++) {
            const double *D = ik->deform + 16 * ik->gbone[e], *sp = ik->gsph + 4 * e;
            double M[3][3], lam = 0.0;
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++) M[a][b] = D[a] * D[b] + D[4 + a] * D[4 + b] + D[8 + a] * D[8 + b];
            for (int a = 0; a < 3; a++) {
                double row = fabs(M[a][0]) + fabs(M[a][1]) + fabs(M[a][2]);
                if (row > lam) lam = row;
            }
            double R = sp[3] * sqrt(lam) * (1.0 + 1e-9);
            for (int a = 0; a < 3; a++) {
                double y = D[4 * a] * sp[0] + D[4 * a + 1] * sp[1] + D[4 * a + 2] * sp[2] + D[4 * a + 3];
                if (y - R < lo[a]) lo[a] = y - R;
                if (y + R > hi[a]) hi[a] = y + R;
            }
        }
        int far = 1, clo[3], chi[3];
        for (int a = 0; a < 3 && far; a++) {
            double v0 = floor((lo[a] - 1e-6 - g->lo[a]) / g->h), v1 = floor((hi[a] + 1e-6 - g->lo[a]) / g->h);
            if (!(v0 == v0) || !(v1 == v1) || isinf(v0) || isinf(v1)) { far = 0; break; }
            clo[a] = (int)(v0 < 0 ? 0 : v0 > g->dim[a] - 1 ? g->dim[a] - 1 : v0);
            chi[a] = (int)(v1 < 0 ? 0 : v1 > g->dim[a] - 1 ? g->dim[a] - 1 : v1);
        }
        if (far) {
            uint64_t km = clo[2] > chi[2] ? 0 : ((1ull << (chi[2] - clo[2] + 1)) - 1) << clo[2];
            for (int i = clo[0]; far && i <= chi[0]; i++)
                for (int j = clo[1]; far && j <= chi[1]; j++)
                    if (ik->gnear[i * g->dim[1] + j] & km) far = 0;
        }
        ik->gfar[gi] = (uint8_t)far;
    }
}

static double hand_dist(MIk *ik, int side, double *n_out, double *x_out)
{
    int h0 = ik->h0[side], nh = ik->n_hand[side], nth = ik->nth < nh ? ik->nth : nh;
    if (nth > 8) nth = 8;
    if (ik->nP == 0 || nth < 1) {
        if (n_out) n_out[0] = n_out[1] = n_out[2] = 0.0;
        if (x_out) skin_pt(ik, h0, x_out, NULL);
        return 0.0;
    }
    int grouped = ik->hgrp && ik->ngrp > 0;
    if (grouped) hand_far_groups(ik, side);
    int best[8], nb = 0;
    for (int j = 0; j < nh; j++) {
        double *x = ik->X + 3 * j, d[3], s = 1e9;
        int gi = grouped ? ik->hgrp[h0 + j] : -1;
        if (gi >= 0 && ik->gfar[gi]) {
            ik->near[j] = -1;
        } else {
            skin_pt(ik, h0 + j, x, NULL);
            int i = nearest_grid(ik, x, j > 0 ? ik->near[j - 1] : -1);
            ik->near[j] = i;
            if (i >= 0) { v3sub(d, x, ik->P + 3 * i); s = v3d_dot(d, ik->N + 3 * i); }
        }
        ik->S[j] = s;
        if (nb < nth || s < ik->S[best[nb - 1]]) {
            int p = nb < nth ? nb++ : nth - 1;
            while (p > 0 && ik->S[best[p - 1]] > s) { best[p] = best[p - 1]; p--; }
            best[p] = j;
        }
    }
    int k = best[nth - 1];
    if (n_out) {
        if (ik->near[k] >= 0) memcpy(n_out, ik->N + 3 * ik->near[k], sizeof(double) * 3);
        else n_out[0] = n_out[1] = n_out[2] = 0.0;
    }
    if (x_out) skin_pt(ik, h0 + k, x_out, NULL);
    return ik->S[k];
}

double ik_hand_distance(MIk *ik, const double *pose, int side, double *n, double *x)
{
    (void)pose;
    return hand_dist(ik, side, n, x);
}

static void common_move(const double *n, const double *c, int k, double *m)
{
    m[0] = m[1] = m[2] = 0.0;
    int any = 0, nc = 0;
    for (int i = 0; i < k; i++) any |= (c[i] > 0.0);
    if (!any) return;
    double cand[3][3];
    for (int i = 0; i < k; i++)
        if (c[i] > 0.0) { for (int j = 0; j < 3; j++) cand[nc][j] = c[i] * n[3 * i + j]; nc++; }
    if (k == 2) {
        double kk = v3d_dot(n, n + 3);
        if (fabs(kk) < 0.999) {
            double b = (c[1] - kk * c[0]) / (1.0 - kk * kk), a = c[0] - kk * b;
            for (int j = 0; j < 3; j++) cand[nc][j] = a * n[j] + b * n[3 + j];
            nc++;
        }
    }
    int best = -1, worst = 0;
    double bn = 0.0, wn = -1.0;
    for (int t = 0; t < nc; t++) {
        double nm = v3d_len(cand[t]);
        if (nm > wn) { wn = nm; worst = t; }
        int ok = 1;
        for (int i = 0; i < k; i++) {
            const double *r = n + 3 * i;
            ok &= fma(r[2], cand[t][2], fma(r[0], cand[t][0], r[1] * cand[t][1])) >= c[i] - 1e-6;
        }
        if (ok && (best < 0 || nm < bn)) { bn = nm; best = t; }
    }
    memcpy(m, cand[best >= 0 ? best : worst], sizeof(double) * 3);
}

static void arms_copy(MIk *ik, double *chan, double *basis, double *pose, int save)
{
    for (int s = 0; s < 2; s++) {
        for (int k = ik->sub_off[3 * s]; k < ik->sub_off[3 * s + 1]; k++) {
            int b = ik->sub[k];
            memcpy(save ? ik->p0 + 16 * b : pose + 16 * b, save ? pose + 16 * b : ik->p0 + 16 * b, sizeof(double) * 16);
        }
        for (int j = 0; j < 3; j++) {
            int b = ik->arm[s][j];
            memcpy(save ? ik->c0 + 10 * b : chan + 10 * b, save ? chan + 10 * b : ik->c0 + 10 * b, sizeof(double) * 10);
            memcpy(save ? ik->b0 + 16 * b : basis + 16 * b, save ? basis + 16 * b : ik->b0 + 16 * b, sizeof(double) * 16);
        }
    }
}

static void keep_solve(MIk *ik, double *chan, double *basis, double *pose, int sides, const double tot[2][3])
{
    arms_copy(ik, chan, basis, pose, 0);
    for (int s = 0; s < 2; s++) {
        if (!(sides >> s & 1)) continue;
        if (fmax(fabs(tot[s][0]), fmax(fabs(tot[s][1]), fabs(tot[s][2]))) > 0.0)
            ik_two_bone(ik, chan, basis, pose, ik->arm[s], tot[s], tot[s]);
    }
}

void ik_keep_need(MIk *ik, double *chan, double *basis, double *pose, int sides, int pair, const double base[2],
                  double tot[2][3], double d0_out[2])
{
    sides &= 3;
    memset(tot, 0, sizeof(double) * 6);
    double margin = ik->keep_margin, dist[2] = {0}, d0[2] = {0}, nrm[2][3], pairw = 0.0;
    if (pair && sides == 3) {
        double hl[3], hr[3], d[3];
        m4_pos(hl, pose + 16 * ik->arm[0][2]); m4_pos(hr, pose + 16 * ik->arm[1][2]); v3sub(d, hl, hr);
        double x = r_clampd((ik->pair_far - v3d_len(d)) / (ik->pair_far - ik->pair_near), 0.0, 1.0);
        pairw = (x * x) * (3.0 - 2.0 * x);
    }
    arms_copy(ik, chan, basis, pose, 1);
    ik_surface(ik, pose);
    for (int r = 0; r < 8; r++) {
        if (r > 0) surface_update(ik, pose);
        for (int s = 0; s < 2; s++) if (sides >> s & 1) dist[s] = hand_dist(ik, s, nrm[s], NULL);
        if (r == 0) {
            memcpy(d0, dist, sizeof dist);
            if (base) {
                int none = 1;
                for (int s = 0; s < 2; s++) if (sides >> s & 1) none &= (keep_share(margin, dist[s], base[s]) == 0.0);
                if (none) break;
            }
        }
        double mv[2][3] = {{0}, {0}};
        for (int s = 0; s < 2; s++)
            if (sides >> s & 1) {
                double g = fmax(margin - dist[s], 0.0);
                for (int c = 0; c < 3; c++) mv[s][c] = nrm[s][c] * g;
            }
        if (pairw > 0.0) {
            double n2[6], c2[2] = {margin - dist[0], margin - dist[1]}, m[3];
            memcpy(n2, nrm[0], sizeof(double) * 3); memcpy(n2 + 3, nrm[1], sizeof(double) * 3);
            common_move(n2, c2, 2, m);
            for (int s = 0; s < 2; s++)
                for (int c = 0; c < 3; c++) mv[s][c] = pairw * m[c] + (1.0 - pairw) * mv[s][c];
        }
        double mx = 0.0;
        for (int s = 0; s < 2; s++)
            if (sides >> s & 1)
                for (int c = 0; c < 3; c++) mx = fmax(mx, fabs(mv[s][c]));
        if (mx < 1e-4) break;
        for (int s = 0; s < 2; s++)
            if (sides >> s & 1)
                for (int c = 0; c < 3; c++) tot[s][c] += mv[s][c];
        keep_solve(ik, chan, basis, pose, sides, tot);
    }
    arms_copy(ik, chan, basis, pose, 0);
    if (d0_out) memcpy(d0_out, d0, sizeof d0);
}

void ik_keep_apply(MIk *ik, double *chan, double *basis, double *pose, int sides, const double mv[2][3])
{
    arms_copy(ik, chan, basis, pose, 1);
    keep_solve(ik, chan, basis, pose, sides & 3, mv);
}
