/* motion_spring.c: secondary dynamics (hair, skirt, ribbons, sleeves, wings) with exact broad phase. */
#include "motion_internal.h"

#define ALLOC(p, n) do { (p) = calloc((size_t)(n) > 0 ? (size_t)(n) : 1, sizeof *(p)); if (!(p)) return -1; } while (0)

void m3_to_quat(double *q, const double *m)
{
    double t = (m[0] + m[4]) + m[8], s;
    if (t > 0.0) {
        s = sqrt(t + 1.0 > 1e-12 ? t + 1.0 : 1e-12) * 2.0;
        q[0] = 0.25 * s; q[1] = (m[7] - m[5]) / s; q[2] = (m[2] - m[6]) / s; q[3] = (m[3] - m[1]) / s;
    } else if (m[0] >= m[4] && m[0] >= m[8]) {
        double u = ((1.0 + m[0]) - m[4]) - m[8];
        s = sqrt(u > 1e-12 ? u : 1e-12) * 2.0;
        q[0] = (m[7] - m[5]) / s; q[1] = 0.25 * s; q[2] = (m[1] + m[3]) / s; q[3] = (m[2] + m[6]) / s;
    } else if (m[4] >= m[8]) {
        double u = ((1.0 + m[4]) - m[0]) - m[8];
        s = sqrt(u > 1e-12 ? u : 1e-12) * 2.0;
        q[0] = (m[2] - m[6]) / s; q[1] = (m[1] + m[3]) / s; q[2] = 0.25 * s; q[3] = (m[5] + m[7]) / s;
    } else {
        double u = ((1.0 + m[8]) - m[0]) - m[4];
        s = sqrt(u > 1e-12 ? u : 1e-12) * 2.0;
        q[0] = (m[3] - m[1]) / s; q[1] = (m[2] + m[6]) / s; q[2] = (m[5] + m[7]) / s; q[3] = 0.25 * s;
    }
    double n = sqrt(q4_dot(q, q));
    double d = n > 1e-12 ? n : 1e-12;
    for (int i = 0; i < 4; i++) q[i] /= d;
    if (q[0] < 0.0) for (int i = 0; i < 4; i++) q[i] = -q[i];
}

void rotation_between(double *r, const double *a0, const double *b0)
{
    double na = fmax(v3d_len(a0), 1e-12), nb = fmax(v3d_len(b0), 1e-12), a[3], b[3], v[3], vx[9], vv[9];
    for (int i = 0; i < 3; i++) { a[i] = a0[i] / na; b[i] = b0[i] / nb; }
    v3d_cross(v, a, b);
    double c = v3d_dot(a, b), k = 1.0 / (1.0 + c > 1e-9 ? 1.0 + c : 1e-9);
    vx[0] = 0.0; vx[1] = -v[2]; vx[2] = v[1];
    vx[3] = v[2]; vx[4] = 0.0; vx[5] = -v[0];
    vx[6] = -v[1]; vx[7] = v[0]; vx[8] = 0.0;
    mm3(vv, vx, vx);
    for (int i = 0; i < 9; i++) r[i] = ((i % 4 == 0 ? 1.0 : 0.0) + vx[i]) + vv[i] * k;
}

int m3_inverse(double *o, const double *m)
{
    double a[9], inv[9];
    int piv[3] = {0, 1, 2};
    memcpy(a, m, sizeof a);
    for (int c = 0; c < 3; c++) {
        int p = c;
        for (int r = c + 1; r < 3; r++)
            if (fabs(a[r * 3 + c]) > fabs(a[p * 3 + c])) p = r;
        if (a[p * 3 + c] == 0.0) return -1;
        if (p != c) {
            for (int j = 0; j < 3; j++) { double t = a[c * 3 + j]; a[c * 3 + j] = a[p * 3 + j]; a[p * 3 + j] = t; }
            int t = piv[c]; piv[c] = piv[p]; piv[p] = t;
        }
        for (int r = c + 1; r < 3; r++) {
            double f = a[r * 3 + c] / a[c * 3 + c];
            a[r * 3 + c] = f;
            for (int j = c + 1; j < 3; j++) a[r * 3 + j] -= f * a[c * 3 + j];
        }
    }
    for (int col = 0; col < 3; col++) {
        double y[3];
        for (int r = 0; r < 3; r++) {
            double s = (piv[r] == col);
            for (int j = 0; j < r; j++) s -= a[r * 3 + j] * y[j];
            y[r] = s;
        }
        for (int r = 2; r >= 0; r--) {
            double s = y[r];
            for (int j = r + 1; j < 3; j++) s -= a[r * 3 + j] * y[j];
            y[r] = s / a[r * 3 + r];
        }
        for (int r = 0; r < 3; r++) inv[r * 3 + col] = y[r];
    }
    memcpy(o, inv, sizeof inv);
    return 0;
}

void m4_inverse_affine(double *o, const double *m)
{
    double r[9], ri[9];
    m4_rot3(r, m);
    if (m3_inverse(ri, r) != 0) memset(ri, 0, sizeof ri);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) o[i * 4 + j] = ri[i * 3 + j];
        o[i * 4 + 3] = -((ri[i * 3] * m[3] + ri[i * 3 + 1] * m[7]) + ri[i * 3 + 2] * m[11]);
    }
    o[12] = o[13] = o[14] = 0.0; o[15] = 1.0;
}

int mrig_init(MRig *r, const BodyPack *pk)
{
    memset(r, 0, sizeof *r);
    int nb = r->nb = (int)pk->n_bones;
    ALLOC(r->parent, nb); ALLOC(r->connected, nb);
    ALLOC(r->rel, 16 * nb); ALLOC(r->rest, 16 * nb); ALLOC(r->rest_inv, 16 * nb); ALLOC(r->blen, nb);
    for (int b = 0; b < nb; b++) {
        const BodyBone *bb = &pk->bones[b];
        r->parent[b] = bb->parent;
        r->connected[b] = (bb->flags & BODY_BONE_CONNECTED) != 0;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                r->rel[b * 16 + i * 4 + j] = (double)bb->rel[j * 4 + i];
                r->rest[b * 16 + i * 4 + j] = (double)bb->rest[j * 4 + i];
            }
        m4_inverse_affine(r->rest_inv + b * 16, r->rest + b * 16);
        double d[3] = {(double)bb->tail[0] - bb->head[0], (double)bb->tail[1] - bb->head[1], (double)bb->tail[2] - bb->head[2]};
        r->blen[b] = v3d_len(d);
    }
    return 0;
}

void mrig_free(MRig *r)
{
    free(r->parent); free(r->connected); free(r->rel); free(r->rest); free(r->rest_inv); free(r->blen);
    memset(r, 0, sizeof *r);
}

void mrig_basis(const MRig *r, const double *chan, double *basis)
{
    for (int b = 0; b < r->nb; b++) mrig_basis_one(r, b, chan, basis);
}

void mrig_fk(const MRig *r, const double *basis, double *pose)
{
    for (int b = 0; b < r->nb; b++) mrig_fk_one(r, b, basis, pose);
}

static const void *arr(const BodyPack *pk, const char *name, uint32_t dtype, uint64_t want, int *ok)
{
    const BodyArray *a = body_find_array(pk, name);
    if (!a || a->dtype != dtype) { *ok = 0; return NULL; }
    uint64_t n = 1;
    for (uint32_t d = 0; d < a->ndim; d++) n *= a->shape[d];
    if (want && n != want) { *ok = 0; return NULL; }
    return pk->array_data + a->offset;
}

static uint32_t arr_dim(const BodyPack *pk, const char *name, int d)
{
    const BodyArray *a = body_find_array(pk, name);
    return a && (uint32_t)d < a->ndim ? a->shape[d] : 0;
}

static void bit_set(uint64_t *m, int c) { m[c >> 6] |= 1ull << (c & 63); }

static int idx_ok(const int32_t *v, int n, int lo, int hi)
{
    for (int i = 0; i < n; i++) if (v[i] < lo || v[i] >= hi) return 0;
    return 1;
}

static void build_col_masks(int ng, int C, int nw, const int *off, const int *col, const double *cmax,
                            uint64_t *mask, int *q, double *creach)
{
    for (int i = 0; i < ng * C; i++) q[i] = -1;
    for (int g = 0; g < ng; g++)
        for (int j = off[g]; j < off[g + 1]; j++) {
            int c = col[j];
            bit_set(mask + nw * g, c); q[g * C + c] = j;
            if (cmax[j] > creach[c]) creach[c] = cmax[j];
        }
}

int msp_init(MSpring *s, const BodyPack *pk, const MRig *rig)
{
    memset(s, 0, sizeof *s);
    s->pk = pk; s->rig = rig; s->nb = (int)pk->n_bones;
    int ok = 1;
    int P = s->P = (int)arr_dim(pk, "particle_parent", 0);
    int N = s->N = (int)arr_dim(pk, "spring_bone", 0);
    int C = s->C = (int)arr_dim(pk, "collider_r", 0);
    int K = s->K = (int)arr_dim(pk, "surface_bone_row", 0);
    int Q = s->Q = (int)arr_dim(pk, "particle_pairs", 0);
    if (P <= 0 || N <= 0 || C <= 0 || C > 64 * MSP_MAXW || K < 0 || Q < 0) return -1;

    double sub = rsetting_num(pk, "springs.PARAMS", "substeps", -1, 2);
    double iters = rsetting_num(pk, "springs.PARAMS", "iterations", -1, 2);
    if (!(sub >= 1 && sub <= 16) || !(iters >= 0 && iters <= 16)) return -1;
    s->sub = (int)sub; s->iters = (int)iters;
    s->side_step = rsetting_num(pk, "springs.PARAMS", "root_side_step", -1, 0.07);
    s->max_step = rsetting_num(pk, "springs.PARAMS", "max_step", -1, 0.0);

    const int32_t *par = arr(pk, "particle_parent", 1, P, &ok);
    const int32_t *pbone = arr(pk, "particle_bone", 1, P, &ok);
    const uint8_t *ptail = arr(pk, "particle_is_tail", 2, P, &ok);
    const int32_t *att = arr(pk, "particle_attach_bone", 1, P, &ok);
    const int32_t *depth = arr(pk, "particle_depth", 1, P, &ok);
    const int32_t *ref = arr(pk, "particle_ref", 1, P, &ok);
    const float *damp = arr(pk, "particle_damping", 0, P, &ok);
    const float *pull = arr(pk, "particle_pull", 0, P, &ok);
    const float *bend = arr(pk, "particle_bend_damping", 0, P, &ok);
    const float *maxlen = arr(pk, "particle_maxlen", 0, P, &ok);
    const float *grav = arr(pk, "particle_gravity", 0, P, &ok);
    const int32_t *pairs = arr(pk, "particle_pairs", 1, (uint64_t)Q * 2, &ok);
    const int32_t *sbone = arr(pk, "spring_bone", 1, N, &ok);
    const int32_t *hp = arr(pk, "spring_head_particle", 1, N, &ok);
    const int32_t *tp = arr(pk, "spring_tail_particle", 1, N, &ok);
    const int32_t *eo = arr(pk, "spring_ends_offset", 1, (uint64_t)N + 1, &ok);
    const int32_t *cls_bone = arr(pk, "collider_bone", 1, C, &ok);
    const float *cla = arr(pk, "collider_a", 0, (uint64_t)C * 3, &ok);
    const float *clb = arr(pk, "collider_b", 0, (uint64_t)C * 3, &ok);
    const float *taper = arr(pk, "collider_taper", 0, C, &ok);
    const float *contact = arr(pk, "contact", 0, (uint64_t)P * C, &ok);
    const float *ccap = arr(pk, "contact_cap", 0, (uint64_t)P * C, &ok);
    const uint8_t *cside = arr(pk, "contact_side", 2, (uint64_t)P * C, &ok);
    const int32_t *sh = arr(pk, "surface_head_particle", 1, N, &ok);
    const float *sA = arr(pk, "surface_A", 0, (uint64_t)N * P, &ok);
    const float *sAbin = arr(pk, "surface_Abin", 0, (uint64_t)N * P, &ok);
    const int32_t *kb = K ? arr(pk, "surface_bone_row", 1, K, &ok) : NULL;
    const float *soff = K ? arr(pk, "surface_offset", 0, (uint64_t)K * 3, &ok) : NULL;
    const float *lever = K ? arr(pk, "surface_lever", 0, K, &ok) : NULL;
    const float *scon = K ? arr(pk, "surface_contact", 0, (uint64_t)K * C, &ok) : NULL;
    const float *scap = K ? arr(pk, "surface_cap", 0, (uint64_t)K * C, &ok) : NULL;
    const int32_t *sbones = arr(pk, "surface_bones", 1, N, &ok);
    const float *down = arr(pk, "body_down", 0, 3, &ok);
    if (!ok || eo[0] != 0) return -1;
    for (int r = 0; r < N; r++) if (eo[r + 1] < eo[r]) return -1;
    const int32_t *ends = arr(pk, "spring_ends", 1, (uint64_t)eo[N], &ok);
    if (!ok) return -1;
    if (!idx_ok(pbone, P, 0, s->nb) || !idx_ok(att, P, 0, s->nb) || !idx_ok(ref, P, 0, P) ||
        !idx_ok(pairs, 2 * Q, 0, P) || !idx_ok(sbone, N, 0, s->nb) || !idx_ok(hp, N, 0, P) ||
        !idx_ok(ends, eo[N], 0, P) || !idx_ok(cls_bone, C, 0, s->nb)) return -1;
    for (int p = 0; p < P; p++)
        if (par[p] < -1 || par[p] >= p || depth[p] != (par[p] < 0 ? 0 : depth[par[p]] + 1)) return -1;
    for (int r = 0; r < N; r++) if (pk->bones[sbone[r]].parent < 0) return -1;
    for (int i = 0; i < 3; i++) s->down[i] = (double)down[i];

    ALLOC(s->par, P); ALLOC(s->ref, P); ALLOC(s->pbone, P); ALLOC(s->att, P); ALLOC(s->ptail, P);
    ALLOC(s->keep, P); ALLOC(s->pull, P); ALLOC(s->maxlen, P); ALLOC(s->grav, P); ALLOC(s->bendk, P);
    int maxd = 0;
    for (int p = 0; p < P; p++) {
        s->par[p] = par[p]; s->ref[p] = ref[p]; s->pbone[p] = pbone[p]; s->att[p] = att[p]; s->ptail[p] = ptail[p];
        s->keep[p] = 1.0 - (double)damp[p]; s->pull[p] = (double)pull[p];
        s->maxlen[p] = (double)maxlen[p]; s->grav[p] = (double)grav[p]; s->bendk[p] = 1.0 - (double)bend[p];
        if (depth[p] > maxd) maxd = depth[p];
    }
    s->nlev = maxd;
    ALLOC(s->lev_off, maxd + 1); ALLOC(s->lev, P); ALLOC(s->pin, P); ALLOC(s->bend, P);
    int n = 0;
    for (int d = 1; d <= maxd; d++) {
        s->lev_off[d - 1] = n;
        for (int p = 0; p < P; p++) if (depth[p] == d) s->lev[n++] = p;
    }
    s->lev_off[maxd] = n;
    for (int p = 0; p < P; p++) {
        if (par[p] < 0) s->pin[s->npin++] = p;
        else if ((double)bend[p] > 0.0) s->bend[s->nbend++] = p;
    }
    ALLOC(s->pairs, 2 * Q);
    for (int i = 0; i < 2 * Q; i++) s->pairs[i] = pairs[i];

    ALLOC(s->sbone, N); ALLOC(s->end_off, N + 1); ALLOC(s->ends, eo[N]);
    ALLOC(s->kid_off, N + 1); ALLOC(s->kids, N); ALLOC(s->bone_row, s->nb); ALLOC(s->kid_off3, 3 * (N + eo[N]));
    for (int b = 0; b < s->nb; b++) s->bone_row[b] = -1;
    for (int r = 0; r < N; r++) {
        s->sbone[r] = sbone[r];
        if (s->bone_row[sbone[r]] >= 0 || sbones[r] != sbone[r] || sh[r] != hp[r]) return -1;
        s->bone_row[sbone[r]] = r;
    }
    for (int r = 0; r <= N; r++) s->end_off[r] = eo[r];
    for (int i = 0; i < eo[N]; i++) s->ends[i] = ends[i];
    n = 0;
    for (int r = 0; r < N; r++) {
        s->kid_off[r] = n;
        for (int c = 0; c < N; c++)
            if (pk->bones[sbone[c]].parent == sbone[r]) s->kids[n++] = sbone[c];
        int nk = n - s->kid_off[r], ne = eo[r + 1] - eo[r];
        if (nk ? nk != ne : (ne != 1 || ends[eo[r]] != tp[r])) return -1;
        for (int j = 0; j < nk; j++)
            if (ends[eo[r] + j] != hp[s->bone_row[s->kids[s->kid_off[r] + j]]]) return -1;
    }
    s->kid_off[N] = n;
    for (int r = 0; r < N; r++) {
        int b = sbone[r], k0 = s->kid_off[r], nk = s->kid_off[r + 1] - k0;
        double *o = s->kid_off3 + 3 * (size_t)eo[r];
        if (!nk) { o[0] = 0.0; o[1] = rig->blen[b]; o[2] = 0.0; }
        else for (int j = 0; j < nk; j++) {
            const double *rel = rig->rel + 16 * (size_t)s->kids[k0 + j];
            o[3 * j] = rel[3]; o[3 * j + 1] = rel[7]; o[3 * j + 2] = rel[11];
        }
    }

    ALLOC(s->cbone, C); ALLOC(s->cla, 3 * C); ALLOC(s->clb, 3 * C); ALLOC(s->taper, C);
    for (int c = 0; c < C; c++) {
        s->cbone[c] = cls_bone[c]; s->taper[c] = (double)taper[c];
        for (int i = 0; i < 3; i++) { s->cla[3 * c + i] = (double)cla[3 * c + i]; s->clb[3 * c + i] = (double)clb[3 * c + i]; }
    }
    int npc = 0;
    uint8_t *has;
    ALLOC(has, P);
    for (int p = 0; p < P; p++)
        for (int c = 0; c < C; c++)
            if (contact[p * C + c] > 0) {
                if (par[p] < 0) { free(has); return -1; }
                npc++; has[p] = 1;
            }

    int nA = 0;
    for (int i = 0; i < N * P; i++) nA += (sA[i] != 0.0f);
    ALLOC(s->sh, N); ALLOC(s->k_off, N + 1); ALLOC(s->A_off, N + 1); ALLOC(s->A_col, nA);
    ALLOC(s->A_w, nA); ALLOC(s->prow, P); ALLOC(s->soff, 3 * K); ALLOC(s->lever, K);
    for (int p = 0; p < P; p++) s->prow[p] = -1;
    n = 0;
    for (int r = 0; r < N; r++) {
        s->sh[r] = sh[r]; s->A_off[r] = n;
        for (int p = 0; p < P; p++) {
            if (sA[(size_t)r * P + p] != 0.0f) { s->A_col[n] = p; s->A_w[n++] = (double)sA[(size_t)r * P + p]; }
            if (sAbin[(size_t)r * P + p] != 0.0f) {
                if (sAbin[(size_t)r * P + p] != 1.0f || s->prow[p] >= 0) { free(has); return -1; }
                s->prow[p] = r;
            }
        }
    }
    s->A_off[N] = n;
    for (int k = 0; k < K; k++) {
        if (kb[k] < 0 || kb[k] >= N || (k && kb[k] < kb[k - 1])) { free(has); return -1; }
        for (int i = 0; i < 3; i++) s->soff[3 * k + i] = (double)soff[3 * k + i];
        s->lever[k] = (double)lever[k];
    }
    for (int r = 0, k = 0; r <= N; r++) { while (k < K && kb[k] < r) k++; s->k_off[r] = k; }
    int nsc = 0;
    for (int i = 0; i < K * C; i++) nsc += (scon[i] > 0);

    double *mx;
    ALLOC(mx, C);
    ALLOC(s->cl_off, s->npin + 1); ALLOC(s->cl_p, P); ALLOC(s->clc_off, s->npin + 1);
    ALLOC(s->clc_c, s->npin * C); ALLOC(s->clc_max, s->npin * C); ALLOC(s->ge_off, s->npin * C + 1);
    ALLOC(s->ge_p, npc); ALLOC(s->ge_con, npc); ALLOC(s->ge_cap, npc); ALLOC(s->ge_side, npc);
    int np = 0, nc = 0, ne = 0;
    for (int g = 0; g < s->npin; g++) {
        int root = s->pin[g], start = np;
        memset(mx, 0, sizeof(double) * C);
        for (int p = 0; p < P; p++)
            if (ref[p] == root && par[p] >= 0 && has[p]) {
                s->cl_p[np++] = p;
                for (int c = 0; c < C; c++)
                    if (contact[p * C + c] > 0) {
                        double bnd = (double)contact[p * C + c] + (s->taper[c] > 0 ? s->taper[c] : 0.0);
                        if (bnd > mx[c]) mx[c] = bnd;
                    }
            }
        if (np == start) continue;
        s->cl_off[s->ncl] = start; s->clc_off[s->ncl] = nc;
        for (int c = 0; c < C; c++)
            if (mx[c] > 0) {
                s->clc_c[nc] = c; s->clc_max[nc] = mx[c]; s->ge_off[nc] = ne;
                for (int j = start; j < np; j++) {
                    int p = s->cl_p[j];
                    if (contact[p * C + c] > 0) {
                        s->ge_p[ne] = p; s->ge_con[ne] = (double)contact[p * C + c];
                        s->ge_cap[ne] = (double)ccap[p * C + c]; s->ge_side[ne++] = cside[p * C + c];
                    }
                }
                nc++;
            }
        s->ncl++;
    }
    s->cl_off[s->ncl] = np; s->clc_off[s->ncl] = nc; s->ge_off[nc] = ne;
    free(has);
    if (ne != npc) { free(mx); return -1; }

    ALLOC(s->rc_off, N + 1); ALLOC(s->rc_c, N * C); ALLOC(s->rc_max, N * C); ALLOC(s->re_off, N * C + 1);
    ALLOC(s->re_k, nsc); ALLOC(s->re_con, nsc); ALLOC(s->re_cap, nsc);
    nc = ne = 0;
    for (int r = 0; r < N; r++) {
        s->rc_off[r] = nc;
        memset(mx, 0, sizeof(double) * C);
        for (int k = s->k_off[r]; k < s->k_off[r + 1]; k++)
            for (int c = 0; c < C; c++)
                if (scon[k * C + c] > 0) {
                    double bnd = (double)scon[k * C + c] + (s->taper[c] > 0 ? s->taper[c] : 0.0);
                    if (bnd > mx[c]) mx[c] = bnd;
                }
        for (int c = 0; c < C; c++)
            if (mx[c] > 0) {
                s->rc_c[nc] = c; s->rc_max[nc] = mx[c]; s->re_off[nc] = ne;
                for (int k = s->k_off[r]; k < s->k_off[r + 1]; k++)
                    if (scon[k * C + c] > 0) {
                        s->re_k[ne] = k; s->re_con[ne] = (double)scon[k * C + c]; s->re_cap[ne++] = (double)scap[k * C + c];
                    }
                nc++;
            }
    }
    s->rc_off[N] = nc; s->re_off[nc] = ne;
    free(mx);
    if (ne != nsc) return -1;

    int nw = s->nw = (C + 63) / 64;
    ALLOC(s->clmask, s->ncl * nw); ALLOC(s->clq, s->ncl * C); ALLOC(s->rcmask, N * nw); ALLOC(s->rcq, N * C);
    ALLOC(s->rows, N); ALLOC(s->creach, C); ALLOC(s->bins, 3 * MSP_NBIN * nw);
    build_col_masks(s->ncl, C, nw, s->clc_off, s->clc_c, s->clc_max, s->clmask, s->clq, s->creach);
    build_col_masks(N, C, nw, s->rc_off, s->rc_c, s->rc_max, s->rcmask, s->rcq, s->creach);
    for (int r = 0; r < N; r++) if (s->rc_off[r + 1] > s->rc_off[r]) s->rows[s->nrow++] = r;
    for (int c = 0; c < C; c++) s->creach[c] = s->creach[c] * (1.0 + 1e-9) + 1e-9;

    ALLOC(s->x, 3 * P); ALLOC(s->xp, 3 * P); ALLOC(s->rest_len, P); ALLOC(s->pair_len, Q);
    ALLOC(s->a, 3 * P); ALLOC(s->ca, 3 * C); ALLOC(s->cb, 3 * C); ALLOC(s->v, 3 * P); ALLOC(s->vt, 3 * P);
    ALLOC(s->da, 3 * P); ALLOC(s->corr, 3 * Q); ALLOC(s->move, 3 * N); ALLOC(s->segbox, 6 * C);
    ALLOC(s->acc, 3 * P); ALLOC(s->spos, 3 * K); ALLOC(s->ps, 3 * K);
    ALLOC(s->rowon, N); ALLOC(s->phit, P); ALLOC(s->khit, K);
    return 0;
}

void msp_free(MSpring *s)
{
    void *ptrs[] = {s->par, s->ref, s->pbone, s->att, s->ptail, s->keep, s->pull, s->maxlen, s->grav, s->bendk,
                    s->lev_off, s->lev, s->bend, s->pairs, s->pin, s->sbone, s->end_off, s->ends,
                    s->kid_off, s->kids, s->bone_row, s->kid_off3, s->cbone, s->cla, s->clb, s->taper, s->sh,
                    s->k_off, s->A_off, s->A_col, s->prow, s->A_w, s->soff, s->lever, s->cl_off,
                    s->cl_p, s->clc_off, s->clc_c, s->clq, s->clc_max, s->clmask, s->ge_off, s->ge_p, s->ge_con,
                    s->ge_cap, s->ge_side, s->rows, s->rc_off, s->rc_c, s->rcq, s->rc_max, s->rcmask, s->re_off,
                    s->re_k, s->re_con, s->re_cap, s->creach, s->bins, s->x, s->xp, s->rest_len, s->pair_len,
                    s->a, s->ca, s->cb, s->v, s->vt, s->da, s->corr, s->move, s->segbox, s->acc, s->spos,
                    s->ps, s->rowon, s->phit, s->khit};
    for (size_t i = 0; i < sizeof ptrs / sizeof ptrs[0]; i++) free(ptrs[i]);
    memset(s, 0, sizeof *s);
}

int msp_in_alloc(const MSpring *s, MSpIn *in)
{
    in->anim = calloc((size_t)(3 * s->P), sizeof(double));
    in->ca = calloc((size_t)(3 * s->C), sizeof(double));
    in->cb = calloc((size_t)(3 * s->C), sizeof(double));
    in->force = calloc((size_t)(3 * s->P), sizeof(double));
    in->rot = calloc((size_t)(9 * s->N), sizeof(double));
    return in->anim && in->ca && in->cb && in->force && in->rot ? 0 : -1;
}

void msp_in_free(MSpIn *in)
{
    free(in->anim); free(in->ca); free(in->cb); free(in->force); free(in->rot);
    memset(in, 0, sizeof *in);
}

void msp_inputs(const MSpring *s, const double *pose, MSpIn *in)
{
    const MRig *rig = s->rig;
    for (int p = 0; p < s->P; p++) {
        const double *m = pose + 16 * (size_t)s->pbone[p];
        double *o = in->anim + 3 * p;
        if (s->ptail[p]) {
            double bl = rig->blen[s->pbone[p]];
            o[0] = m[1] * bl + m[3]; o[1] = m[5] * bl + m[7]; o[2] = m[9] * bl + m[11];
        } else {
            m4_pos(o, m);
        }
    }
    for (int c = 0; c < s->C; c++) {
        const double *m = pose + 16 * (size_t)s->cbone[c];
        ein3(in->ca + 3 * c, m, 4, s->cla + 3 * c);
        ein3(in->cb + 3 * c, m, 4, s->clb + 3 * c);
        for (int i = 0; i < 3; i++) { in->ca[3 * c + i] += m[i * 4 + 3]; in->cb[3 * c + i] += m[i * 4 + 3]; }
    }
    const double dt = 1.0 / (60.0 * s->sub), *g = s->down;
    for (int p = 0; p < s->P; p++) {
        const double *m = pose + 16 * (size_t)s->att[p], *rs = rig->rest + 16 * (size_t)s->att[p];
        double rt[9], R[9], rf[3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) rt[i * 3 + j] = rs[j * 4 + i];
        mm3s(R, 3, m, 4, rt, 3);
        ein3(rf, R, 3, g);
        double h = fmax(v3d_dot(rf, g), 0.0), k = (s->grav[p] * dt) * dt;
        for (int i = 0; i < 3; i++) in->force[3 * p + i] = (g[i] - h * g[i]) * k;
    }
    for (int r = 0; r < s->N; r++) m4_rot3(in->rot + 9 * r, pose + 16 * (size_t)s->sbone[r]);
}

static void pin(MSpring *s)
{
    for (int i = 0; i < s->npin; i++) {
        int p = s->pin[i];
        s->x[3 * p] = s->a[3 * p]; s->x[3 * p + 1] = s->a[3 * p + 1]; s->x[3 * p + 2] = s->a[3 * p + 2];
    }
}

static inline int bin_of(const MSpring *s, int i, double v)
{
    double f = (v - s->bin_o[i]) / s->bin_w[i];
    return !(f > 0.0) ? 0 : f >= (double)MSP_NBIN ? MSP_NBIN - 1 : (int)f;
}

static void bins_build(MSpring *s)
{
    int C = s->C, nw = s->nw;
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (int c = 0; c < C; c++)
        for (int i = 0; i < 3; i++) {
            double l = s->segbox[6 * c + i] - s->creach[c], h = s->segbox[6 * c + 3 + i] + s->creach[c];
            if (l < lo[i]) lo[i] = l;
            if (h > hi[i]) hi[i] = h;
        }
    for (int i = 0; i < 3; i++) {
        double w = (hi[i] - lo[i]) / (double)MSP_NBIN;
        s->bin_o[i] = lo[i] == lo[i] && lo[i] < 1e300 ? lo[i] : 0.0;
        s->bin_w[i] = w > 1e-6 ? w : 1e-6;
    }
    memset(s->bins, 0, sizeof(uint64_t) * 3 * MSP_NBIN * (size_t)nw);
    for (int c = 0; c < C; c++)
        for (int i = 0; i < 3; i++) {
            int b0 = bin_of(s, i, s->segbox[6 * c + i] - s->creach[c]);
            int b1 = bin_of(s, i, s->segbox[6 * c + 3 + i] + s->creach[c]);
            if (b1 < b0) { b0 = 0; b1 = MSP_NBIN - 1; }
            for (int b = b0; b <= b1; b++) bit_set(s->bins + ((size_t)i * MSP_NBIN + b) * nw, c);
        }
}

static void bins_query(const MSpring *s, const double *box, const uint64_t *cand, uint64_t *out)
{
    int nw = s->nw;
    for (int w = 0; w < nw; w++) out[w] = cand[w];
    for (int i = 0; i < 3; i++) {
        uint64_t m[MSP_MAXW] = {0};
        int b0 = bin_of(s, i, box[i]), b1 = bin_of(s, i, box[3 + i]);
        if (b1 < b0) { b0 = 0; b1 = MSP_NBIN - 1; }
        for (int b = b0; b <= b1; b++) {
            const uint64_t *bm = s->bins + ((size_t)i * MSP_NBIN + b) * nw;
            for (int w = 0; w < nw; w++) m[w] |= bm[w];
        }
        for (int w = 0; w < nw; w++) out[w] &= m[w];
    }
}

static inline int next_bit(uint64_t *m, int nw, int *w)
{
    while (*w < nw) {
        if (m[*w]) { int i = ctz64(m[*w]); m[*w] &= m[*w] - 1; return *w * 64 + i; }
        (*w)++;
    }
    return -1;
}

static inline int box_hit(const double *box, const double *seg, double e)
{
    for (int i = 0; i < 3; i++) if (box[i] - e > seg[3 + i] || box[3 + i] + e < seg[i]) return 0;
    return 1;
}

static inline int point_out(const double *p, const double *sb, double e)
{
    return p[0] + e < sb[0] || p[0] - e > sb[3] || p[1] + e < sb[1] || p[1] - e > sb[4] ||
           p[2] + e < sb[2] || p[2] - e > sb[5];
}

static inline int pair_contact(const double *x, const double *A, const double *B, double con, double taper,
                               double cap, double *c, double *d, double *dist, double *eff)
{
    double ab[3], xa[3];
    v3sub(ab, B, A); v3sub(xa, x, A);
    double den = v3d_dot(ab, ab), t = r_clampd(v3d_dot(xa, ab) / (den > 1e-12 ? den : 1e-12), 0.0, 1.0);
    for (int i = 0; i < 3; i++) { c[i] = A[i] + t * ab[i]; d[i] = x[i] - c[i]; }
    *dist = v3d_len(d);
    double e = con + taper * t;
    *eff = e < cap ? e : cap;
    return *eff - *dist > 0.0;
}

static void particle_block(MSpring *s, int j, const double *prev)
{
    const double *x = s->x;
    int c = s->clc_c[j];
    const double *A = s->ca + 3 * c, *B = s->cb + 3 * c, *sb = s->segbox + 6 * c;
    double tp = s->taper[c] > 0.0 ? s->taper[c] : 0.0;
    for (int k = s->ge_off[j]; k < s->ge_off[j + 1]; k++) {
        int p = s->ge_p[k];
        const double *xp = x + 3 * p;
        if (point_out(xp, sb, (s->ge_con[k] + tp) * (1.0 + 1e-9) + 1e-9)) continue;
        double cc[3], d[3], dist, eff, push[3];
        if (!pair_contact(xp, A, B, s->ge_con[k], s->taper[c], s->ge_cap[k], cc, d, &dist, &eff)) continue;
        double f = (eff - dist) / (dist > 1e-9 ? dist : 1e-9);
        for (int i = 0; i < 3; i++) push[i] = f * d[i];
        if (prev) {
            double dp[3];
            v3sub(dp, prev + 3 * p, cc);
            if (v3d_dot(dp, d) < 0.0) {
                double kk = eff / fmax(v3d_len(dp), 1e-9);
                for (int i = 0; i < 3; i++) push[i] = (cc[i] + dp[i] * kk) - xp[i];
            }
        }
        if (s->ge_side[k]) {
            double u[3], r[3];
            v3sub(u, B, A);
            double un = fmax(v3d_len(u), 1e-12);
            for (int i = 0; i < 3; i++) u[i] /= un;
            v3sub(r, x + 3 * s->ref[p], cc);
            double ru = v3d_dot(r, u);
            for (int i = 0; i < 3; i++) r[i] -= ru * u[i];
            double rn = v3d_len(r);
            if (v3d_dot(d, r) < 0.0 && rn > 1e-6) {
                double rh[3], dh[3], w[3], dn = v3d_len(d);
                for (int i = 0; i < 3; i++) {
                    rh[i] = r[i] / rn;
                    dh[i] = dn > 1e-9 ? d[i] / dn : rh[i];
                }
                double cs = r_clampd(v3d_dot(dh, rh), -1.0, 1.0);
                for (int i = 0; i < 3; i++) w[i] = rh[i] - cs * dh[i];
                double wn = v3d_len(w);
                if (wn > 1e-6) { double wd = fmax(wn, 1e-12); for (int i = 0; i < 3; i++) w[i] /= wd; }
                else v3d_cross(w, u, dh);
                double phi = fmin(acos(cs), s->side_step), cp = cos(phi), sp = sin(phi);
                for (int i = 0; i < 3; i++) push[i] = (cc[i] + (cp * dh[i] + sp * w[i]) * eff) - xp[i];
            }
        }
        double *acc = s->acc + 3 * p;
        if (!s->phit[p]) { s->phit[p] = 1; acc[0] = acc[1] = acc[2] = 0.0; }
        for (int i = 0; i < 3; i++) acc[i] += push[i];
    }
}

static void collide(MSpring *s, const double *prev)
{
    double *x = s->x;
    int C = s->C, nw = s->nw;
    for (int g = 0; g < s->ncl; g++) {
        int p0 = s->cl_off[g], p1 = s->cl_off[g + 1];
        double box[6] = {1e300, 1e300, 1e300, -1e300, -1e300, -1e300};
        for (int j = p0; j < p1; j++) aabb_add(box, x + 3 * s->cl_p[j]);
        uint64_t m[MSP_MAXW];
        bins_query(s, box, s->clmask + (size_t)nw * g, m);
        int w = 0, c;
        while ((c = next_bit(m, nw, &w)) >= 0) {
            int j = s->clq[g * C + c];
            if (box_hit(box, s->segbox + 6 * c, s->clc_max[j] * (1.0 + 1e-9) + 1e-9))
                particle_block(s, j, prev);
        }
        for (int j = p0; j < p1; j++) {
            int p = s->cl_p[j];
            if (s->phit[p]) {
                for (int i = 0; i < 3; i++) x[3 * p + i] += s->acc[3 * p + i];
                s->phit[p] = 0;
            }
        }
    }
}

static void surface_block(MSpring *s, int q)
{
    int c = s->rc_c[q];
    const double *A = s->ca + 3 * c, *B = s->cb + 3 * c, *sb = s->segbox + 6 * c;
    double tp = s->taper[c] > 0.0 ? s->taper[c] : 0.0;
    for (int e = s->re_off[q]; e < s->re_off[q + 1]; e++) {
        int k = s->re_k[e];
        const double *sp = s->spos + 3 * k;
        if (point_out(sp, sb, (s->re_con[e] + tp) * (1.0 + 1e-9) + 1e-9)) continue;
        double cc[3], d[3], dist, eff;
        if (!pair_contact(sp, A, B, s->re_con[e], s->taper[c], s->re_cap[e], cc, d, &dist, &eff)) continue;
        double f = (eff - dist) / (dist > 1e-9 ? dist : 1e-9), *ps = s->ps + 3 * k;
        if (!s->khit[k]) { s->khit[k] = 1; ps[0] = ps[1] = ps[2] = 0.0; }
        for (int i = 0; i < 3; i++) ps[i] += f * d[i];
    }
}

static void collide_surface(MSpring *s, const double *rot)
{
    double *x = s->x;
    const double *a = s->a;
    int C = s->C, nw = s->nw, anyrow = 0;
    for (int jr = 0; jr < s->nrow; jr++) {
        int r = s->rows[jr];
        const double *h = x + 3 * s->sh[r];
        double d0[3], d1[3], Rb[9], R[9];
        int k0 = s->A_off[r], k1 = s->A_off[r + 1];
        for (int i = 0; i < 3; i++) {
            double s0 = k0 < k1 ? s->A_w[k0] * a[3 * s->A_col[k0] + i] : 0.0;
            double s1 = k0 < k1 ? s->A_w[k0] * x[3 * s->A_col[k0] + i] : 0.0;
            for (int k = k0 + 1; k < k1; k++) {
                s0 = fma(s->A_w[k], a[3 * s->A_col[k] + i], s0);
                s1 = fma(s->A_w[k], x[3 * s->A_col[k] + i], s1);
            }
            d0[i] = s0 - a[3 * s->sh[r] + i];
            d1[i] = s1 - h[i];
        }
        rotation_between(Rb, d0, d1);
        mm3(R, Rb, rot + 9 * r);
        int k0s = s->k_off[r], k1s = s->k_off[r + 1];
        double box[6] = {1e300, 1e300, 1e300, -1e300, -1e300, -1e300};
        for (int k = k0s; k < k1s; k++) {
            double *sp = s->spos + 3 * k;
            ein3(sp, R, 3, s->soff + 3 * k);
            for (int i = 0; i < 3; i++) sp[i] += h[i];
            aabb_add(box, sp);
        }
        uint64_t m[MSP_MAXW];
        bins_query(s, box, s->rcmask + (size_t)nw * r, m);
        int w = 0, c;
        while ((c = next_bit(m, nw, &w)) >= 0) {
            int q = s->rcq[r * C + c];
            if (box_hit(box, s->segbox + 6 * c, s->rc_max[q] * (1.0 + 1e-9) + 1e-9)) surface_block(s, q);
        }
        double tot[3] = {0};
        int cnt = 0;
        for (int k = k0s; k < k1s; k++)
            if (s->khit[k]) {
                for (int i = 0; i < 3; i++) tot[i] += s->ps[3 * k + i] * s->lever[k];
                cnt++; s->khit[k] = 0;
            }
        if (!cnt) continue;
        double *mv = s->move + 3 * r;
        for (int i = 0; i < 3; i++) mv[i] = tot[i] / (double)cnt;
        if (s->max_step > 0.0) {
            double f = fmin(1.0, s->max_step / fmax(v3d_len(mv), 1e-12));
            for (int i = 0; i < 3; i++) mv[i] *= f;
        }
        s->rowon[r] = 1; anyrow = 1;
    }
    if (!anyrow) return;
    for (int p = 0; p < s->P; p++) {
        int r = s->prow[p];
        if (r >= 0 && s->rowon[r])
            for (int i = 0; i < 3; i++) x[3 * p + i] += s->move[3 * r + i];
    }
    memset(s->rowon, 0, (size_t)s->N);
}

void msp_reset(MSpring *s, const MSpIn *in, int preroll)
{
    for (int p = 0; p < s->P; p++) {
        if (s->par[p] >= 0) { double d[3]; v3sub(d, in->anim + 3 * p, in->anim + 3 * s->par[p]); s->rest_len[p] = v3d_len(d); }
        else s->rest_len[p] = 0.0;
    }
    for (int q = 0; q < s->Q; q++) {
        double d[3]; v3sub(d, in->anim + 3 * s->pairs[2 * q], in->anim + 3 * s->pairs[2 * q + 1]);
        s->pair_len[q] = v3d_len(d);
    }
    memcpy(s->x, in->anim, sizeof(double) * 3 * s->P);
    memcpy(s->xp, in->anim, sizeof(double) * 3 * s->P);
    for (int i = 0; i < preroll; i++) msp_frame(s, in, in);
}

static void levels_pull(MSpring *s)
{
    double *x = s->x;
    const double *a = s->a;
    for (int n = 0; n < s->lev_off[s->nlev]; n++) {
        int p = s->lev[n], pp = s->par[p];
        double tg[3], d[3];
        for (int i = 0; i < 3; i++) {
            tg[i] = x[3 * pp + i] + (a[3 * p + i] - a[3 * pp + i]);
            x[3 * p + i] += (tg[i] - x[3 * p + i]) * s->pull[p];
            d[i] = tg[i] - x[3 * p + i];
        }
        double L = v3d_len(d);
        if (L > s->maxlen[p]) {
            double over = (L - s->maxlen[p]) / fmax(L, 1e-12);
            for (int i = 0; i < 3; i++) x[3 * p + i] += d[i] * over;
        }
    }
}

static void levels_length(MSpring *s)
{
    double *x = s->x;
    for (int n = 0; n < s->lev_off[s->nlev]; n++) {
        int p = s->lev[n], pp = s->par[p];
        double dd[3];
        v3sub(dd, x + 3 * pp, x + 3 * p);
        double L = v3d_len(dd), f = (L - s->rest_len[p]) / fmax(L, 1e-12);
        for (int i = 0; i < 3; i++) x[3 * p + i] += dd[i] * f;
    }
}

static void pairs_length(MSpring *s)
{
    double *x = s->x, *corr = s->corr;
    for (int q = 0; q < s->Q; q++) {
        double dd[3];
        v3sub(dd, x + 3 * s->pairs[2 * q + 1], x + 3 * s->pairs[2 * q]);
        double L = v3d_len(dd), f = (0.5 * (L - s->pair_len[q])) / fmax(L, 1e-12);
        for (int i = 0; i < 3; i++) corr[3 * q + i] = dd[i] * f;
    }
    for (int q = 0; q < s->Q; q++)
        for (int i = 0; i < 3; i++) x[3 * s->pairs[2 * q] + i] += corr[3 * q + i];
    for (int q = 0; q < s->Q; q++)
        for (int i = 0; i < 3; i++) x[3 * s->pairs[2 * q + 1] + i] -= corr[3 * q + i];
}

void msp_frame(MSpring *s, const MSpIn *f0, const MSpIn *f1)
{
    int P3 = 3 * s->P, C3 = 3 * s->C;
    double *x = s->x, *xp = s->xp, *v = s->v;
    for (int si = 1; si <= s->sub; si++) {
        double t = (double)si / (double)s->sub;
        for (int i = 0; i < P3; i++) s->a[i] = f0->anim[i] + (f1->anim[i] - f0->anim[i]) * t;
        for (int i = 0; i < C3; i++) {
            s->ca[i] = f0->ca[i] + (f1->ca[i] - f0->ca[i]) * t;
            s->cb[i] = f0->cb[i] + (f1->cb[i] - f0->cb[i]) * t;
        }
        for (int c = 0; c < s->C; c++)
            for (int i = 0; i < 3; i++) {
                double u = s->ca[3 * c + i], w = s->cb[3 * c + i];
                s->segbox[6 * c + i] = u < w ? u : w;
                s->segbox[6 * c + 3 + i] = u < w ? w : u;
            }
        bins_build(s);
        for (int i = 0; i < P3; i++) { v[i] = x[i] - xp[i]; xp[i] = x[i]; }
        if (s->nbend) {
            for (int i = 0; i < P3; i++) s->da[i] = (f1->anim[i] - f0->anim[i]) / (double)s->sub;
            for (int j = 0; j < s->nbend; j++) {
                int b = s->bend[j], pp = s->par[b];
                for (int i = 0; i < 3; i++) s->vt[3 * j + i] = (v[3 * pp + i] + s->da[3 * b + i]) - s->da[3 * pp + i];
            }
            for (int j = 0; j < s->nbend; j++) {
                int b = s->bend[j];
                for (int i = 0; i < 3; i++) v[3 * b + i] = s->vt[3 * j + i] + (v[3 * b + i] - s->vt[3 * j + i]) * s->bendk[b];
            }
        }
        for (int p = 0; p < s->P; p++)
            for (int i = 0; i < 3; i++) x[3 * p + i] = (x[3 * p + i] + v[3 * p + i] * s->keep[p]) + f1->force[3 * p + i];
        for (int i = 0; i < s->npin; i++) {
            int p = s->pin[i];
            for (int k = 0; k < 3; k++) x[3 * p + k] = xp[3 * p + k] = s->a[3 * p + k];
        }
        levels_pull(s);
        for (int it = 0; it <= s->iters; it++) {
            collide(s, xp);
            if (s->K) collide_surface(s, f1->rot);
            pin(s);
            if (it == s->iters) break;
            levels_length(s);
            if (s->Q) { pairs_length(s); pin(s); }
        }
    }
}

static void twist_fit(double *T, const double *R, const double *d0s, const double *d1s, int k)
{
    double a[3] = {0};
    for (int j = 0; j < k; j++) for (int i = 0; i < 3; i++) a[i] += d1s[3 * j + i];
    for (int i = 0; i < 3; i++) a[i] /= (double)k;
    double an = fmax(v3d_len(a), 1e-12);
    for (int i = 0; i < 3; i++) a[i] /= an;
    double sn = 0.0, cs = 0.0, wt = 0.0, full = 0.0;
    for (int j = 0; j < k; j++) {
        const double *d0 = d0s + 3 * j, *d1 = d1s + 3 * j;
        double r0[3], p0[3], p1[3], cr[3];
        ein3(r0, R, 3, d0);
        double ra = v3d_dot(r0, a), da = v3d_dot(d1, a);
        for (int i = 0; i < 3; i++) { p0[i] = r0[i] - ra * a[i]; p1[i] = d1[i] - da * a[i]; }
        v3d_cross(cr, p0, p1);
        sn += v3d_dot(cr, a); cs += v3d_dot(p0, p1);
        wt += v3d_len(p0) * v3d_len(p1); full += v3d_len(d0) * v3d_len(d1);
    }
    double fr = r_clampd(wt / fmax(full, 1e-12) / 0.05, 0.0, 1.0);
    double ang = atan2(sn, cs) * fr, sa = sin(ang), c1 = 1.0 - cos(ang);
    double K[9] = {0.0, -a[2], a[1], a[2], 0.0, -a[0], -a[1], a[0], 0.0}, KK[9];
    mm3(KK, K, K);
    for (int i = 0; i < 9; i++) T[i] = ((i % 4 == 0 ? 1.0 : 0.0) + sa * K[i]) + c1 * KK[i];
}

void msp_bake(const MSpring *s, const double *basis, double *pose, const double *x, double *q_out)
{
    const MRig *rig = s->rig;
    double d0s[3 * 16], d1s[3 * 16];
    for (int r = 0; r < s->N; r++) {
        int b = s->sbone[r], p = rig->parent[b];
        double m[16], pb0[16], head[3];
        mm4(m, pose + 16 * (size_t)p, rig->rel + 16 * (size_t)b);
        mm4(pb0, m, basis + 16 * (size_t)b);
        m4_pos(head, pb0);
        int e0 = s->end_off[r], ne = s->end_off[r + 1] - e0;
        if (ne > 16) ne = 16;
        double m0[3] = {0}, m1[3] = {0};
        for (int j = 0; j < ne; j++) {
            ein3(d0s + 3 * j, pb0, 4, s->kid_off3 + 3 * (size_t)(e0 + j));
            v3sub(d1s + 3 * j, x + 3 * s->ends[e0 + j], head);
            for (int i = 0; i < 3; i++) {
                m0[i] = j ? m0[i] + d0s[3 * j + i] : d0s[3 * j + i];
                m1[i] = j ? m1[i] + d1s[3 * j + i] : d1s[3 * j + i];
            }
        }
        for (int i = 0; i < 3; i++) { m0[i] /= (double)ne; m1[i] /= (double)ne; }
        double R[9], T[9], R2[9], n3[9];
        rotation_between(R, m0, m1);
        if (ne > 1) { twist_fit(T, R, d0s, d1s, ne); mm3(R2, T, R); memcpy(R, R2, sizeof R); }
        mm3s(n3, 3, R, 3, pb0, 4);
        double *np = pose + 16 * (size_t)b;
        memcpy(np, pb0, sizeof pb0);
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) np[i * 4 + j] = n3[i * 3 + j];
        if (q_out) {
            double ri[9] = {0}, pi[9] = {0}, rl[9], pp3[9], l1[9], l3[9];
            m4_rot3(rl, rig->rel + 16 * (size_t)b);
            m4_rot3(pp3, pose + 16 * (size_t)p);
            m3_inverse(ri, rl); m3_inverse(pi, pp3);
            mm3(l1, ri, pi); mm3(l3, l1, n3);
            m3_to_quat(q_out + 4 * r, l3);
        }
    }
}
