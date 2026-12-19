/* body.c: pack loading, clip sampling, skeleton posing, shape keys, and CPU skinning. */
#include "body.h"
#include "rmath.h"

#include <stdarg.h>
#include <stdio.h>

_Static_assert(sizeof(BodyHeader) == 64, "BodyHeader");
_Static_assert(sizeof(BodyToc) == 48, "BodyToc");
_Static_assert(sizeof(BodyInfo) == 192, "BodyInfo");
_Static_assert(sizeof(BodyBone) == 176, "BodyBone");
_Static_assert(sizeof(BodyMesh) == 128, "BodyMesh");
_Static_assert(sizeof(BodySlot) == 32, "BodySlot");
_Static_assert(sizeof(BodyAttr) == 32, "BodyAttr");
_Static_assert(sizeof(BodyShape) == 32, "BodyShape");
_Static_assert(sizeof(BodyDelta) == 16, "BodyDelta");
_Static_assert(sizeof(BodyMaterial) == 32, "BodyMaterial");
_Static_assert(sizeof(BodyParam) == 24, "BodyParam");
_Static_assert(sizeof(BodyMatTex) == 16, "BodyMatTex");
_Static_assert(sizeof(BodyTexture) == 32, "BodyTexture");
_Static_assert(sizeof(BodyAttach) == 160, "BodyAttach");
_Static_assert(sizeof(BodyClip) == 64, "BodyClip");
_Static_assert(sizeof(BodyClipProp) == 12, "BodyClipProp");
_Static_assert(sizeof(BodyClipSet) == 20, "BodyClipSet");
_Static_assert(sizeof(BodyArray) == 48, "BodyArray");

#define BODY_SQRT2 1.41421356237309504880

static int fail(char *err, size_t errlen, const char *fmt, ...)
{
    if (err && errlen) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(err, errlen, fmt, ap);
        va_end(ap);
    }
    return -1;
}

typedef struct Toc {
    const uint8_t *data;
    size_t size;
    const BodyToc *toc;
    uint32_t n;
} Toc;

static int section(const Toc *t, const char *name, uint32_t stride, const void **ptr, uint32_t *count,
                   uint64_t *bytes, char *err, size_t errlen)
{
    const BodyToc *e = NULL;
    for (uint32_t i = 0; i < t->n; i++)
        if (strncmp(t->toc[i].name, name, sizeof t->toc[i].name) == 0) { e = &t->toc[i]; break; }
    if (!e) return fail(err, errlen, "section \"%s\" missing", name);
    if (e->stride != stride)
        return fail(err, errlen, "section \"%s\": stride %u != %u", name, e->stride, stride);
    if (e->offset % 64)
        return fail(err, errlen, "section \"%s\": offset not 64-byte aligned", name);
    if (e->offset > t->size || e->size > t->size - e->offset)
        return fail(err, errlen, "section \"%s\" out of range", name);
    if (stride ? (uint64_t)e->count * stride != e->size : e->count != e->size)
        return fail(err, errlen, "section \"%s\": size mismatch", name);
    *ptr = t->data + e->offset;
    if (count) *count = e->count;
    if (bytes) *bytes = e->size;
    return 0;
}

#define SEC(name, stride, ptr, count)                                           \
    do { const void *p_; if (section(&t, name, stride, &p_, count, NULL, err, errlen)) return -1; ptr = p_; } while (0)
#define SEC_BYTES(name, ptr, bytes)                                             \
    do { const void *p_; if (section(&t, name, 0, &p_, NULL, bytes, err, errlen)) return -1; ptr = p_; } while (0)
#define CHECK(cond, ...) do { if (!(cond)) return fail(err, errlen, __VA_ARGS__); } while (0)

static int range_ok(uint64_t first, uint64_t n, uint64_t total) { return first <= total && n <= total - first; }

/* 4x4 inverse in double (Gauss-Jordan with partial pivoting), stored as float. */
void body_mat4_inverse(const float m[16], float out[16])
{
    double a[4][8];
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++) {
            a[r][c] = m[c * 4 + r];
            a[r][4 + c] = (r == c);
        }
    for (int c = 0; c < 4; c++) {
        int p = c;
        for (int r = c + 1; r < 4; r++)
            if (fabs(a[r][c]) > fabs(a[p][c])) p = r;
        if (p != c)
            for (int k = 0; k < 8; k++) { double t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
        double d = a[c][c] != 0.0 ? a[c][c] : 1e-30;
        for (int k = 0; k < 8; k++) a[c][k] /= d;
        for (int r = 0; r < 4; r++)
            if (r != c && a[r][c] != 0.0) {
                double f = a[r][c];
                for (int k = 0; k < 8; k++) a[r][k] -= f * a[c][k];
            }
    }
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++)
            out[c * 4 + r] = (float)a[r][4 + c];
}

static int parse(BodyPack *pk, char *err, size_t errlen)
{
    const BodyHeader *h = (const BodyHeader *)pk->data;
    CHECK(pk->size >= sizeof *h, "file too small for header");
    CHECK(memcmp(h->magic, "ROBINPK", 8) == 0, "bad pack magic");
    CHECK(h->version == BODY_PACK_VERSION, "pack version %u != %u", h->version, BODY_PACK_VERSION);
    CHECK(h->header_size == sizeof *h, "bad header size %u", h->header_size);
    CHECK(h->file_size == pk->size, "file size mismatch");
    CHECK(range_ok(h->toc_offset, (uint64_t)h->toc_count * sizeof(BodyToc), pk->size), "toc out of range");
    CHECK(h->toc_offset % 8 == 0, "toc not 8-byte aligned");
    pk->header = h;
    Toc t = {pk->data, pk->size, (const BodyToc *)(pk->data + h->toc_offset), h->toc_count};

    uint32_t n = 0, nb = 0, nw = 0, ndense = 0;
    SEC("info", sizeof(BodyInfo), pk->info, &n);
    CHECK(n == 1 && pk->info->max_influences >= 1 && pk->info->max_influences <= 64, "bad info");
    pk->max_infl = pk->info->max_influences;

    SEC("strings", 0, pk->strings, &pk->strings_size);
    CHECK(pk->strings_size >= 1 && pk->strings[0] == 0 && pk->strings[pk->strings_size - 1] == 0, "bad strings");
    SEC("bones", sizeof(BodyBone), pk->bones, &pk->n_bones);
    SEC("meshes", sizeof(BodyMesh), pk->meshes, &pk->n_meshes);
    SEC("pt_pos", 12, pk->pt_pos, &pk->n_points);
    SEC("pt_bone", 2 * pk->max_infl, pk->pt_bone, &nb);
    SEC("pt_wgt", 4 * pk->max_infl, pk->pt_wgt, &nw);
    CHECK(nb == pk->n_points && nw == pk->n_points, "pt_bone/pt_wgt count mismatch");
    SEC("vt_point", 4, pk->vt_point, &pk->n_verts);
    SEC("tris", 12, pk->tris, &pk->n_tris);
    SEC("slots", sizeof(BodySlot), pk->slots, &pk->n_slots);
    SEC("attrs", sizeof(BodyAttr), pk->attrs, &pk->n_attrs);
    SEC_BYTES("attr_data", pk->attr_data, &pk->attr_data_size);
    SEC("shapes", sizeof(BodyShape), pk->shapes, &pk->n_shapes);
    SEC("shape_delta", sizeof(BodyDelta), pk->deltas, &pk->n_deltas);
    SEC("materials", sizeof(BodyMaterial), pk->materials, &pk->n_materials);
    SEC("mat_params", sizeof(BodyParam), pk->params, &pk->n_params);
    SEC("mat_tex", sizeof(BodyMatTex), pk->mat_tex, &pk->n_mat_tex);
    SEC("textures", sizeof(BodyTexture), pk->textures, &pk->n_textures);
    SEC("attach", sizeof(BodyAttach), pk->attach, &pk->n_attach);
    SEC("clips", sizeof(BodyClip), pk->clips, &pk->n_clips);
    SEC("clip_chan", 4, pk->clip_chan, &pk->n_clip_chan);
    SEC("clip_kmask", 1, pk->clip_kmask, &pk->n_clip_kmask);
    SEC("clip_const", 4, pk->clip_const, &pk->n_const);
    SEC("clip_dense", 4, pk->clip_dense, &ndense);
    pk->n_dense = ndense;
    SEC("clip_props", sizeof(BodyClipProp), pk->clip_props, &pk->n_clip_props);
    SEC("clip_sets", sizeof(BodyClipSet), pk->clip_sets, &pk->n_clip_sets);
    SEC("arrays", sizeof(BodyArray), pk->arrays, &pk->n_arrays);
    SEC_BYTES("array_data", pk->array_data, &pk->array_data_size);
    SEC("settings", 0, pk->settings, &pk->settings_size);

    CHECK(pk->n_bones >= 1 && pk->n_bones < BODY_NO_BONE, "bad bone count %u", pk->n_bones);
    pk->n_chan = pk->n_bones * 10 + pk->n_shapes + 3;
    CHECK(pk->info->n_chan == pk->n_chan, "info.n_chan mismatch");
    for (uint32_t b = 0; b < pk->n_bones; b++) {
        const BodyBone *bn = &pk->bones[b];
        CHECK(bn->parent >= -1 && bn->parent < (int32_t)b, "bone %u parent order", b);
        CHECK((bn->flags & (BODY_BONE_NO_INHERIT_ROT | BODY_BONE_NO_LOCAL_LOC | BODY_BONE_RELATIVE_PARENT)) == 0 &&
              ((bn->flags >> 8) & 7) == 0 && ((bn->flags >> 12) & 15) == 0,
              "bone %s unsupported flags 0x%x", body_str(pk, bn->name), bn->flags);
    }

    uint32_t pt = 0, vt = 0, tr = 0, sl = 0, sh = 0;
    for (uint32_t m = 0; m < pk->n_meshes; m++) {
        const BodyMesh *me = &pk->meshes[m];
        CHECK(me->point0 == pt && me->vert0 == vt && me->tri0 == tr && me->slot0 == sl && me->shape0 == sh,
              "mesh %u ranges not consecutive", m);
        pt += me->n_points; vt += me->n_verts; tr += me->n_tris; sl += me->n_slots; sh += me->n_shapes;
        CHECK(pt <= pk->n_points && vt <= pk->n_verts && tr <= pk->n_tris && sl <= pk->n_slots && sh <= pk->n_shapes,
              "mesh %u ranges overflow", m);
        for (uint32_t v = me->vert0; v < vt; v++)
            CHECK(pk->vt_point[v] < me->n_points, "mesh %u vt_point", m);
        for (uint64_t i = 3ull * me->tri0; i < 3ull * tr; i++)
            CHECK(pk->tris[i] < me->n_verts, "mesh %u tri index", m);
        for (uint32_t s = me->shape0; s < sh; s++) {
            const BodyShape *s_ = &pk->shapes[s];
            CHECK(s_->mesh == m && range_ok(s_->delta0, s_->n_delta, pk->n_deltas) && s_->slider_min <= s_->slider_max,
                  "shape %u range", s);
            for (uint32_t d = s_->delta0; d < s_->delta0 + s_->n_delta; d++)
                CHECK(pk->deltas[d].point < me->n_points, "shape %u delta point", s);
        }
        for (uint32_t s = me->slot0; s < sl; s++) {
            const BodySlot *s_ = &pk->slots[s];
            CHECK(s_->mesh == m && s_->material < pk->n_materials && range_ok(s_->tri0, s_->n_tris, me->n_tris) &&
                  s_->outline_slot >= -1 && s_->outline_slot < (int32_t)pk->n_slots, "slot %u range", s);
        }
    }
    CHECK(pt == pk->n_points && vt == pk->n_verts && tr == pk->n_tris && sl == pk->n_slots && sh == pk->n_shapes,
          "mesh coverage mismatch");
    for (uint64_t i = 0; i < (uint64_t)pk->n_points * pk->max_infl; i++) {
        uint16_t b = pk->pt_bone[i];
        CHECK(b == BODY_NO_BONE || (b < pk->n_bones && (pk->bones[b].flags & BODY_BONE_DEFORM)), "bad pt_bone %u", b);
    }

    static const uint32_t tsize[4] = {4, 1, 4, 4};
    for (uint32_t a = 0; a < pk->n_attrs; a++) {
        const BodyAttr *at = &pk->attrs[a];
        CHECK(at->mesh < pk->n_meshes && at->domain <= 2 && at->type <= 3 && at->comps >= 1, "attr %u header", a);
        const BodyMesh *me = &pk->meshes[at->mesh];
        uint32_t want = at->domain == BODY_DOMAIN_POINT ? me->n_points :
                        at->domain == BODY_DOMAIN_VERTEX ? me->n_verts : me->n_tris;
        CHECK(at->count == want && (uint64_t)at->count * at->comps <= UINT64_MAX / 4 &&
              range_ok(at->offset, (uint64_t)at->count * at->comps * tsize[at->type], pk->attr_data_size) &&
              at->offset % 16 == 0, "attr %s range", body_str(pk, at->name));
    }
    for (uint32_t m = 0; m < pk->n_materials; m++)
        CHECK(range_ok(pk->materials[m].param0, pk->materials[m].n_params, pk->n_params) &&
              range_ok(pk->materials[m].tex0, pk->materials[m].n_tex, pk->n_mat_tex), "material %u range", m);
    for (uint32_t i = 0; i < pk->n_mat_tex; i++)
        CHECK(pk->mat_tex[i].texture >= -1 && pk->mat_tex[i].texture < (int32_t)pk->n_textures, "mat_tex %u", i);
    for (uint32_t a = 0; a < pk->n_attach; a++) {
        const BodyAttach *at = &pk->attach[a];
        int ok = at->parent_kind == BODY_PARENT_WORLD || at->parent_kind == BODY_PARENT_ARMATURE ||
                 (at->parent_kind == BODY_PARENT_BONE && at->parent >= 0 && at->parent < (int32_t)pk->n_bones) ||
                 (at->parent_kind == BODY_PARENT_ATTACH && at->parent >= 0 && at->parent < (int32_t)a);
        CHECK(ok, "attach %s parent", body_str(pk, at->name));
    }

    uint32_t nkm = pk->n_bones + pk->n_shapes + 1;
    for (uint32_t c = 0; c < pk->n_clips; c++) {
        const BodyClip *cl = &pk->clips[c];
        CHECK(cl->n_frames >= 1 && !(cl->fps > 1000.0f) &&
              range_ok(cl->chan0, pk->n_chan, pk->n_clip_chan) &&
              range_ok(cl->kmask0, nkm, pk->n_clip_kmask) &&
              range_ok(cl->dense0, (uint64_t)cl->n_frames * cl->n_dense, pk->n_dense) &&
              range_ok(cl->prop0, cl->n_props, pk->n_clip_props) &&
              cl->face_clip >= -1 && cl->face_clip < (int32_t)pk->n_clips,
              "clip %s range", body_str(pk, cl->name));
        const int32_t *code = pk->clip_chan + cl->chan0;
        for (uint32_t i = 0; i < pk->n_chan; i++)
            CHECK(code[i] >= 0 ? (uint32_t)code[i] < cl->n_dense : (uint32_t)(-1 - code[i]) < pk->n_const,
                  "clip %s chan %u", body_str(pk, cl->name), i);
    }
    for (uint32_t i = 0; i < pk->n_clip_props; i++)
        CHECK(pk->clip_props[i].clip < pk->n_clips, "clip_props %u", i);
    for (uint32_t i = 0; i < pk->n_clip_sets; i++) {
        const BodyClipSet *s = &pk->clip_sets[i];
        int32_t nc = (int32_t)pk->n_clips;
        CHECK(s->start >= -1 && s->start < nc && s->loop >= -1 && s->loop < nc &&
              s->end >= -1 && s->end < nc && s->once >= -1 && s->once < nc, "clip_set %u", i);
    }

    static const uint32_t asize[3] = {4, 4, 1};
    for (uint32_t i = 0; i < pk->n_arrays; i++) {
        const BodyArray *a = &pk->arrays[i];
        CHECK(a->dtype <= 2 && a->ndim <= 4, "array %u header", i);
        uint64_t cnt = 1;
        for (uint32_t d = 0; d < a->ndim; d++) {
            CHECK(a->shape[d] == 0 || cnt <= UINT64_MAX / 4 / a->shape[d], "array %u overflow", i);
            cnt *= a->shape[d];
        }
        CHECK(cnt * asize[a->dtype] == a->bytes && range_ok(a->offset, a->bytes, pk->array_data_size) &&
              a->offset % 16 == 0, "array %s range", body_str(pk, a->name));
    }

    pk->rest_inv = malloc(sizeof(float) * 16 * pk->n_bones);
    CHECK(pk->rest_inv, "out of memory");
    for (uint32_t b = 0; b < pk->n_bones; b++)
        body_mat4_inverse(pk->bones[b].rest, pk->rest_inv + 16 * b);
    return 0;
}

int body_load(BodyPack *pk, const char *path, char *err, size_t errlen)
{
    memset(pk, 0, sizeof *pk);
    FILE *f = fopen(path, "rb");
    if (!f) return fail(err, errlen, "cannot open %s", path);
#ifdef _WIN32
    _fseeki64(f, 0, SEEK_END);
    long long sz = _ftelli64(f);
    _fseeki64(f, 0, SEEK_SET);
#else
    fseek(f, 0, SEEK_END);
    long long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
#endif
    if (sz < (long long)sizeof(BodyHeader)) { fclose(f); return fail(err, errlen, "%s: too small", path); }
    pk->data = malloc((size_t)sz);
    if (!pk->data) { fclose(f); return fail(err, errlen, "out of memory"); }
    size_t got = fread(pk->data, 1, (size_t)sz, f);
    fclose(f);
    pk->size = (size_t)sz;
    if (got != (size_t)sz) { body_free(pk); return fail(err, errlen, "%s: short read", path); }
    if (parse(pk, err, errlen)) { body_free(pk); return -1; }
    const char *s1 = strrchr(path, '/'), *s2 = strrchr(path, '\\');
    const char *sl = s1 > s2 ? s1 : s2;
    size_t dl = sl ? (size_t)(sl - path) : 1;
    if (dl >= sizeof pk->dir) { body_free(pk); return fail(err, errlen, "pack path too long"); }
    memcpy(pk->dir, sl ? path : ".", dl);
    pk->dir[dl] = 0;
    return 0;
}

int body_load_mem(BodyPack *pk, const uint8_t *buf, size_t len, const char *dir, int take_ownership,
                  char *err, size_t errlen)
{
    memset(pk, 0, sizeof *pk);
    if (!buf || len < sizeof(BodyHeader)) return fail(err, errlen, "pack buffer too small");
    if (take_ownership) {
        pk->data = (uint8_t *)buf;
    } else {
        pk->data = malloc(len);
        if (!pk->data) return fail(err, errlen, "out of memory");
        memcpy(pk->data, buf, len);
    }
    pk->size = len;
    if (parse(pk, err, errlen)) {
        if (take_ownership) pk->data = NULL;
        body_free(pk);
        return -1;
    }
    const char *d = (dir && dir[0]) ? dir : ".";
    size_t dl = strlen(d);
    if (dl >= sizeof pk->dir) dl = sizeof(pk->dir) - 1;
    memcpy(pk->dir, d, dl);
    pk->dir[dl] = 0;
    return 0;
}

void body_free(BodyPack *pk) { free(pk->data); free(pk->rest_inv); memset(pk, 0, sizeof *pk); }

const char *body_str(const BodyPack *pk, uint32_t off) { return off < pk->strings_size ? pk->strings + off : ""; }

static int find_named(const BodyPack *pk, const void *arr, uint32_t count, size_t stride, const char *name)
{
    for (uint32_t i = 0; i < count; i++) {
        uint32_t off;
        memcpy(&off, (const uint8_t *)arr + i * stride, sizeof off);
        if (strcmp(body_str(pk, off), name) == 0) return (int)i;
    }
    return -1;
}

int body_find_clip(const BodyPack *pk, const char *name) { return find_named(pk, pk->clips, pk->n_clips, sizeof *pk->clips, name); }
int body_find_bone(const BodyPack *pk, const char *name) { return find_named(pk, pk->bones, pk->n_bones, sizeof *pk->bones, name); }
int body_find_mesh(const BodyPack *pk, const char *name) { return find_named(pk, pk->meshes, pk->n_meshes, sizeof *pk->meshes, name); }
int body_find_attach(const BodyPack *pk, const char *name) { return find_named(pk, pk->attach, pk->n_attach, sizeof *pk->attach, name); }

const BodyAttr *body_find_attr(const BodyPack *pk, int mesh, const char *name)
{
    for (uint32_t i = 0; i < pk->n_attrs; i++)
        if ((int)pk->attrs[i].mesh == mesh && strcmp(body_str(pk, pk->attrs[i].name), name) == 0) return &pk->attrs[i];
    return NULL;
}

const BodyArray *body_find_array(const BodyPack *pk, const char *name)
{
    int i = find_named(pk, pk->arrays, pk->n_arrays, sizeof *pk->arrays, name);
    return i >= 0 ? &pk->arrays[i] : NULL;
}

const char *body_setting(const BodyPack *pk, const char *key, size_t *len)
{
    size_t kl = strlen(key);
    const char *s = pk->settings, *e = pk->settings + pk->settings_size;
    while (s < e) {
        const char *nl = memchr(s, '\n', (size_t)(e - s));
        if (!nl) nl = e;
        if ((size_t)(nl - s) > kl + 3 && memcmp(s, key, kl) == 0 && memcmp(s + kl, " = ", 3) == 0) {
            if (len) *len = (size_t)(nl - (s + kl + 3));
            return s + kl + 3;
        }
        s = nl + 1;
    }
    return NULL;
}

int body_frame_init(BodyFrame *fr, const BodyPack *pk)
{
    memset(fr, 0, sizeof *fr);
    uint32_t np = pk->n_points ? pk->n_points : 1, na = pk->n_attach ? pk->n_attach : 1;
    fr->chan = calloc(pk->n_chan, sizeof(float));
    fr->pose = malloc(sizeof(float) * 16 * pk->n_bones);
    fr->deform = malloc(sizeof(float) * 16 * pk->n_bones);
    fr->shaped = malloc(sizeof(float) * 3 * np);
    fr->pos = malloc(sizeof(float) * 3 * np);
    fr->attach = malloc(sizeof(float) * 16 * na);
    if (!fr->chan || !fr->pose || !fr->deform || !fr->shaped || !fr->pos || !fr->attach) {
        body_frame_free(fr);
        return -1;
    }
    for (uint32_t b = 0; b < pk->n_bones; b++) {
        fr->chan[b * 10 + 3] = 1.0f;
        fr->chan[b * 10 + 7] = fr->chan[b * 10 + 8] = fr->chan[b * 10 + 9] = 1.0f;
    }
    memcpy(fr->chan + pk->n_bones * 10 + pk->n_shapes, pk->info->rest_loc, sizeof(float) * 3);
    return 0;
}

void body_frame_free(BodyFrame *fr)
{
    free(fr->chan); free(fr->pose); free(fr->deform);
    free(fr->shaped); free(fr->pos); free(fr->attach);
    memset(fr, 0, sizeof *fr);
}

void body_sample(const BodyPack *pk, int clip, double frame, float *chan)
{
    const BodyClip *cl = &pk->clips[clip];
    double last = (double)(cl->n_frames - 1);
    if (!(frame > 0.0)) frame = 0.0;
    if (frame > last) frame = last;
    uint32_t i0 = (uint32_t)frame, i1 = i0 + 1 < cl->n_frames ? i0 + 1 : i0;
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

void body_mat4_mul(float o[16], const float a[16], const float b[16])
{
    float r[16];
    for (int c = 0; c < 4; c++)
        for (int k = 0; k < 4; k++)
            r[c * 4 + k] = a[k] * b[c * 4] + a[4 + k] * b[c * 4 + 1] +
                           a[8 + k] * b[c * 4 + 2] + a[12 + k] * b[c * 4 + 3];
    memcpy(o, r, sizeof r);
}

static void affine_mul(float *restrict o, const float *restrict a, const float *restrict b)
{
    for (int c = 0; c < 3; c++) { m4f_vec(o + c * 4, a, b + c * 4); o[c * 4 + 3] = 0.0f; }
    m4f_pt(o + 12, a, b + 12);
    o[15] = 1.0f;
}

static void quat_to_mat3(const float q[4], float m[9])
{
    double q0 = BODY_SQRT2 * (double)q[0], q1 = BODY_SQRT2 * (double)q[1];
    double q2 = BODY_SQRT2 * (double)q[2], q3 = BODY_SQRT2 * (double)q[3];
    double qda = q0 * q1, qdb = q0 * q2, qdc = q0 * q3;
    double qaa = q1 * q1, qab = q1 * q2, qac = q1 * q3;
    double qbb = q2 * q2, qbc = q2 * q3, qcc = q3 * q3;
    m[0] = (float)(1.0 - qbb - qcc); m[1] = (float)(qdc + qab);       m[2] = (float)(-qdb + qac);
    m[3] = (float)(-qdc + qab);      m[4] = (float)(1.0 - qaa - qcc); m[5] = (float)(qda + qbc);
    m[6] = (float)(qdb + qac);       m[7] = (float)(-qda + qbc);      m[8] = (float)(1.0 - qaa - qbb);
}

void body_pose(const BodyPack *pk, BodyFrame *fr)
{
    const float *ch = fr->chan;
    float m[16], tmp[16];
    for (uint32_t b = 0; b < pk->n_bones; b++) {
        const BodyBone *bn = &pk->bones[b];
        const float *c = ch + b * 10;
        float q[4] = {c[3], c[4], c[5], c[6]};
        float len = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (len != 0.0f) { float s = 1.0f / len; q[0] *= s; q[1] *= s; q[2] *= s; q[3] *= s; }
        else { q[0] = 0.0f; q[1] = 1.0f; q[2] = q[3] = 0.0f; }
        float r[9];
        quat_to_mat3(q, r);
        m[0] = r[0] * c[7]; m[1] = r[1] * c[7]; m[2] = r[2] * c[7]; m[3] = 0.0f;
        m[4] = r[3] * c[8]; m[5] = r[4] * c[8]; m[6] = r[5] * c[8]; m[7] = 0.0f;
        m[8] = r[6] * c[9]; m[9] = r[7] * c[9]; m[10] = r[8] * c[9]; m[11] = 0.0f;
        if (bn->flags & BODY_BONE_CONNECTED) m[12] = m[13] = m[14] = 0.0f;
        else memcpy(m + 12, c, 12);
        m[15] = 1.0f;
        float *pose = fr->pose + 16 * b;
        if (bn->parent < 0) {
            affine_mul(pose, bn->rel, m);
        } else {
            affine_mul(tmp, fr->pose + 16 * bn->parent, bn->rel);
            affine_mul(pose, tmp, m);
        }
        affine_mul(fr->deform + 16 * b, pose, pk->rest_inv + 16 * b);
    }
    const float *root = ch + pk->n_bones * 10 + pk->n_shapes;
    float t[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, root[0], root[1], root[2], 1};
    body_mat4_mul(tmp, pk->info->arm_parent, t);
    body_mat4_mul(fr->arm_world, tmp, pk->info->arm_rs);
}

void body_bone_world(const BodyPack *pk, const BodyFrame *fr, int bone, float out[16])
{
    (void)pk;
    body_mat4_mul(out, fr->arm_world, fr->pose + 16 * bone);
}

void body_attach_world(const BodyPack *pk, BodyFrame *fr)
{
    float p[16], tmp[16];
    for (uint32_t i = 0; i < pk->n_attach; i++) {
        const BodyAttach *a = &pk->attach[i];
        float *w = fr->attach + 16 * i;
        switch (a->parent_kind) {
        case BODY_PARENT_ARMATURE:
            body_mat4_mul(w, fr->arm_world, a->local);
            break;
        case BODY_PARENT_BONE: {
            memcpy(p, fr->pose + 16 * a->parent, sizeof p);
            float l = pk->bones[a->parent].length;
            p[12] += p[4] * l; p[13] += p[5] * l; p[14] += p[6] * l;
            body_mat4_mul(tmp, fr->arm_world, p);
            body_mat4_mul(w, tmp, a->local);
            break;
        }
        case BODY_PARENT_ATTACH:
            body_mat4_mul(w, fr->attach + 16 * a->parent, a->local);
            break;
        default:
            memcpy(w, a->local, sizeof(float) * 16);
            break;
        }
    }
}

void body_skin_mesh(const BodyPack *pk, BodyFrame *fr, int mesh)
{
    const BodyMesh *me = &pk->meshes[mesh];
    const uint32_t p0 = me->point0, np = me->n_points, K = pk->max_infl;
    const float *src = pk->pt_pos + 3ull * p0, *sv = fr->chan + pk->n_bones * 10;
    float *sh = fr->shaped + 3ull * p0;
    int shaped = 0;
    for (uint32_t s = me->shape0; s < me->shape0 + me->n_shapes; s++) {
        float v = sv[s];
        if (v == 0.0f) continue;
        if (!shaped) { memcpy(sh, src, sizeof(float) * 3 * np); shaped = 1; }
        const BodyDelta *d = pk->deltas + pk->shapes[s].delta0;
        for (uint32_t i = 0; i < pk->shapes[s].n_delta; i++) {
            float *o = sh + 3 * d[i].point;
            o[0] += v * d[i].d[0]; o[1] += v * d[i].d[1]; o[2] += v * d[i].d[2];
        }
    }
    if (shaped) src = sh;

    const uint16_t *bi = pk->pt_bone + (uint64_t)p0 * K;
    const float *wi = pk->pt_wgt + (uint64_t)p0 * K;
    const float *D = fr->deform;
    float *out = fr->pos + 3ull * p0;
    for (uint32_t p = 0; p < np; p++, bi += K, wi += K) {
        float x = src[3 * p], y = src[3 * p + 1], z = src[3 * p + 2];
        float m0 = 0, m1 = 0, m2 = 0, m4 = 0, m5 = 0, m6 = 0, m8 = 0, m9 = 0, m10 = 0, m12 = 0, m13 = 0, m14 = 0;
        float contrib = 0.0f;
        for (uint32_t k = 0; k < K; k++) {
            uint32_t b = bi[k];
            if (b == BODY_NO_BONE) continue;
            float w = wi[k];
            const float *d = D + 16 * b;
            m0 += w * d[0]; m1 += w * d[1]; m2 += w * d[2];
            m4 += w * d[4]; m5 += w * d[5]; m6 += w * d[6];
            m8 += w * d[8]; m9 += w * d[9]; m10 += w * d[10];
            m12 += w * d[12]; m13 += w * d[13]; m14 += w * d[14];
            contrib += w;
        }
        float *o = out + 3 * p;
        if (contrib > 0.0001f) {
            float s = 1.0f / contrib;
            o[0] = (m0 * x + m4 * y + m8 * z + m12) * s;
            o[1] = (m1 * x + m5 * y + m9 * z + m13) * s;
            o[2] = (m2 * x + m6 * y + m10 * z + m14) * s;
        } else {
            o[0] = x; o[1] = y; o[2] = z;
        }
    }
}

void body_skin(const BodyPack *pk, BodyFrame *fr)
{
    for (uint32_t m = 0; m < pk->n_meshes; m++)
        body_skin_mesh(pk, fr, (int)m);
}

int body_texture_read(const char *path, uint32_t *w, uint32_t *h, uint32_t *flags, uint8_t *dst, size_t cap)
{
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    uint8_t hd[32];
    int ok = fread(hd, 1, 32, f) == 32 && memcmp(hd, "RTEX", 4) == 0;
    uint32_t v[5];
    if (ok) {
        memcpy(v, hd + 4, sizeof v);
        ok = v[0] == 1 && v[3] == 4 && v[1] > 0 && v[2] > 0;
    }
    if (ok) {
        if (w) *w = v[1];
        if (h) *h = v[2];
        if (flags) *flags = v[4];
        if (dst) {
            size_t n = (size_t)v[1] * v[2] * 4;
            ok = n <= cap && fread(dst, 1, n, f) == n;
        }
    }
    fclose(f);
    return ok ? 0 : -1;
}
