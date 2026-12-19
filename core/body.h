/* body.h: pack loader, clip sampler, skeleton poser, shape keys, and CPU skinning (C11).
 * Armature space: right-handed, +Y up, +X left, +Z front; arm_world maps to +Z up world.
 * Column-major float[16] matrices (translation in [12..14]); quaternions (w, x, y, z). */
#ifndef ROBIN_BODY_H
#define ROBIN_BODY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BODY_PACK_VERSION 1
#define BODY_NO_BONE 0xFFFFu

/* On-disk records (little-endian; u32 name/key/file fields are byte offsets into strings). */

typedef struct BodyHeader {
    char magic[8];
    uint32_t version, header_size, toc_count, toc_offset;
    uint64_t file_size;
    uint8_t sha256[32];
} BodyHeader;

typedef struct BodyToc {
    char name[16];
    uint64_t offset, size;
    uint32_t count, stride;
    uint32_t reserved[2];
} BodyToc;

typedef struct BodyInfo {
    float fps;
    uint32_t max_influences, n_chan, up_axis;
    float rest_loc[3], unit_scale;
    float arm_parent[16], arm_rs[16];
    uint32_t reserved[8];
} BodyInfo;

enum {
    BODY_BONE_CONNECTED = 1,
    BODY_BONE_NO_INHERIT_ROT = 2,
    BODY_BONE_NO_LOCAL_LOC = 4,
    BODY_BONE_RELATIVE_PARENT = 8,
    BODY_BONE_DEFORM = 16
};

typedef struct BodyBone {
    uint32_t name;
    int32_t parent;
    uint32_t flags;
    float length;
    float rest[16], rel[16];
    float head[3], tail[3];
    float roll, pad;
} BodyBone;

typedef struct BodyMesh {
    uint32_t name;
    uint32_t point0, n_points, vert0, n_verts, tri0, n_tris;
    uint32_t slot0, n_slots, shape0, n_shapes;
    uint32_t key_name, flags, n_base_slots, outline, reserved;
    float to_arm[16];
} BodyMesh;

typedef struct BodySlot {
    uint32_t mesh, material, pass, blender_slot;
    uint32_t tri0, n_tris, name;
    int32_t outline_slot;
} BodySlot;

enum { BODY_DOMAIN_POINT = 0, BODY_DOMAIN_VERTEX = 1, BODY_DOMAIN_TRI = 2 };
enum { BODY_TYPE_F32 = 0, BODY_TYPE_U8 = 1, BODY_TYPE_I32 = 2, BODY_TYPE_U32 = 3 };

typedef struct BodyAttr {
    uint32_t name, mesh, domain, type, comps, count;
    uint64_t offset;
} BodyAttr;

typedef struct BodyShape {
    uint32_t name, mesh, delta0, n_delta;
    float slider_min, slider_max;
    uint32_t key_name, key_index;
} BodyShape;

typedef struct BodyDelta {
    uint32_t point;
    float d[3];
} BodyDelta;

enum { BODY_SHADER_BODY = 0, BODY_SHADER_FACE = 1, BODY_SHADER_EYE = 2 };

typedef struct BodyMaterial {
    uint32_t name, shader, outline;
    uint32_t param0, n_params, tex0, n_tex, source;
} BodyMaterial;

typedef struct BodyParam {
    uint32_t name, kind;
    float v[4];
} BodyParam;

typedef struct BodyMatTex {
    uint32_t prop;
    int32_t texture;
    uint32_t tex_name, pad;
} BodyMatTex;

enum { BODY_TEX_SRGB = 1, BODY_TEX_MATERIAL = 2, BODY_TEX_IN_BLEND = 4 };

typedef struct BodyTexture {
    uint32_t name, file, width, height, channels, flags;
    uint64_t bytes;
} BodyTexture;

enum { BODY_ATTACH_EMPTY = 0, BODY_ATTACH_CAMERA = 1, BODY_ATTACH_LIGHT = 2 };
enum { BODY_PARENT_WORLD = 0, BODY_PARENT_ARMATURE = 1, BODY_PARENT_BONE = 2, BODY_PARENT_ATTACH = 3 };

typedef struct BodyAttach {
    uint32_t name, type, parent_kind;
    int32_t parent;
    float local[16], world_rest[16];
    uint32_t hide_render, hide_viewport, pad[2];
} BodyAttach;

enum {
    BODY_CLIP_LOOP = 1, BODY_CLIP_ROOT_MOTION = 2, BODY_CLIP_SHAPES = 4,
    BODY_CLIP_PART = 8, BODY_CLIP_RESAMPLED = 16
};

typedef struct BodyClip {
    uint32_t name, n_frames, end, flags;
    float fps;
    int32_t face_clip;
    uint32_t chan0, kmask0, n_dense, prop0, n_props, category;
    uint64_t dense0;
    uint32_t reserved[2];
} BodyClip;

typedef struct BodyClipProp { uint32_t clip, key, value; } BodyClipProp;

typedef struct BodyClipSet {
    uint32_t name;
    int32_t start, loop, end, once;
} BodyClipSet;

enum { BODY_ARRAY_F32 = 0, BODY_ARRAY_I32 = 1, BODY_ARRAY_U8 = 2 };

typedef struct BodyArray {
    uint32_t name, dtype, ndim, shape[4], pad;
    uint64_t offset, bytes;
} BodyArray;

typedef struct BodyPack {
    uint8_t *data;
    size_t size;
    const BodyHeader *header;
    const BodyInfo *info;
    const char *strings;            uint32_t strings_size;
    const BodyBone *bones;          uint32_t n_bones;
    const BodyMesh *meshes;         uint32_t n_meshes;
    const float *pt_pos;            uint32_t n_points;
    const uint16_t *pt_bone;
    const float *pt_wgt;
    const uint32_t *vt_point;       uint32_t n_verts;
    const uint32_t *tris;           uint32_t n_tris;
    const BodySlot *slots;          uint32_t n_slots;
    const BodyAttr *attrs;          uint32_t n_attrs;
    const uint8_t *attr_data;       uint64_t attr_data_size;
    const BodyShape *shapes;        uint32_t n_shapes;
    const BodyDelta *deltas;        uint32_t n_deltas;
    const BodyMaterial *materials;  uint32_t n_materials;
    const BodyParam *params;        uint32_t n_params;
    const BodyMatTex *mat_tex;      uint32_t n_mat_tex;
    const BodyTexture *textures;    uint32_t n_textures;
    const BodyAttach *attach;       uint32_t n_attach;
    const BodyClip *clips;          uint32_t n_clips;
    const int32_t *clip_chan;       uint32_t n_clip_chan;
    const uint8_t *clip_kmask;      uint32_t n_clip_kmask;
    const float *clip_const;        uint32_t n_const;
    const float *clip_dense;        uint64_t n_dense;
    const BodyClipProp *clip_props; uint32_t n_clip_props;
    const BodyClipSet *clip_sets;   uint32_t n_clip_sets;
    const BodyArray *arrays;        uint32_t n_arrays;
    const uint8_t *array_data;      uint64_t array_data_size;
    const char *settings;           uint32_t settings_size;
    float *rest_inv;
    uint32_t n_chan, max_infl;
    char dir[512];
} BodyPack;

typedef struct BodyFrame {
    uint32_t hidden_meshes; /* bit per mesh, runtime props only */
    float *chan;         /* n_chan */
    float *pose;         /* n_bones * 16 */
    float *deform;       /* n_bones * 16 */
    float *shaped;       /* n_points * 3 */
    float *pos;          /* n_points * 3 */
    float *attach;       /* n_attach * 16 */
    float arm_world[16];
} BodyFrame;

int body_load(BodyPack *pk, const char *path, char *err, size_t errlen);
int body_load_mem(BodyPack *pk, const uint8_t *buf, size_t len, const char *dir, int take_ownership,
                  char *err, size_t errlen);
void body_free(BodyPack *pk);

const char *body_str(const BodyPack *pk, uint32_t off);
int body_find_clip(const BodyPack *pk, const char *name);
int body_find_bone(const BodyPack *pk, const char *name);
int body_find_mesh(const BodyPack *pk, const char *name);
int body_find_attach(const BodyPack *pk, const char *name);
const BodyAttr *body_find_attr(const BodyPack *pk, int mesh, const char *name);
const BodyArray *body_find_array(const BodyPack *pk, const char *name);
const char *body_setting(const BodyPack *pk, const char *key, size_t *len);

int body_frame_init(BodyFrame *fr, const BodyPack *pk);
void body_frame_free(BodyFrame *fr);

void body_sample(const BodyPack *pk, int clip, double frame, float *chan);
void body_pose(const BodyPack *pk, BodyFrame *fr);
void body_skin_mesh(const BodyPack *pk, BodyFrame *fr, int mesh);
void body_skin(const BodyPack *pk, BodyFrame *fr);
void body_attach_world(const BodyPack *pk, BodyFrame *fr);
void body_bone_world(const BodyPack *pk, const BodyFrame *fr, int bone, float out[16]);

int body_texture_read(const char *path, uint32_t *w, uint32_t *h, uint32_t *flags, uint8_t *dst, size_t cap);
void body_mat4_inverse(const float m[16], float out[16]);
void body_mat4_mul(float out[16], const float a[16], const float b[16]);

#ifdef __cplusplus
}
#endif
#endif
