/* geom.h: portable pure-C11 CPU geometry, material/slot packing, FrameCB/shadow math, orbit camera. */
#ifndef ROBIN_GEOM_H
#define ROBIN_GEOM_H

#include <stddef.h>
#include <stdint.h>
#include "body.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct DrawView {
    float cam[16];        /* camera world matrix (Blender camera object) */
    float tan_half_y;     /* tan(vertical FOV / 2) */
    float clip_near;      /* near clip distance */
    float light[3];       /* world direction toward key light (+Z of sun) */
    float time;           /* seconds (Body_2 matcap zone 3 scroll) */
    int floor;            /* 1: draw floor */
    float floor_z;        /* world height of floor top (rest sole height) */
} DrawView;

typedef struct DrawOrbit {
    float center[3], face[3];
    float dist_full, dist_face, base_yaw, sole_z;
    float yaw, pitch, zoom, pan[2];
} DrawOrbit;

typedef struct FrameCB {
    float view[16], proj[16], arm[16], camw[16], shadow[16];
    float cam_pos[4], cam_z[4], light[4], hx[4], hy[4], hz[4], misc[4], sh[4], sh2[4], floor[4];
} FrameCB;

typedef struct MatCB {
    float color[4], f0[4], f1[4], f2[4];
    float shallow[5][4], shadow[5][4], spec[5][4], emis[5][4], outline[5][4];
    float p1[5][4], p2[5][4], mct[5][4], mcr[5][4], mcp[5][4];
    float face_hl[4], diffuse_light[4], shade_ratio[4];
} MatCB;

#ifndef __cplusplus
_Static_assert(sizeof(FrameCB) == 480, "FrameCB layout");
_Static_assert(sizeof(MatCB) == 912, "MatCB layout");
#endif

enum { CULL_NONE = 0, CULL_BACK = 1, CULL_FRONT = 2 };

typedef struct SlotDraw {
    int mesh, material, pass, shader;
    uint32_t index_start, index_count;
    int32_t base_vertex;
    int cull, eye, tex[9];
} SlotDraw;

typedef struct Geom {
    uint32_t n_points, n_verts, n_polys, n_corners;
    uint32_t *poly_off, *poly_pt, *poly_vt;
    int32_t *onb, *ref;
    float *oc, *rest_fc, *cw;
    int8_t *rest_tan_w;
    uint32_t *pc_off, *pc_c, *pv_off, *pv_v;
} Geom;

typedef struct GeomScene {
    Geom g;
    MatCB mats[16];
    int n_mats;
    SlotDraw slots[32];
    int n_slots;
    float sun_tan_half, shadow_radius;
    int head_attach;
} GeomScene;

int geom_scene_init(GeomScene *sc, const BodyPack *pk, const uint8_t *look_side_buf,
                    size_t look_side_len, char *err, size_t errlen);
void geom_scene_free(GeomScene *sc);
void geom_scene_build_vb(GeomScene *sc, const BodyPack *pk, const BodyFrame *fr,
                         float *out_13f_per_vert);
void geom_pack_static_vb(const BodyPack *pk, float *out_16f_per_vert);
uint32_t geom_count_shell_indices(const BodyPack *pk);
void geom_pack_shell_ib(const BodyPack *pk, uint32_t *out_indices);
void geom_fill_frame_cb(const GeomScene *sc, const BodyPack *pk, const BodyFrame *fr,
                        const DrawView *v, int width, int height, int shadow_size,
                        int gl_clip_space, FrameCB *out);

int draw_orbit_fit(const BodyPack *pk, const BodyFrame *fr, double aspect, DrawOrbit *o);
void draw_orbit_reset(DrawOrbit *o);
int draw_view_orbit(const BodyPack *pk, const DrawOrbit *o, double aspect, DrawView *v);

#ifdef __cplusplus
}
#endif
#endif
