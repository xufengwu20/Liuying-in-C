#ifndef ROBIN_STATIC_POSE_H
#define ROBIN_STATIC_POSE_H
#include "body.h"
#include <string.h>
#include <math.h>

/* Optional static-only override. Zero rows leave the existing channel alone. */
static inline void apply_static_pose(const BodyPack *pk, BodyFrame *fr) {
    const BodyArray *a = body_find_array(pk, "static_pose_wxyz");
    if (!a || a->dtype != BODY_ARRAY_F32 || a->ndim != 2 ||
        a->shape[0] != pk->n_bones || a->shape[1] != 4) return;
    for (uint32_t i=0; i<pk->n_bones; ++i) {
        float q[4];
        memcpy(q, pk->array_data + a->offset + 16ull*i, sizeof q);
        float n = q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3];
        if (fabsf(n-1.f)<1e-4f) memcpy(fr->chan + 10*i + 3, q, sizeof q);
    }
}
#endif
