/* rmath.h: Shared inline 3D math (float/double) and minimal JSON setting helpers for core/. */
#ifndef ROBIN_RMATH_H
#define ROBIN_RMATH_H

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "body.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline float r_clampf(float x, float lo, float hi) { return !(x >= lo) ? lo : (x > hi ? hi : x); }
static inline double r_clampd(double x, double lo, double hi) { return !(x >= lo) ? lo : (x > hi ? hi : x); }

/* float3 helpers */
static inline float v3f_dot(const float a[3], const float b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}
static inline void v3f_cross(float o[3], const float a[3], const float b[3]) {
    float x = a[1]*b[2] - a[2]*b[1], y = a[2]*b[0] - a[0]*b[2], z = a[0]*b[1] - a[1]*b[0];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline float v3f_norm(float v[3]) {
    float l = sqrtf(v3f_dot(v, v));
    if (l > 1e-35f) { v[0] /= l; v[1] /= l; v[2] /= l; } else { v[0] = v[1] = v[2] = 0.0f; }
    return l;
}
static inline float v3f_norm_mul(float v[3]) {
    float l2 = v3f_dot(v, v);
    if (l2 > 1e-35f) { float inv = 1.0f / sqrtf(l2); v[0] *= inv; v[1] *= inv; v[2] *= inv; return sqrtf(l2); }
    v[0] = v[1] = v[2] = 0.0f;
    return 0.0f;
}

/* double3 helpers */
static inline double v3d_dot(const double a[3], const double b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}
static inline void v3d_cross(double o[3], const double a[3], const double b[3]) {
    double x = a[1]*b[2] - a[2]*b[1], y = a[2]*b[0] - a[0]*b[2], z = a[0]*b[1] - a[1]*b[0];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline double v3d_len(const double v[3]) { return sqrt(v3d_dot(v, v)); }
static inline double v3d_norm(double v[3]) {
    double l = v3d_len(v);
    if (l > 1e-12) { double inv = 1.0 / l; v[0] *= inv; v[1] *= inv; v[2] *= inv; }
    else { v[0] = v[1] = v[2] = 0.0; }
    return l;
}

/* column-major 4x4 float helpers */
static inline void m4f_ident(float m[16]) {
    memset(m, 0, sizeof(float) * 16);
    m[0] = m[5] = m[10] = m[15] = 1.0f;
}
static inline void m4f_pt(float o[3], const float m[16], const float p[3]) {
    float x = p[0], y = p[1], z = p[2];
    o[0] = m[0]*x + m[4]*y + m[8]*z + m[12];
    o[1] = m[1]*x + m[5]*y + m[9]*z + m[13];
    o[2] = m[2]*x + m[6]*y + m[10]*z + m[14];
}
static inline void m4f_vec(float o[3], const float m[16], const float v[3]) {
    float x = v[0], y = v[1], z = v[2];
    o[0] = m[0]*x + m[4]*y + m[8]*z;
    o[1] = m[1]*x + m[5]*y + m[9]*z;
    o[2] = m[2]*x + m[6]*y + m[10]*z;
}

/* Minimal JSON number/array extractor for BodyPack settings */
static inline int rjson_num(const char *s, size_t n, const char *field, int idx, double *out) {
    const char *p = s, *end = s + n;
    if (field) {
        size_t fl = strlen(field);
        for (; p < end; p++) {
            if (*p == '"' && (size_t)(end - p) > fl + 2 && !memcmp(p + 1, field, fl) && p[1 + fl] == '"') {
                p += fl + 2;
                while (p < end && (*p == ' ' || *p == '\t' || *p == ':')) p++;
                break;
            }
        }
        if (p >= end) return -1;
    }
    if (idx >= 0) {
        while (p < end && *p != '[') p++;
        if (p >= end) return -1;
        p++;
        for (int i = 0; i < idx; i++) {
            while (p < end && *p != ',' && *p != ']') p++;
            if (p >= end || *p != ',') return -1;
            p++;
        }
    }
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) p++;
    if (p >= end) return -1;
    char buf[64];
    size_t k = 0;
    while (p + k < end && k + 1 < sizeof buf && strchr("0123456789+-eE.", p[k])) { buf[k] = p[k]; k++; }
    buf[k] = 0;
    if (!k) return -1;
    char *ep = NULL;
    double v = strtod(buf, &ep);
    if (ep == buf) return -1;
    *out = v;
    return 0;
}

static inline double rsetting_num(const BodyPack *pk, const char *key, const char *field, int idx, double def) {
    size_t len = 0;
    const char *s = body_setting(pk, key, &len);
    double v = def;
    return (s && rjson_num(s, len, field, idx, &v) == 0) ? v : def;
}

#endif /* ROBIN_RMATH_H */
