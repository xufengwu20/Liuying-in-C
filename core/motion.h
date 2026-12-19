/* motion.h: fixed-60Hz live character motion player (clip transitions, springs, IK, face/look layers). */
#ifndef ROBIN_MOTION_H
#define ROBIN_MOTION_H

#include "body.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct MotionConfig {
    int springs, feet, keep_out, adapt;
    double adapt_max_s, step_min_m, cooldown_s, interrupt_end_max_s;
    int max_catchup;
    uint32_t seed;
} MotionConfig;

typedef struct Motion Motion;

enum {
    MOTION_STARTED = 0, MOTION_QUEUED = 1, MOTION_BUSY = 2,
    MOTION_COOLDOWN = 3, MOTION_NONE = 4, MOTION_UNKNOWN = -1, MOTION_FULL = -2
};

enum { MOTION_IDLE = 0, MOTION_START = 1, MOTION_LOOP = 2, MOTION_END = 3, MOTION_ONCE = 4 };

typedef struct MotionStatus {
    int phase;
    const char *set;
    int clip;
    double frame, prev_frame;
    int blending;
    double blend_w;
    int blend_ticks, queued;
    long long tick;
    double alpha, look_w, look_yaw, look_pitch, cooldown_left;
    int seam, lock[2];
    long long dropped_ticks;
    double face_w, blink_scale;
    int body_blinks;
    double eye_open;
} MotionStatus;

typedef struct MotionLimits {
    double head_yaw, head_pitch, head_speed;
    double eye_yaw, eye_pitch, eye_speed;
    double ground_m, interrupt_max_s;
} MotionLimits;

void motion_config_default(MotionConfig *c);
Motion *motion_create(const BodyPack *pk, const MotionConfig *cfg, char *err, size_t errlen);
void motion_destroy(Motion *m);
void motion_step(Motion *m, double dt, BodyFrame *out);

int motion_request(Motion *m, const char *set, double hold_s);
int motion_request_mood(Motion *m, const char *mood, double hold_s);
void motion_release(Motion *m);
void motion_idle(Motion *m);
double motion_interrupt(Motion *m);

int motion_face(Motion *m, const char *clip, double in_s, double out_s);
int motion_blink(Motion *m);
void motion_mouth(Motion *m, const float *values, int speaking);
void motion_look_at(Motion *m, const float *world_point);

void motion_status(const Motion *m, MotionStatus *st);
void motion_limits(const Motion *m, MotionLimits *lim);
int motion_set_count(const Motion *m);
const char *motion_set_name(const Motion *m, int i);

#ifdef __cplusplus
}
#endif
#endif
