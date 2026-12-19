/* pupil.h: eye squash-on-blink and idle glance driver layered over Motion. */
#ifndef PUPIL_H
#define PUPIL_H

#include <stddef.h>
#include "motion.h"

typedef struct Pupil Pupil;

Pupil *pupil_create(const BodyPack *pk, const Motion *m, int squash, int glance, char *err, size_t errlen);
void pupil_destroy(Pupil *p);
void pupil_step(Pupil *p, Motion *m, double dt, BodyFrame *out);

#endif
