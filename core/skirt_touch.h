/* skirt_touch.h: local skirt displacement around resting hands and forearms. */
#ifndef SKIRT_TOUCH_H
#define SKIRT_TOUCH_H

#include <stddef.h>
#include <stdint.h>
#include "body.h"

typedef struct SkirtTouch SkirtTouch;

SkirtTouch *skirt_touch_create(const BodyPack *pk, char *err, size_t errlen);
void skirt_touch_free(SkirtTouch *st);
int skirt_touch_forearm(SkirtTouch *st, int on);
void skirt_touch_apply(SkirtTouch *st, const BodyPack *pk, BodyFrame *fr, double dt);
int skirt_touch_points(const SkirtTouch *st, const uint32_t **pts, const float **disp);

#endif
