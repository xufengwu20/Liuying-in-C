/* draw_gl.h: Universal adaptive OpenGL 3.3 Core / OpenGL ES 3.0 / WebGL2 renderer for Robin. */
#ifndef ROBIN_DRAW_GL_H
#define ROBIN_DRAW_GL_H

#include <stddef.h>
#include <stdint.h>

#include "geom.h"
#include "gpu_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct DrawGL DrawGL;
typedef void *(*RobinGlGetProc)(const char *name);

DrawGL *draw_gl_create(const BodyPack *pk, const uint8_t *look_side_buf, size_t look_side_len,
                       int width, int height, RobinGpuTier tier, RobinGlGetProc gl_loader,
                       char *err, size_t errlen);
void draw_gl_destroy(DrawGL *d);

int  draw_gl_upload_textures_rtex(DrawGL *d, const BodyPack *pk, char *err, size_t errlen);
void draw_gl_set_texture_rgba(DrawGL *d, int tex_idx, int w, int h, int is_srgb, const uint8_t *rgba);
void draw_gl_bind_tex_for_upload(DrawGL *d, int tex_idx);
void draw_gl_finish_tex_upload(DrawGL *d, int tex_idx);
void draw_gl_set_external_tex(DrawGL *d, int tex_idx, uint32_t gl_tex_id);

int  draw_gl_resize(DrawGL *d, int width, int height);
int  draw_gl_set_tier(DrawGL *d, RobinGpuTier tier);

/* Renders one frame. When pose_dirty == 0 and light is unchanged, skips CPU geometry,
 * dynamic VBO upload, and the shadow pass (0% CPU geometry / 0% shadow cost when paused). */
int  draw_gl_frame(DrawGL *d, const BodyPack *pk, const BodyFrame *fr, const DrawView *v, int pose_dirty);

const RobinGpuCaps    *draw_gl_caps(const DrawGL *d);
const RobinGpuProfile *draw_gl_profile(const DrawGL *d);

#ifdef __cplusplus
}
#endif
#endif /* ROBIN_DRAW_GL_H */
