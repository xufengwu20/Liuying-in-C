/* Static pack host, independent of the Robin motion controller. */
#include <SDL.h>
#include <SDL_opengl.h>
#include <stdio.h>
#include <math.h>
#include "draw_gl.h"
#include "static_pose.h"

static int capture(int w, int h, const char *file) {
    SDL_Surface *s = SDL_CreateRGBSurfaceWithFormat(0,w,h,24,SDL_PIXELFORMAT_BGR24);
    if (!s) return -1;
    glPixelStorei(GL_PACK_ALIGNMENT,4);
    glReadPixels(0,0,w,h,GL_BGR,GL_UNSIGNED_BYTE,s->pixels);
    unsigned char *buf = s->pixels;
    for (int y=0;y<h/2;y++) for (int x=0;x<s->pitch;x++) {
        int i=y*s->pitch+x, j=(h-1-y)*s->pitch+x;
        unsigned char tmp=buf[i]; buf[i]=buf[j]; buf[j]=tmp;
    }
    int rc=SDL_SaveBMP(s,file);
    SDL_FreeSurface(s);
    return rc;
}

int main(int argc,char **argv) {
    const char *path=argc>1?argv[1]:"web/assets/liuying/Liuying.pack";
    int test=argc>2 && !strcmp(argv[2],"--check");
    int w=960,h=900;
    char err[512]="";
    BodyPack pk={0}; BodyFrame fr={0}; DrawOrbit o={0}; DrawView v;
    SDL_Window *win=NULL; SDL_GLContext ctx=NULL; DrawGL *gl=NULL;
    int rc=1;
#define REQUIRE(x) do { if (!(x)) { fprintf(stderr,"%s: %s %s\n",#x,err,SDL_GetError()); goto done; } } while(0)
    REQUIRE(!body_load(&pk,path,err,sizeof err));
    REQUIRE(!body_frame_init(&fr,&pk));
    body_pose(&pk,&fr); body_skin(&pk,&fr); body_attach_world(&pk,&fr);
    double delta=0;
    for (size_t i=0;i<3ull*pk.n_points;i++) {
        REQUIRE(isfinite(fr.pos[i]));
        delta=fmax(delta,fabs(fr.pos[i]-pk.pt_pos[i]));
    }
    printf("%u points, %u triangles, %u bones, %u shapes, %u clips, max rest error %.8g\n",
        pk.n_points,pk.n_tris,pk.n_bones,pk.n_shapes,pk.n_clips,delta);
    REQUIRE(delta<0.0001);
    apply_static_pose(&pk,&fr);
    body_pose(&pk,&fr); body_skin(&pk,&fr); body_attach_world(&pk,&fr);
    REQUIRE(!SDL_Init(SDL_INIT_VIDEO));
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION,3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION,3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK,SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER,1);
    win=SDL_CreateWindow("Liuying | static preview",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,
                         w,h,SDL_WINDOW_OPENGL|SDL_WINDOW_RESIZABLE|(test?SDL_WINDOW_HIDDEN:0));
    REQUIRE(win);
    ctx=SDL_GL_CreateContext(win); REQUIRE(ctx);
    SDL_GL_GetDrawableSize(win,&w,&h);
    gl=draw_gl_create(&pk,NULL,0,w,h,ROBIN_GPU_AUTO,SDL_GL_GetProcAddress,err,sizeof err);
    REQUIRE(gl);
    REQUIRE(!draw_gl_upload_textures_rtex(gl,&pk,err,sizeof err));
    REQUIRE(!draw_orbit_fit(&pk,&fr,(double)w/h,&o));
    if (test && argc>4) {
        int id=body_find_attach(&pk,argv[4]);
        REQUIRE(id>=0);
        const float *g=fr.attach+16*id;
        for (int i=0;i<3;i++) o.center[i]=g[12+i]+0.075f*g[4+i];
        o.dist_full=argc>7 ? atof(argv[7]) : .42;
        o.base_yaw=argc>5 ? atof(argv[5]) : -1.57;
        o.pitch=argc>6 ? atof(argv[6]) : 0;
    }
    int dirty=1;
    for (;;) {
        REQUIRE(!draw_view_orbit(&pk,&o,(double)w/h,&v));
        REQUIRE(!draw_gl_frame(gl,&pk,&fr,&v,dirty));
        dirty=0;
        if (test) { REQUIRE(!capture(w,h,argc>3 ? argv[3] : "web/assets/liuying/preview.bmp")); REQUIRE(glGetError()==GL_NO_ERROR); break; }
        SDL_GL_SwapWindow(win);
        SDL_Event e;
        if (!SDL_WaitEvent(&e)) break;
        do {
            if (e.type==SDL_QUIT || (e.type==SDL_KEYDOWN && e.key.keysym.sym==SDLK_ESCAPE)) goto finish;
            if (e.type==SDL_KEYDOWN && e.key.keysym.sym==SDLK_HOME) draw_orbit_reset(&o);
            if (e.type==SDL_MOUSEMOTION && (e.motion.state & SDL_BUTTON_LMASK)) {
                o.yaw-=0.008f*e.motion.xrel; o.pitch+=0.008f*e.motion.yrel;
            }
            if (e.type==SDL_MOUSEWHEEL) o.zoom=fmaxf(0,fminf(1,o.zoom+0.08f*e.wheel.y));
            if (e.type==SDL_WINDOWEVENT && e.window.event==SDL_WINDOWEVENT_SIZE_CHANGED) {
                int x,y; SDL_GL_GetDrawableSize(win,&x,&y);
                if (x>0 && y>0) {
                    w=x;h=y;dirty=1;
                    REQUIRE(!draw_gl_resize(gl,w,h));
                    REQUIRE(!draw_orbit_fit(&pk,&fr,(double)w/h,&o));
                }
            }
        } while(SDL_PollEvent(&e));
    }
finish:
    rc=0;
done:
    if (gl) draw_gl_destroy(gl);
    if (ctx) SDL_GL_DeleteContext(ctx);
    if (win) SDL_DestroyWindow(win);
    SDL_Quit(); body_frame_free(&fr); body_free(&pk);
    return rc;
}

