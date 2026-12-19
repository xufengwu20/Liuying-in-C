/* Run from repo root. Missing data variants are in-memory views only. */
#include "live_app.h"
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

static char err[512];
static void local_point(float *out,const float *grip,const float *arm,const float *p) {
    float d[3];
    for(int i=0;i<3;i++) d[i]=arm[i]*p[0]+arm[4+i]*p[1]+arm[8+i]*p[2]+arm[12+i]-grip[12+i];
    for(int i=0;i<3;i++) out[i]=grip[4*i]*d[0]+grip[4*i+1]*d[1]+grip[4*i+2]*d[2];
}

static void check_static(BodyPack pk,const char *prop) {
    LiveApp a;
    assert(!live_app_init(&a,&pk,1,1,1.6,err,sizeof err));
    assert(!a.m && !a.pu && !live_app_gesture_count(&a));
    printf("static: %s\n",a.static_reason);
    assert(live_app_step(&a,.016,1.6) && a.pose_dirty);
    assert(!live_app_step(&a,.016,1.6));
    live_app_orbit_delta(&a,100,10);
    live_app_pan_delta(&a,8,10,720);
    live_app_zoom_delta(&a,2);
    live_app_resize(&a,1.25);
    assert(live_app_step(&a,.016,1.25) && !a.pose_dirty && a.cam.o.zoom>0 && a.cam.o.yaw!=0);
    for(int i=ROBIN_KEY_LEFT;i<=ROBIN_KEY_0;i++) {
        live_app_key(&a,i,0);
        if(i>=ROBIN_KEY_F1 && i<=ROBIN_KEY_F4) {
            assert(a.cam.easing);
            for(int n=0;n<5;n++) live_app_step(&a,.2,1.25);
            assert(!a.cam.easing && isfinite(a.view.cam[12]));
        }
    }
    assert(a.cam.o.zoom==0 && a.cam.o.yaw==0 && a.steps==0);
    if(prop) {
        int id=body_find_attach(&pk,prop);
        assert(id>=0 && pk.n_meshes==2);
        const BodyMesh *mesh=pk.meshes+1;
        int fixed=body_find_array(&pk,"static_pose_wxyz")!=NULL;
        if(fixed) {
            int child=body_find_attach(&pk,strcmp(prop,"Grip.R")==0?"Sword":"Device");
            assert(child>=0 && pk.attach[child].parent==id);
            int changes=0;
            for(unsigned i=0;i<pk.n_bones;i++) if(a.fr.chan[10*i+3]!=1.f) changes++;
            assert(changes==(strcmp(prop,"Grip.R")==0?16:15));
            float expected[16],hand[16];
            body_bone_world(&pk,&a.fr,pk.attach[id].parent,hand);
            body_mat4_mul(expected,hand,pk.attach[child].local);
            for(int k=0;k<16;k++) assert(fabsf(expected[k]-a.fr.attach[16*child+k])<1e-5f);
            printf("verified %d overrides and child transform, ",changes);
        }
        float old[16],*g=a.fr.attach+16*id;
        memcpy(old,g,sizeof old);
        size_t bytes=3*pk.n_points*sizeof(float);
        float *before=malloc(bytes); assert(before); memcpy(before,a.fr.pos,bytes);
        float *q=a.fr.chan+10*pk.attach[id].parent+3;
        q[0]=cosf(.35f); q[1]=sinf(.35f); q[2]=q[3]=0;
        body_pose(&pk,&a.fr); body_skin(&pk,&a.fr); body_attach_world(&pk,&a.fr);
        float maxerr=0,moved=0;
        for(unsigned j=mesh->point0;j<mesh->point0+mesh->n_points;j++) {
            float x[3],y[3];
            local_point(x,old,a.fr.arm_world,before+3*j);
            local_point(y,g,a.fr.arm_world,a.fr.pos+3*j);
            for(int k=0;k<3;k++) {
                maxerr=fmaxf(maxerr,fabsf(x[k]-y[k]));
                moved=fmaxf(moved,fabsf(a.fr.pos[3*j+k]-before[3*j+k]));
            }
        }
        printf("%s: %u points, peak axis movement %.6g, grip-local max error %.6g\n",prop,mesh->n_points,moved,maxerr);
        free(before);
        assert(moved>.01f && maxerr<.0001f);
    }
    live_app_key(&a,ROBIN_KEY_ESC,0); assert(a.closed);
    live_app_free(&a);
}
static void check_fallback(BodyPack pk) {
    LiveApp a;
    assert(!live_app_init(&a,&pk,1,1,1.6,err,sizeof err));
    assert(!a.m && a.baked.clip==0 && live_app_gesture_count(&a)==(int)pk.n_clips);
    assert(live_app_step(&a,.016,1.6));
    printf("baked fallback: %s\n",a.static_reason);
    live_app_free(&a);
}

static void check_baked(void) {
    BodyPack pk;
    LiveApp a;
    assert(!body_load(&pk,"web/assets/liuying_runtime/Liuying.pack",err,sizeof err));
    assert(pk.n_clips==3 && pk.n_meshes==3 && pk.n_textures==9);
    assert(!live_app_init(&a,&pk,0,1,1.6,err,sizeof err));
    assert(!a.m && a.baked.n_props==2 && a.baked.clip==0);
    int head=body_find_bone(&pk,"Bip001 Head");
    int f=body_find_bone(&pk,"\xe4\xba\xba\xe6\x8c\x87\xef\xbc\x91.R");
    int wrist=body_find_bone(&pk,"\xe6\x89\x8b\xe9\xa6\x96.R");
    assert(head>=0 && f>=0 && wrist>=0);
    float *q=a.fr.chan+10*f+3;
    float locked[4]; memcpy(locked,q,sizeof locked);
    assert(locked[0]<.99f && a.fr.hidden_meshes==4);
    for(int i=0;i<3;i++) assert(live_app_step(&a,.25,1.6));
    assert(fabs(a.baked.frame-22.5)<1e-5);
    assert(a.fr.chan[head*10+1]>.0039f && a.fr.chan[head*10+7]>1.009f);
    assert(a.fr.chan[pk.n_chan-2]>.009f && !memcmp(q,locked,sizeof locked));
    live_app_key(&a,ROBIN_KEY_SPACE,0);
    assert(live_app_step(&a,.1,1.6) && a.baked.frame==22.5);
    live_app_key(&a,ROBIN_KEY_3,0);
    assert(live_app_step(&a,.1,1.6) && q[0]>.99f && q[1]>.1f);
    live_app_key(&a,ROBIN_KEY_3,0);
    live_app_key(&a,ROBIN_KEY_2,0);
    assert(live_app_step(&a,0,1.6) && !a.fr.hidden_meshes && !memcmp(q,locked,sizeof locked));
    live_app_key(&a,ROBIN_KEY_1,0);
    assert(live_app_step(&a,0,1.6) && a.fr.hidden_meshes==2 && q[1]>.1f);
    live_app_key(&a,ROBIN_KEY_2,0);
    assert(live_app_step(&a,0,1.6) && a.fr.hidden_meshes==6);
    live_app_key(&a,ROBIN_KEY_1,0);
    live_app_key(&a,ROBIN_KEY_SPACE,0);
    for(int i=0;i<3;i++) live_app_step(&a,.25,1.6);
    assert(a.fr.chan[pk.n_bones*10+6]>.99f);
    for(int i=0;i<6;i++) live_app_step(&a,.25,1.6);
    assert(a.baked.frame==0 && a.fr.chan[pk.n_bones*10+6]==0);
    live_app_key(&a,ROBIN_KEY_RIGHT,0);
    assert(live_app_step(&a,.1,1.6) && a.baked.clip==1 && a.paused);
    assert(!live_app_step(&a,.1,1.6));
    assert(!pk.clips[1].n_dense && pk.clips[1].n_frames==1);
    for(int i=0;i<2;i++) {
        AccessoryInstance *p=a.baked.props+i;
        const BodyMesh *m=pk.meshes+p->mesh;
        for(unsigned j=m->point0;j<m->point0+m->n_points;j++)
            for(int k=0;k<3;k++) assert(fabsf(a.fr.pos[j*3+k]-pk.pt_pos[j*3+k])<1e-5f);
    }
    float local[16]; memcpy(local,a.baked.props[0].local,sizeof local);
    local[12]+=.04f;
    assert(!live_app_set_accessory(&a,0,body_find_attach(&pk,"Grip.L"),local,1,0));
    assert(live_app_step(&a,0,1.6));
    unsigned x=pk.meshes[1].point0*3;
    assert(fabsf(a.fr.pos[x]-pk.pt_pos[x])>.5f);
    assert(live_app_set_accessory(&a,4,0,NULL,1,1)<0 && live_app_play_clip(&a,3)<0);
    assert(!live_app_play_clip(&a,2));
    for(int i=0;i<2;i++) live_app_step(&a,.25,1.6);
    assert(fabs(a.fr.chan[wrist*10+3]-cos(.15))<1e-5);
    for(int i=0;i<2;i++) live_app_step(&a,.25,1.6);
    assert(a.paused && a.baked.frame==1 && !live_app_step(&a,.1,1.6));
    live_app_free(&a);
    pk.n_clips=0;
    assert(!live_app_init(&a,&pk,1,0,1.6,err,sizeof err));
    assert(a.baked.clip<0 && a.fr.hidden_meshes==4);
    live_app_key(&a,ROBIN_KEY_1,0);
    assert(live_app_step(&a,0,1.6) && a.fr.hidden_meshes==6 && a.fr.chan[f*10+3]==1);
    live_app_free(&a);
    body_free(&pk);
    puts("baked TRS, shapes, loop, sign, hold, prop transforms, grip and static switches passed");
}
int main(void) {
    check_baked();
    BodyPack pk;
    const char *packs[]={"liuying","liuying_grip","liuying_device","liuying_grip_fixed","liuying_device_fixed"};
    const char *props[]={NULL,"Grip.R","Grip.L","Grip.R","Grip.L"};
    for(int i=0;i<5;i++) {
        char path[128]; snprintf(path,sizeof path,"web/assets/%s/Liuying.pack",packs[i]);
        assert(!body_load(&pk,path,err,sizeof err));
        check_static(pk,props[i]); body_free(&pk);
    }
    assert(!body_load(&pk,"web/assets/textures_rtex/robin.pack",err,sizeof err));
    BodyPack sub=pk;
    sub.settings_size=0; check_fallback(sub);
    const char *missing[]={"point_part","spring_bone"};
    for(int i=0;i<2;i++) {
        sub=pk;
        const BodyArray *array=body_find_array(&pk,missing[i]); assert(array);
        BodyArray copy[128]; assert(pk.n_arrays<=128);
        memcpy(copy,pk.arrays,pk.n_arrays*sizeof *copy);
        copy[array-pk.arrays].name=0;
        sub.arrays=copy;
        printf("hide %s: ",missing[i]);
        check_fallback(sub);
    }
    LiveApp a;
    assert(!live_app_init(&a,&pk,1,1,1.6,err,sizeof err));
    assert(a.m && live_app_gesture_count(&a)>0);
    live_app_gesture_play(&a,0);
    for(int i=0;i<60;i++) assert(live_app_step(&a,1./60.,1.6));
    assert(a.steps==60);
    char title[512]; live_app_status_text(&a,title,sizeof title); puts(title);
    live_app_free(&a); body_free(&pk);
    return 0;
}

