/* Run from the repository root. Only the in-memory clip count changes. */
#include "live_app.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void check(BodyPack pk) {
    LiveApp a;
    char err[512];
    assert(!live_app_init(&a,&pk,0,1,1.6,err,sizeof err));
    assert(a.expression.available && !a.expression.target);
    assert(live_app_expression(&a,-1)<0 && live_app_expression(&a,6)<0);
    if (pk.n_clips) {
        assert(!live_app_expression(&a,1));
        assert(live_app_step(&a,.1,1.6) && a.baked.frame>0);
        assert(!live_app_expression(&a,0));
        live_app_step(&a,.21,1.6);
    }
    a.paused=1;
    a.dirty=a.repose=1;
    live_app_step(&a,.01,1.6);
    size_t bytes=pk.n_points*3*sizeof(float);
    float *baseline=malloc(bytes), *channels=malloc(pk.n_chan*sizeof(float));
    assert(baseline && channels);
    memcpy(baseline,a.fr.pos,bytes);
    memcpy(channels,a.fr.chan,pk.n_chan*sizeof(float));
    double frame=a.baked.frame;
    for (int i=1;i<6;i++) {
        assert(!live_app_expression(&a,i));
        assert(live_app_step(&a,.1,1.6) && a.pose_dirty);
        assert(fabsf(a.expression.mix[i]-.5f)<1e-5f);
        assert(live_app_step(&a,.1,1.6) && a.expression.mix[i]==1);
        assert(memcmp(baseline,a.fr.pos,bytes));
        assert(!memcmp(channels,a.fr.chan,10*pk.n_bones*sizeof(float)));
        for (unsigned j=0;j<pk.n_points*3;j++) assert(isfinite(a.fr.pos[j]));
        assert(!live_app_expression(&a,0));
        assert(live_app_step(&a,.2,1.6));
        assert(!memcmp(baseline,a.fr.pos,bytes));
        assert(!memcmp(channels,a.fr.chan,pk.n_chan*sizeof(float)));
    }
    for (int i=0;i<24;i++) {
        live_app_expression(&a,i%6);
        live_app_key(&a,ROBIN_KEY_1+i%3,0);
        live_app_step(&a,.03,1.6);
    }
    live_app_expression(&a,0);
    live_app_step(&a,.2,1.6);
    assert(a.baked.frame==frame && !memcmp(baseline,a.fr.pos,bytes));
    assert(!a.expression.remaining && !live_app_step(&a,.01,1.6));
    free(baseline);
    free(channels);
    live_app_free(&a);
    printf("PASS expressions (%u clips)\n",pk.n_clips);
}

int main(void) {
    BodyPack pk;
    char err[512];
    assert(!body_load(&pk,"web/assets/liuying_runtime/Liuying.pack",err,sizeof err));
    check(pk);
    pk.n_clips=0;
    check(pk);
    body_free(&pk);
    return 0;
}
