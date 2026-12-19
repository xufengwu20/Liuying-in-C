/* Internal implementation included by live_app.c. No IK or spring dependency. */
#ifndef ROBIN_BAKED_PLAYER_H
#define ROBIN_BAKED_PLAYER_H

static const float *baked_matrix(const BodyPack *pk, const char *key, unsigned rows, unsigned cols) {
    const BodyArray *a = body_find_array(pk,key);
    if (!a || a->dtype != BODY_ARRAY_F32 || a->ndim != 2 ||
        a->shape[0] != rows || a->shape[1] != cols) return NULL;
    return (const float *)(pk->array_data+a->offset);
}

static int baked_init(LiveApp *a, char *err, size_t len) {
    const BodyPack *pk=a->pk;
    BakedPlayer *b=&a->baked;
    if (pk->n_clips) {
        b->clip=0;
        b->next=malloc(pk->n_chan*sizeof(float));
        if (!b->next) goto oom;
    }
    const BodyArray *list=body_find_array(pk,"accessories");
    if (!list) return 0;
    if (list->dtype!=BODY_ARRAY_I32 || list->ndim!=2 || list->shape[1]!=3 || list->shape[0]>32) goto invalid;
    b->n_props=(int)list->shape[0];
    if (!b->n_props) return 0;
    b->props=calloc(b->n_props,sizeof *b->props);
    if (!b->props) goto oom;
    for (int i=0;i<b->n_props;i++) {
        int32_t row[3];
        memcpy(row,pk->array_data+list->offset+12*i,sizeof row);
        if ((uint32_t)row[0]>=pk->n_meshes || (uint32_t)row[0]>=32 ||
            (uint32_t)row[1]>=pk->n_attach || (b->prop_meshes & (1u<<row[0]))) goto invalid;
        const BodyAttach *child=pk->attach+row[1];
        if (child->parent_kind!=BODY_PARENT_ATTACH) goto invalid;
        AccessoryInstance *p=&b->props[i];
        p->mesh=row[0]; p->attach=child->parent; p->visible=!!row[2]; p->lock_fingers=1;
        b->prop_meshes |= 1u<<p->mesh;
        memcpy(p->local,child->local,sizeof p->local);
        char key[40];
        snprintf(key,sizeof key,"prop_xyz_%d",i);
        p->xyz=baked_matrix(pk,key,pk->meshes[p->mesh].n_points,3);
        if (!p->xyz) goto invalid;
        snprintf(key,sizeof key,"grip_%d",i);
        p->finger_pose=baked_matrix(pk,key,pk->n_bones,4);
    }
    return 0;
invalid:
    set_err(err,len,"invalid accessory mesh, attach or coordinates"); return -1;
oom:
    set_err(err,len,"out of memory"); return -1;
}

int live_app_set_accessory(LiveApp *a,int index,int attach,const float *local,int visible,int lock_fingers) {
    if (!a || !a->pk || a->m || (unsigned)index>=(unsigned)a->baked.n_props ||
        (unsigned)attach>=a->pk->n_attach) return -1;
    AccessoryInstance *p=a->baked.props+index;
    if (local) {
        for (int i=0;i<16;i++) if (!isfinite(local[i])) return -1;
        memmove(p->local,local,sizeof p->local);
    }
    p->attach=attach; p->visible=!!visible; p->lock_fingers=!!lock_fingers;
    a->dirty=a->repose=1;
    return 0;
}

int live_app_play_clip(LiveApp *a,int clip) {
    if (!a || !a->pk || a->m || (unsigned)clip>=a->pk->n_clips) return -1;
    a->baked.clip=a->sel=clip; a->baked.frame=0;
    a->paused=0; a->dirty=a->repose=1;
    return 0;
}

static void baked_normalize(float *q) {
    float n=sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    if (!(n>1e-10f) || !isfinite(n)) { q[0]=1; q[1]=q[2]=q[3]=0; return; }
    for (int j=0;j<4;j++) q[j]/=n;
}

static unsigned baked_last(const BodyClip *c) {
    return c->end && c->end<c->n_frames ? c->end : c->n_frames-1;
}

/* Sample exact frame endpoints via the pack reader, then shortest-arc NLERP. */
static void baked_sample(LiveApp *a,BodyFrame *fr,double dt) {
    const BodyPack *pk=a->pk;
    BakedPlayer *b=&a->baked;
    float *x=fr->chan,*y=b->next;
    if (b->clip<0) {
        memset(x,0,pk->n_chan*sizeof(float));
        for (unsigned i=0;i<pk->n_bones;i++) {
            float *p=x+10*i;
            p[3]=p[7]=p[8]=p[9]=1;
        }
        memcpy(x+pk->n_chan-3,pk->info->rest_loc,3*sizeof(float));
        apply_static_pose(pk,fr);
    } else {
        const BodyClip *c=&pk->clips[b->clip];
        unsigned last=baked_last(c);
        int loop=(c->flags&BODY_CLIP_LOOP)!=0;
        b->frame+=dt*(c->fps>0?c->fps:30.0);
        if (loop) b->frame=fmod(b->frame,last+1.0);
        else if (b->frame>=last) { b->frame=last; a->paused=1; }
        unsigned f=(unsigned)b->frame, next=f<last?f+1:(loop?0:last);
        float t=(float)(b->frame-f);
        body_sample(pk,b->clip,f,x);
        body_sample(pk,b->clip,next,y);
        for (unsigned i=0;i<pk->n_bones;i++) {
            float *q=x+10*i+3,*r=y+10*i+3;
            baked_normalize(q); baked_normalize(r);
            if (q[0]*r[0]+q[1]*r[1]+q[2]*r[2]+q[3]*r[3]<0)
                for (int j=0;j<4;j++) r[j]=-r[j];
        }
        for (unsigned i=0;i<pk->n_chan;i++) x[i]+=t*(y[i]-x[i]);
        for (unsigned i=0;i<pk->n_bones;i++) baked_normalize(x+10*i+3);
    }
    expression_apply(a,x+10*pk->n_bones);
    fr->hidden_meshes=0;
    for (int i=0;i<b->n_props;i++) {
        const AccessoryInstance *p=b->props+i;
        if (!p->visible) { fr->hidden_meshes|=1u<<p->mesh; continue; }
        if (!p->lock_fingers || !p->finger_pose) continue;
        for (unsigned j=0;j<pk->n_bones;j++) {
            const float *q=p->finger_pose+4*j;
            float n=q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3];
            if (fabsf(n-1)<1e-4f) memcpy(x+10*j+3,q,4*sizeof(float));
        }
    }
    body_pose(pk,fr);
    live_place(a,fr,1);
    body_attach_world(pk,fr);
    for (unsigned i=0;i<pk->n_meshes;i++)
        if (i>=32 || !(b->prop_meshes&(1u<<i))) body_skin_mesh(pk,fr,(int)i);
    if (!b->n_props) return;
    float inv[16];
    body_mat4_inverse(fr->arm_world,inv);
    for (int i=0;i<b->n_props;i++) {
        const AccessoryInstance *p=b->props+i;
        const BodyMesh *mesh=pk->meshes+p->mesh;
        float world[16],matrix[16];
        body_mat4_mul(world,fr->attach+16*p->attach,p->local);
        body_mat4_mul(matrix,inv,world);
        /* Keep hidden geometry finite and camera framing stable across toggles. */
        for (unsigned j=0;j<mesh->n_points;j++)
            m4f_pt(fr->pos+3*(mesh->point0+j),matrix,p->xyz+3*j);
    }
}
#endif
