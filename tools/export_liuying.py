import bpy, numpy as np, struct, json
from pathlib import Path
from mathutils import Matrix, Vector
root=Path(__file__).resolve().parents[1]
src=next((Path.home()/'Downloads').glob('*52cc060e67d20048a369c56b1e8c7f38/**/*3.0.pmx'))
if not bpy.app.background or bpy.data.filepath:
    raise RuntimeError('Use a fresh Blender background process with --factory-startup')
bpy.ops.wm.read_factory_settings(use_empty=True)
import addon_utils
addon_utils.enable('bl_ext.blender_org.mmd_tools',default_set=False)
print(bpy.ops.mmd_tools.import_model(filepath=str(src),types={'MESH','ARMATURE','MORPHS'},clean_model=False,scale=.08))
obj=next(o for o in bpy.context.scene.objects if o.type=='MESH')
arm=next(o for o in bpy.context.scene.objects if o.type=='ARMATURE')
me=obj.data
print(obj.name, obj.matrix_world,arm.matrix_world,len(me.vertices),len(me.polygons),len(arm.data.bones),len(me.shape_keys.key_blocks),list(me.uv_layers.keys()))
import hashlib
out=root/'web/assets/liuying'
out.mkdir(exist_ok=True)
ref=(root/'web/assets/robin.pack').read_bytes()
sections={}
strides={}
def reference(name):
    off,size,_=sections[name]
    return ref[off:off+size]
for i in range(struct.unpack_from('<I',ref,16)[0]):
    n,o,s,c,d=struct.unpack_from('<16sQQII',ref,64+i*48)
    n=n.rstrip(b'\0').decode()
    sections[n]=(o,s,c)
    strides[n]=d
data={k:bytearray() for k in sections}
def push(k,fmt,*args):
    data[k].extend(struct.pack('<'+fmt,*args))
def pad(a,n):
    a.extend(bytes(-len(a)%n))
names={}
def name(s):
    if s not in names:
        names[s]=len(data['strings'])
        data['strings'].extend(s.encode()+b'\0')
    return names[s]
name('')
def flat(m):
    return np.asarray(m,dtype='f').T.flatten()
def values(seq,key,n,dtype='f'):
    v=np.empty(len(seq)*n,dtype=dtype)
    seq.foreach_get(key,v)
    return v.reshape(-1,n)
# Blender world (X, Y, Z) -> pack armature (X, Z, -Y).
rot=Matrix(((1,0,0,0),(0,0,1,0),(0,-1,0,0),(0,0,0,1)))
assert obj.matrix_world==arm.matrix_world==Matrix.Identity(4)
xyz=values(me.vertices,'co',3)
lo,hi=xyz[:,2].min(),xyz[:,2].max()
ry=np.frombuffer(reference('pt_pos'),'<f4').reshape(-1,3)[:,1]
scale=float((ry.max()-ry.min())/(hi-lo))
shift=float(ry.min()-lo*scale)
def positions(arr):
    result=arr[:,[0,2,1]]*scale
    result[:,1]+=shift
    result[:,2]*=-1
    return result
points=positions(xyz)
data['pt_pos'].extend(points.tobytes())
bones=list(arm.data.bones)
ids={b.name:i for i,b in enumerate(bones)}
rests=[]
for i,b in enumerate(bones):
    parent=ids[b.parent.name] if b.parent else -1
    assert parent<i
    rest=rot@b.matrix_local
    rest.translation=rest.translation*scale+Vector((0,shift,0))
    rel=rests[parent].inverted()@rest if parent>=0 else rest
    rests.append(rest)
    tail=(rot.to_3x3()@b.tail_local)*scale+Vector((0,shift,0))
    push('bones','IiIf40f',name('Bip001 Head' if b.name=='頭' else b.name),parent,
         16|int(b.use_connect),b.length*scale,*flat(rest),*flat(rel),*rest.translation,*tail,0,0)
weights=[]
for v in me.vertices:
    row=[(ids[obj.vertex_groups[g.group].name],g.weight) for g in v.groups if g.weight>0 and obj.vertex_groups[g.group].name in ids]
    weights.append(row)
K=max(len(row) for row in weights)
assert 0<K<=64
for row in weights:
    tot=sum(w for _,w in row)
    push('pt_bone',f'{K}H',*[i for i,_ in row],*([65535]*(K-len(row))))
    push('pt_wgt',f'{K}f',*[w/tot for _,w in row],*([0]*(K-len(row))))
strides.update(pt_bone=K*2,pt_wgt=K*4)
keys=list(me.shape_keys.key_blocks)[1:]
for i,key in enumerate(keys,1):
    delta=positions(values(key.data,'co',3))-points
    idx=np.flatnonzero(np.any(delta!=0,axis=1))
    push('shapes','4I2f2I',name(key.name),0,len(data['shape_delta'])//16,len(idx),
         key.slider_min,key.slider_max,name(me.shape_keys.name),i)
    for j in idx:
        push('shape_delta','I3f',j,*delta[j])
nc=len(bones)*10+len(keys)+3
data['info']=bytearray(reference('info'))
struct.pack_into('<II',data['info'],4,K,nc)
me.calc_loop_triangles()
me.calc_tangents(uvmap=me.uv_layers[0].name)
nv=len(me.loops)
def vectors(arr):
    return np.ascontiguousarray(arr[:,[0,2,1]]*[1,1,-1],dtype='<f4')
norm=vectors(values(me.corner_normals,'vector',3))
tan=np.column_stack((vectors(values(me.loops,'tangent',3)),values(me.loops,'bitangent_sign',1)))
uv=values(me.uv_layers[0].data,'uv',2)
data['vt_point'].extend(values(me.loops,'vertex_index',1,'i').tobytes())
tint=np.ones((nv,4),dtype='f')
triangles=values(me.loop_triangles,'loops',3,'i')
mids=values(me.loop_triangles,'material_index',1,'i').ravel()
# Keep source assignments in a separate map for the renderer's 16-material limit.
groups={}
images={}
materials=[]
for i,m in enumerate(me.materials):
    tex={n.name:Path(bpy.path.abspath(n.image.filepath)) for n in m.node_tree.nodes if n.type=='TEX_IMAGE' and n.image}
    for path in tex.values():
        if path not in images:
            images[path]=len(images)
    refs=tuple(sorted((k,images[p]) for k,p in tex.items()))
    alpha=m.mmd_material.alpha
    key=(refs,alpha<1 or m.name=='表情')
    groups.setdefault(key,[]).append(i)
    tint[triangles[mids==i],3]=alpha
    materials.append(dict(name=m.name,alpha=alpha,diffuse=list(m.mmd_material.diffuse_color),textures=dict(refs)))
print('material groups',len(groups),'textures',len(images),'weights',K,'unweighted',sum(not r for r in weights))
assert len(groups)<=16
for p,i in images.items():
    assert p.is_file()
    w,h=next(n.image.size[:] for m in me.materials for n in m.node_tree.nodes if n.type=='TEX_IMAGE' and n.image and Path(bpy.path.abspath(n.image.filepath))==p)
    push('textures','6IQ',name(p.stem),name(f'textures/t{i:02}.rtex'),w,h,4,3,32+w*h*4)
for j,((refs,blend),indices) in enumerate(groups.items()):
    start=len(data['tris'])//12
    for i in indices:
        tr=triangles[mids==i]
        materials[i].update(group=j,tri0=len(data['tris'])//12,count=len(tr))
        data['tris'].extend(tr.tobytes())
    label=name('+'.join(materials[i]['name'] for i in indices))
    push('slots','7Ii',0,j,0,j,start,len(data['tris'])//12-start,label,-1)
    push('materials','8I',label,2 if blend else 0,0,len(data['mat_params'])//24,1,len(data['mat_tex'])//16,len(refs),label)
    push('mat_params','II4f',name('_BumpScale'),0,0,0,0,0)
    for prop,ti in refs:
        push('mat_tex','IiII',name('_MainTex' if prop=='mmd_base_tex' else prop),ti,name(list(images)[ti].stem),0)
for key,arr in [('normal',norm),('UV0',uv),('u_etint',tint)]:
    pad(data['attr_data'],16)
    push('attrs','6IQ',name(key),0,1,0,arr.shape[1],nv,len(data['attr_data']))
    data['attr_data'].extend(arr.tobytes())
push('meshes','16I16f',name(obj.name),0,len(points),0,nv,0,len(triangles),0,len(groups),0,len(keys),
     name(me.shape_keys.name),0,len(groups),0,0,*flat(Matrix.Identity(4)))
# Copy only the reference camera and camera-relative light transforms.
for record in struct.iter_unpack('<3Ii32f4I',reference('attach')):
    label=reference('strings')[record[0]:].split(b'\0')[0].decode()
    if label in ('ZZZ_Camera','ZZZ_KeyLight'):
        push('attach','3Ii32f4I',name(label),record[1],record[2],0 if record[2]==3 else -1,*record[4:])
# body_attach_world uses the bone tail; shift back to the wrist joint.
arm_world=Matrix(np.frombuffer(reference('info'),'<f4',16,32).reshape(4,4).T)
for side in ('L','R'):
    idx=ids['手首.'+side]
    local=Matrix.Translation((0,-bones[idx].length*scale,0))
    push('attach','3Ii32f4I',name('Grip.'+side),0,2,idx,*flat(local),*flat(arm_world@rests[idx]),0,0,0,0)
data['settings'].extend(b''.join(l for l in reference('settings').splitlines(True) if l.startswith((b'camera.ZZZ_Camera ',b'light.ZZZ_KeyLight '))))
buf=bytearray(64+48*len(data))
for i,(key,part) in enumerate(data.items()):
    pad(buf,64)
    stride=strides[key]
    assert len(part)%(stride or 1)==0
    struct.pack_into('<16sQQII',buf,64+48*i,key.encode(),len(buf),len(part),len(part)//(stride or 1),stride)
    buf.extend(part)
pad(buf,64)
digest=hashlib.sha256(buf[64:]).digest()
struct.pack_into('<8s4IQ32s',buf,0,b'ROBINPK',1,64,len(data),64,len(buf),digest)
(out/'Liuying.pack').write_bytes(buf)
(out/'look.side').write_bytes(struct.pack('<8s4I32s8x',b'ROBINLK',1,nv,len(points),1,digest)+tan.tobytes()+vectors(values(me.vertices,'normal',3)).tobytes())
report=dict(source=str(src),scale=scale,shift=shift,materials=materials,images=[str(p) for p in images],
            bones=[b.name for b in bones],shapes=[k.name for k in keys],accessories=[p.name for p in src.parent.glob('*.pmx') if p!=src])
(out/'source.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print('Exported',len(buf),scale,shift)

# Save props separately, without the body or any pose assignment.
bpy.ops.wm.read_factory_settings(use_empty=True)
addon_utils.enable('bl_ext.blender_org.mmd_tools',default_set=False)
for prop in report['accessories']:
    result=bpy.ops.mmd_tools.import_model(filepath=str(src.parent/prop),types={'MESH','ARMATURE','MORPHS'},scale=.08,clean_model=False)
    assert 'FINISHED' in result
props=[(ob.name,len(ob.data.vertices)) for ob in bpy.context.scene.objects if ob.type=='MESH']
print('Separate props',props)
assert len(props)==2
bpy.ops.file.pack_all()
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(out/'accessories.blend'),compress=True)
