"""Blender background export. Append a rigid mesh without changing the body pack."""
import bpy, hashlib, json, struct, sys
import numpy as np
from pathlib import Path
from mathutils import Matrix, Vector

base=Path(__file__).resolve().parents[1]/'web/assets/liuying'
assert bpy.app.background and Path(bpy.data.filepath).resolve()==base/'accessories.blend'
cfg=json.loads((base/'source.json').read_text(encoding='utf8'))
device='--device' in sys.argv
out=base.parent/('liuying_device_fixed' if device else 'liuying_grip_fixed')
out.mkdir(exist_ok=True)
obj=bpy.data.objects['萨姆变身器_mesh' if device else '武器_mesh']
grip='Grip.L' if device else 'Grip.R'
me=obj.data
raw=(base/'Liuying.pack').read_bytes()
side=(base/'look.side').read_bytes()
assert side[24:56]==raw[32:64]
data={}
stride={}
for n,o,s,c,d in struct.iter_unpack('<16sQQII8x',raw[64:64+48*struct.unpack_from('<I',raw,16)[0]]):
    k=n.rstrip(b'\0').decode()
    data[k]=bytearray(raw[o:o+s])
    stride[k]=d

def count(k):
    return len(data[k])//(stride[k] or 1)
def add(k,fmt,*args):
    data[k].extend(struct.pack('<'+fmt,*args))
def string(i):
    return data['strings'][i:data['strings'].index(0,i)].decode()
def name(text):
    i=count('strings')
    data['strings'].extend(text.encode()+b'\0')
    return i
def mat(v):
    return Matrix(np.array(v).reshape(4,4).T)
def pad(a,n):
    a.extend(bytes(-len(a)%n))

record=next(r for r in struct.iter_unpack('<3Ii32f4I',data['attach']) if string(r[0])==grip)
assert record[2]==2
bone=record[3]
world=mat(struct.unpack_from('<16f',data['info'],32))
rest=world.inverted()@mat(record[20:36])
# Construct a palm frame from the wrist, middle MCP and the thumb side.
from math import radians, degrees
from mathutils import Quaternion
suffix='.L' if device else '.R'
def joint(label):
    i=cfg['bones'].index(label+suffix)
    return i,mat(struct.unpack_from('<16f',data['bones'],176*i+16))
assert joint('手首')[0]==bone
wrist=joint('手首')[1]
length=struct.unpack_from('<f',data['bones'],176*bone+12)[0]
parent=wrist@Matrix.Translation((0,length,0))@mat(record[4:20])
assert max(abs(v) for row in parent-rest for v in row)<1e-5
D=(joint('中指１')[1].translation-wrist.translation).normalized()
A=joint('人指１')[1].translation-joint('小指１')[1].translation
A=(A-D*A.dot(D)).normalized()
P=D.cross(A).normalized()*(1 if device else -1)
assert P.dot(joint('親指１')[1].translation-wrist.translation)>0
def palm(d,p,a):
    return D*d+P*p+A*a

# Measure only the solid body, excluding device wings. Stations in Blender units.
coords=np.array([(obj.matrix_world@v.co)[:] for v in me.vertices])
if device:
    coords=coords[np.unique([i for f in me.polygons if f.material_index==0 for i in f.vertices])]
    stations=(.202,.264)
    target=wrist.translation+palm(.070,.065,-.043)
    face=-P
    along=(A+.23*D+.09*P).normalized()
    curls={'人指':(18,40,30),'中指':(10,40,34),'薬指':(10,39,31),'小指':(18,39,32)}
    thumb=[(.005,.029,.032),(.018,.017,.001),(.019,.012,-.014)]
else:
    stations=(.145,.215)
    target=wrist.translation+palm(.068,.031,.001)
    face=P*.45+D*.89
    along=(A+.10*D).normalized()
    curls={'人指':(62,79,47),'中指':(70,77,42),'薬指':(65,78,45),'小指':(54,73,39)}
    thumb=[(.023,.034,.012),(.020,.004,-.009),(.018,-.002,-.017)]
def station(z):
    points=coords[np.abs(coords[:,2]-z)<.006]
    assert len(points)>2
    center=(points.min(0)+points.max(0))/2
    return Vector((*center[:2],z))
low,high=map(station,stations)
pivot=(low+high)*.5
def frame(z,y):
    z=z.normalized()
    x=y.cross(z).normalized()
    return Matrix((x,z.cross(x),z)).transposed()
source=frame(high-low,Vector((0,1,0)))
rotation=frame(along,face)@source.transposed()
placement=Matrix.Translation(target)@rotation.to_4x4()@Matrix.Scale(cfg['scale'],4)@Matrix.Translation(-pivot)
local=parent.inverted()@placement
xform=parent@local@obj.matrix_world
assert (parent@local@pivot-target).length<1e-6
def col(matrix):
    return np.array(matrix,dtype='f').T.flatten().tolist()
attach_id=next(i for i,r in enumerate(struct.iter_unpack('<3Ii32f4I',data['attach'])) if string(r[0])==grip)
add('attach','3Ii32f4I',name('Device' if device else 'Sword'),0,3,attach_id,*col(local),*col(world@placement),0,0,0,0)
# Bone-local deltas only. No change to the stored rest matrices or weights.
pose=np.zeros((count('bones'),4),dtype='<f4')
angles={}
def override(label,rotation):
    i,b=joint(label)
    q=b.to_quaternion()
    pose[i]=(q.inverted()@rotation@q).normalized()[:]
    angles[label+suffix]=round(degrees(rotation.angle),2)
for finger,values in curls.items():
    for digit,angle in zip('１２３',values):
        override(finger+digit,Quaternion(D.cross(P).normalized(),radians(angle)))
acc=Quaternion()
for digit,direction in zip('０１２',thumb):
    label='親指'+digit
    i,b=joint(label)
    axis=b.to_3x3()@Vector((0,1,0))
    delta=axis.rotation_difference(acc.inverted()@palm(*direction).normalized())
    override(label,delta)
    acc=acc@delta
if not device:
    override('手首',Quaternion(P,radians(29))@Quaternion(D,radians(-17)))
pad(data['array_data'],16)
add('arrays','8IQQ',name('static_pose_wxyz'),0,2,len(pose),4,0,0,0,len(data['array_data']),pose.nbytes)
data['array_data'].extend(pose.tobytes())
(out/'grip.json').write_text(json.dumps(dict(grip=grip,bone=bone,pivot=pivot[:],axis=source.col[2][:],
    local=col(local),angles=angles,quaternions={cfg['bones'][i]:q.tolist() for i,q in enumerate(pose) if q.any()}),
    ensure_ascii=False,indent=2),encoding='utf8')
# Retain split normals from the PMX. Rebuild UV tangents in the transformed frame.
normal_matrix=xform.to_3x3().inverted().transposed()
normals=[(normal_matrix@n.vector).normalized()[:] for n in me.corner_normals]
me.transform(xform)
me.normals_split_custom_set(normals)
me.update()
me.calc_loop_triangles()
me.calc_tangents()
def array(seq,key,n,dtype='f'):
    a=np.empty((len(seq),n),dtype=dtype)
    seq.foreach_get(key,a.ravel())
    return a
p,v,t,m=count('pt_pos'),count('vt_point'),count('tris'),count('meshes')
slot,mi,ti=count('slots'),count('materials'),count('textures')
nv,npnt,nt=len(me.loops),len(me.vertices),len(me.loop_triangles)
K=stride['pt_bone']//2
label=name(obj.name)
data['pt_pos'].extend(array(me.vertices,'co',3).tobytes())
data['pt_bone'].extend(struct.pack(f'<{K}H',bone,*([65535]*(K-1)))*npnt)
data['pt_wgt'].extend(struct.pack(f'<{K}f',1,*([0]*(K-1)))*npnt)
data['vt_point'].extend(array(me.loops,'vertex_index',1,'i').tobytes())
data['tris'].extend(array(me.loop_triangles,'loops',3,'i').tobytes())
for key,arr in [('normal',array(me.corner_normals,'vector',3)),('UV0',array(me.uv_layers[0].data,'uv',2))]:
    pad(data['attr_data'],16)
    add('attrs','6IQ',name(key),m,1,0,arr.shape[1],nv,len(data['attr_data']))
    data['attr_data'].extend(arr.tobytes())
add('meshes','16I16f',label,p,npnt,v,nv,t,nt,slot,1,count('shapes'),0,0,0,1,0,0,*np.eye(4).flatten())
add('slots','7Ii',m,mi,0,0,0,nt,label,-1)
add('materials','8I',label,0,0,count('mat_params'),1,count('mat_tex'),1,label)
add('mat_params','II4f',name('_BumpScale'),0,0,0,0,0)
tex=me.materials[0].node_tree.nodes['mmd_base_tex'].image
assert all(x.node_tree.nodes['mmd_base_tex'].image==tex for x in me.materials)
w,h=tex.size
add('textures','6IQ',name(tex.name),name('textures/prop.rtex'),w,h,4,3,32+w*h*4)
add('mat_tex','IiII',name('_MainTex'),ti,name(tex.name),0)
(out/'prop.png').write_bytes(tex.packed_file.data)
buf=bytearray(64+48*len(data))
for i,(k,payload) in enumerate(data.items()):
    pad(buf,64)
    struct.pack_into('<16sQQII',buf,64+i*48,k.encode(),len(buf),len(payload),count(k),stride[k])
    buf.extend(payload)
pad(buf,64)
digest=hashlib.sha256(buf[64:]).digest()
struct.pack_into('<8s4IQ32s',buf,0,b'ROBINPK',1,64,len(data),64,len(buf),digest)
(out/'Liuying.pack').write_bytes(buf)
tan=np.column_stack((array(me.loops,'tangent',3),array(me.loops,'bitangent_sign',1)))
(out/'look.side').write_bytes(struct.pack('<8s4I32s8x',b'ROBINLK',1,v+nv,p+npnt,m+1,digest)
    +side[64:64+16*v]+tan.tobytes()+side[64+16*v:]+array(me.vertices,'normal',3).tobytes())
print(grip,bone,target,nt,tex.name,tex.size[:])


# Check posed skin against the prop in the same armature space.
from mathutils.bvhtree import BVHTree
from collections import Counter
def check_contact():
    rest_mats=[]
    posed=[]
    for i in range(len(pose)):
        parent_id=struct.unpack_from('<i',data['bones'],176*i+4)[0]
        bind=mat(struct.unpack_from('<16f',data['bones'],176*i+16))
        rel=mat(struct.unpack_from('<16f',data['bones'],176*i+80))
        delta=Quaternion(pose[i]).to_matrix().to_4x4() if pose[i].any() else Matrix.Identity(4)
        posed.append((posed[parent_id]@rel if parent_id>=0 else rel)@delta)
        rest_mats.append(posed[-1]@bind.inverted())
    transforms=np.array(rest_mats+[Matrix.Identity(4)])
    ids=np.frombuffer(data['pt_bone'],'<u2').reshape(-1,K).astype(int)
    ids[ids==65535]=-1
    weights=np.frombuffer(data['pt_wgt'],'<f4').reshape(-1,K)
    xyz=np.frombuffer(data['pt_pos'],'<f4').reshape(-1,3)
    skinned=np.einsum('nk,nkij,nj->ni',weights,transforms[ids],np.column_stack((xyz,np.ones(len(xyz)))))[:,:3]
    vt=np.frombuffer(data['vt_point'],'<u4')
    tris=np.frombuffer(data['tris'],'<u4').reshape(-1,3)
    faces=vt[tris[:t]]
    prop_faces=vt[v+tris[t:]]
    body=BVHTree.FromPolygons(skinned[:p],faces,all_triangles=True)
    prop=BVHTree.FromPolygons(skinned[p:],prop_faces,all_triangles=True)
    hits=body.overlap(prop)
    primary=ids[np.arange(p),np.argmax(weights[:p],axis=1)]
    base=posed[bone]@wrist.inverted()
    pa=np.array([base.to_3x3()@x for x in (D,P,A)])
    co=(skinned-np.array(base@wrist.translation))@pa.T*1000
    for ix in sorted(set(primary[faces[j,0]] for j,k in hits)):
        tri=[j for j,k in hits if primary[faces[j,0]]==ix]
        pts=co[faces[tri]].reshape(-1,3)
        print(cfg['bones'][ix],pts.min(0).round(),pts.max(0).round())
    print('gap',[(cfg['bones'][ix],round(1000*min(prop.find_nearest(x)[3] for x in skinned[:p][primary==ix]),2)) for ix in [bone]+[i for i,q in enumerate(pose) if q.any() and i!=bone] if (primary==ix).any()])
    assert not hits, f'{len(hits)} body/prop intersections detected'
    print('Overlap',len(hits),Counter(cfg['bones'][primary[faces[j,0]]] for j,k in hits))
check_contact()
