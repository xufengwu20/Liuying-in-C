"""Build one offline Liuying pack with switchable props and baked clip fixtures."""
from pathlib import Path
import hashlib, json, math, shutil, struct

assets = Path(__file__).resolve().parents[1] / 'web/assets'
base = assets / 'liuying'
out = assets / 'liuying_runtime'
meta = json.loads((base/'source.json').read_text(encoding='utf8'))
bones, shapes = meta['bones'], meta['shapes']
nb, ns = len(bones), len(shapes)
stride = {}


def read(folder):
    raw = (folder/'Liuying.pack').read_bytes()
    magic, version, header, n, toc, length, digest = struct.unpack_from('<8s4IQ32s', raw)
    assert (magic, version, header, length) == (b'ROBINPK\0', 1, 64, len(raw))
    side = (folder/'look.side').read_bytes()
    assert side[24:56] == digest
    sections = {}
    for key, offset, size, count, step in struct.iter_unpack('<16sQQII8x', raw[toc:toc+48*n]):
        k = key.rstrip(b'\0').decode()
        assert stride.setdefault(k, step) == step and size == count*(step or 1)
        sections[k] = bytearray(raw[offset:offset+size])
    end = 64 + 4*len(sections['vt_point'])
    return sections, bytearray(side[64:end]), bytearray(side[end:])


data, tangents, normals = read(base)
assert not data['clips'] and not data['arrays']
body_sizes = {k:len(v) for k,v in data.items()}


def count(key):
    return len(data[key])//(stride[key] or 1)


def add(key, fmt, *args):
    data[key].extend(struct.pack('<'+fmt, *args))


def name(text):
    start = count('strings')
    data['strings'].extend(text.encode()+b'\0')
    return start


def pad(buf,n):
    buf.extend(bytes(-len(buf)%n))


def array(key, dtype, rows, cols, payload):
    assert len(payload)==4*rows*cols
    pad(data['array_data'],16)
    add('arrays','8IQQ',name(key),dtype,2,rows,cols,0,0,0,count('array_data'),len(payload))
    data['array_data'].extend(payload)


def transform(m, p):
    return [sum(m[4*j+i]*p[j] for j in range(3))+m[12+i] for i in range(3)]


def prop(index, folder, label):
    src, tan, normal = read(folder)
    cfg = json.loads((folder/'grip.json').read_text(encoding='utf8'))
    assert src['bones']==data['bones'] and src['meshes'][:body_sizes['meshes']]==data['meshes'][:body_sizes['meshes']]
    mesh, slot, material = count('meshes'), count('slots'), count('materials')
    p,v,t = count('pt_pos'),count('vt_point'),count('tris')
    grip = struct.unpack_from('<3Ii32f4I',src['attach'],body_sizes['attach'])
    child = count('attach')
    add('attach','3Ii32f4I',name(label),*grip[1:])
    assert grip[2]==3 and struct.unpack_from('<i',data['attach'],grip[3]*160+12)[0]==cfg['bone']
    q = [0.]*(4*nb)
    for key,values in cfg['quaternions'].items():
        i=bones.index(key)
        # Never overwrite wrist animation. Only lock finger rotations.
        if i!=cfg['bone']:
            assert '指' in key
            q[4*i:4*i+4]=values
    array(f'grip_{index}',0,nb,4,struct.pack(f'<{len(q)}f',*q))
    # Invert the uniform-scale bind placement to recover object-space coordinates.
    arm=struct.unpack_from('<16f',data['info'],32)
    bind=grip[20:36]
    local=bytearray()
    for point in struct.iter_unpack('<3f',src['pt_pos'][body_sizes['pt_pos']:]):
        world=transform(arm,point)
        xyz=[sum((world[k]-bind[12+k])*bind[4*j+k] for k in range(3)) /
             sum(bind[4*j+k]**2 for k in range(3)) for j in range(3)]
        assert math.dist(transform(bind,xyz),world)<1e-5
        local.extend(struct.pack('<3f',*xyz))
    array(f'prop_xyz_{index}',0,len(local)//12,3,local)
    for k in ('pt_pos','pt_bone','pt_wgt','vt_point','tris'):
        data[k].extend(src[k][body_sizes[k]:])
    tangents.extend(tan[body_sizes['vt_point']*4:])
    normals.extend(normal[body_sizes['pt_pos']:])
    for n,_,domain,kind,comps,num,offset in struct.iter_unpack('<6IQ',src['attrs'][body_sizes['attrs']:]):
        key=src['strings'][n:src['strings'].index(0,n)].decode()
        assert kind==0
        pad(data['attr_data'],16)
        add('attrs','6IQ',name(key),mesh,domain,kind,comps,num,count('attr_data'))
        data['attr_data'].extend(src['attr_data'][offset:offset+4*num*comps])
    token=name(label)
    rec=list(struct.unpack_from('<16I16f',src['meshes'],body_sizes['meshes']))
    rec[0],rec[1],rec[3],rec[5],rec[7]=token,p,v,t,slot
    add('meshes','16I16f',*rec)
    add('slots','7Ii',mesh,material,0,0,0,rec[6],token,-1)
    add('materials','8I',token,0,0,count('mat_params'),1,count('mat_tex'),1,token)
    add('mat_params','II4f',name('_BumpScale'),0,0,0,0,0)
    add('mat_tex','IiII',name('_MainTex'),texture,name('prop'),0)
    return struct.pack('<3i',mesh,child,int(index==0))


def clip(label, frames, fps, loop):
    """frames: dense rows of local TRS, shape values and final armature XYZ."""
    assert frames and 0<fps<=1000
    nc=10*nb+ns+3
    assert all(len(row)==nc and all(map(math.isfinite,row)) for row in frames)
    cols=list(zip(*frames))
    dense=[]
    mask=bytearray(nb+ns+1)
    chan0,kmask0,dense0=count('clip_chan'),count('clip_kmask'),count('clip_dense')
    constants={}
    for i,col in enumerate(cols):
        if min(col)==max(col):
            if col[0] not in constants:
                constants[col[0]]=count('clip_const')
                add('clip_const','f',col[0])
            code=-1-constants[col[0]]
        else:
            code=len(dense)
            dense.append(i)
        add('clip_chan','i',code)
        if code>=0 or col[0]!=rest[i]:
            mask[i//10 if i<nb*10 else min(nb+ns,i-9*nb)]=1
    for row in frames:
        add('clip_dense',f'{len(dense)}f',*(row[i] for i in dense))
    data['clip_kmask'].extend(mask)
    flags=int(loop) | (4 if any(mask[nb:nb+ns]) else 0) | (2 if mask[-1] else 0)
    add('clips','4Ifi6IQ2I',name(label),len(frames),len(frames)-1,flags,fps,-1,
        chan0,kmask0,len(dense),0,0,0,dense0,0,0)
    print(label,len(frames),'frames, dense columns',len(dense))


sword=assets/'liuying_grip_fixed'
device=assets/'liuying_device_fixed'
assert (sword/'textures/prop.rtex').read_bytes()==(device/'textures/prop.rtex').read_bytes()
texture=count('textures')
tex=struct.unpack_from('<6IQ',read(sword)[0]['textures'],body_sizes['textures'])
add('textures','6IQ',name('prop'),name('textures/prop.rtex'),*tex[2:])
array('accessories',1,2,3,prop(0,sword,'Sword')+prop(1,device,'Device'))
rest=[0,0,0,1,0,0,0,1,1,1]*nb+[0]*ns+list(struct.unpack_from('<3f',data['info'],16))
assert len(rest)==struct.unpack_from('<I',data['info'],8)[0]
blink=10*nb+shapes.index('まばたき')
finger=10*bones.index('人指１.R')
wrist=10*bones.index('手首.R')
head=10*bones.index('頭')
# Synthetic regression motion. No VMD or Robin animation data.
frames=[]
for i in range(90):
    t=2*math.pi*i/90
    row=rest.copy()
    for key,angle in [('手首.R',.44+.24*math.sin(t)),('手首.L',.20*math.sin(t)),('頭',.15*math.sin(t)),('人指１.R',.22*math.sin(t))]:
        j=10*bones.index(key)
        row[j+3:j+7]=[math.cos(angle/2),math.sin(angle/2),0,0]
    row[head+1]=.004*math.sin(t)
    row[head+7]=1+.01*math.sin(t)
    row[blink]=max(0,1-abs(i-45)/4)
    row[-2]+=.01*math.sin(t)
    frames.append(row)
clip('Grip_Test',frames,30,True)
clip('Single_Frame',[rest.copy()],30,False)
# Sign-flipped endpoint tests shortest-arc interpolation and non-loop end hold.
end=rest.copy()
end[wrist+3:wrist+7]=[-math.cos(.3),-math.sin(.3),0,0]
clip('Once_Test',[rest.copy(),end],1,False)
data['settings'].extend(b'\nplayback.mode = "baked"\n')
buf=bytearray(64+48*len(data))
for i,(k,part) in enumerate(data.items()):
    pad(buf,64)
    struct.pack_into('<16sQQII',buf,64+i*48,k.encode(),len(buf),len(part),count(k),stride[k])
    buf.extend(part)
pad(buf,64)
digest=hashlib.sha256(buf[64:]).digest()
struct.pack_into('<8s4IQ32s',buf,0,b'ROBINPK',1,64,len(data),64,len(buf),digest)
(out/'textures').mkdir(exist_ok=True,parents=True)
for path in (base/'textures').glob('*.rtex'):
    shutil.copyfile(path,out/'textures'/path.name)
shutil.copyfile(sword/'textures/prop.rtex',out/'textures/prop.rtex')
(out/'Liuying.pack').write_bytes(buf)
(out/'look.side').write_bytes(struct.pack('<8s4I32s8x',b'ROBINLK',1,count('vt_point'),count('pt_pos'),count('meshes'),digest)+tangents+normals)
print(out,len(buf))
