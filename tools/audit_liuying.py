"""Read PMX controls, Blender-generated bones and actual packed skin influences."""
import bpy, json, csv, struct, re
from pathlib import Path
from collections import Counter, defaultdict
from bl_ext.blender_org.mmd_tools.core import pmx

base=Path(__file__).resolve().parents[1]/'web/assets/liuying'
cfg=json.loads((base/'source.json').read_text(encoding='utf8'))
assert bpy.app.background and not bpy.data.filepath
src=cfg['source']
model=pmx.load(src)
bpy.ops.mmd_tools.import_model(filepath=src,types={'MESH','ARMATURE','MORPHS'},clean_model=False,scale=.08)
arm=next(o for o in bpy.context.scene.objects if o.type=='ARMATURE')
bones=arm.pose.bones
byname={b.name:i for i,b in enumerate(model.bones)}
print(len(model.bones),len(byname),len(bones))
print('unmatched',[(b.name,b.mmd_bone.name_j) for b in bones if b.mmd_bone.name_j not in byname and not b.name.startswith('_')][:20])
print('helpers',[(b.name,b.mmd_bone.name_j) for b in bones if b.name.startswith('_')][:4])
print('rigids',Counter(r.mode for r in model.rigids))
print('control',[(b.name,b.isControllable,b.visible) for b in model.bones[:15]])
rigid=defaultdict(set)
for r in model.rigids:
    rigid[r.bone].add(r.mode)
raw=(base/'Liuying.pack').read_bytes()
sections={}
for n,o,s,c,d in struct.iter_unpack('<16sQQII8x',raw[64:64+48*struct.unpack_from('<I',raw,16)[0]]):
    sections[n.rstrip(b'\0').decode()]=raw[o:o+s]
def indices(k,fmt):
    return (r[0] for r in struct.iter_unpack(fmt,sections[k]))
weighted=Counter(i for i,w in zip(indices('pt_bone','<H'),indices('pt_wgt','<f')) if i!=65535 and w>0)
rows=[]
for i,name in enumerate(cfg['bones']):
    b=bones[name]
    off,par=struct.unpack_from('<Ii',sections['bones'],i*176)
    packed=sections['strings'][off:].split(b'\0')[0].decode()
    assert packed==('Bip001 Head' if name=='頭' else name)
    jp=b.mmd_bone.name_j
    idx=byname.get(jp)
    srcbone=model.bones[idx] if idx is not None else None
    stem=re.sub(r'\.[LR]$','',name)
    if name.startswith('_dummy_'): role='Blender虚拟辅助'
    elif name.startswith('_shadow_'): role='Blender影子辅助'
    elif stem in ('操作中心','全ての親','センター','グルーブ','腰','両目','足IK親') or srcbone.isIK: role='根与IK等控制'
    elif stem in ('上半身','上半身2','下半身','首','頭','肩','腕','ひじ','手首','足','ひざ','足首','つま先','目') or '指' in stem: role='主运动与手指眼睛'
    elif rigid[idx] & {1,2}: role='物理驱动候选'
    elif srcbone.additionalTransform is not None or re.search('補助|キャンセル|捩|肩[PC]|足先EX|D$',stem): role='联动扭转与辅助'
    else: role='其他待核对'
    rows.append([i,packed,name,par,idx,jp,role,weighted[i],','.join(map(str,sorted(rigid[idx]))) if srcbone else '',
                 *([int(srcbone.isControllable),int(srcbone.visible),int(srcbone.isMovable),int(srcbone.isRotatable),int(srcbone.isIK),srcbone.additionalTransform] if srcbone else ['']*6)])
assert len(set(r[4] for r in rows if r[4] is not None))==len(model.bones)
with (base/'bones_798.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['pack索引','pack名称','Blender名称','父骨索引','PMX索引','VMD日文名','用途建议','直接影响点数','刚体模式','可控制','可见','可移动','可旋转','IK','附加变换源PMX索引与比例'])
    writer.writerows(rows)
print(Counter(r[6] for r in rows),len(weighted))
print([r[2] for r in rows if r[6]=='其他待核对'])
