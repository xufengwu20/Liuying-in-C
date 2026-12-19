"""Run in py_tools after the Blender export."""
from pathlib import Path
import json,struct
from PIL import Image
from convert_assets import read_rtex

out=Path(__file__).resolve().parents[1]/'web/assets/liuying'
(out/'textures').mkdir(exist_ok=True)
info=json.loads((out/'source.json').read_text(encoding='utf8'))
for i,path in enumerate(info['images']):
    with Image.open(path) as image:
        rgba=image.convert('RGBA')
    w,h=rgba.size
    dst=out/f'textures/t{i:02}.rtex'
    dst.write_bytes(struct.pack('<4s5I8x',b'RTEX',1,w,h,4,1)+rgba.transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes())
    a,b,c,flags,raw=read_rtex(dst)
    assert (a,b,c,flags)==(w,h,4,1)
    assert Image.frombytes('RGBA',(w,h),raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes()==rgba.tobytes()
    print(dst.name,w,h)
