from pathlib import Path
import struct, shutil
from PIL import Image
from convert_assets import read_rtex
assets=Path(__file__).resolve().parents[1]/'web/assets'
for folder in ('liuying_grip_fixed','liuying_device_fixed'):
    out=assets/folder
    if not (out/'prop.png').exists():
        continue
    dest=out/'textures'
    dest.mkdir(exist_ok=True)
    for src in (assets/'liuying/textures').glob('t*.rtex'):
        shutil.copyfile(src,dest/src.name)
    with Image.open(out/'prop.png') as im:
        rgba=im.convert('RGBA').transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    path=dest/'prop.rtex'
    path.write_bytes(struct.pack('<4s5I8x',b'RTEX',1,*rgba.size,4,1)+rgba.tobytes())
    assert read_rtex(path)==(*rgba.size,4,1,rgba.tobytes())
    print(folder,rgba.size)
