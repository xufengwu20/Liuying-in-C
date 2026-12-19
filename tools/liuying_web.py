"""Liuying RTEX -> lossless WebP, or validate and stage only public files."""
import argparse
import hashlib
import json
import shutil
import struct
from pathlib import Path

WEB = Path(__file__).resolve().parents[1] / "web"
BASE = WEB / "assets/liuying_runtime"
MANIFEST = BASE / "manifest.json"


def filespec(path):
    return dict(file=path.name, bytes=path.stat().st_size, sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def records():
    pack = (BASE / "Liuying.pack").read_bytes()
    magic, version, _, n, toc, size, digest = struct.unpack_from("<8s4IQ32s", pack)
    side = (BASE / "look.side").read_bytes()
    if (magic, version, size) != (b"ROBINPK\0", 1, len(pack)) or side[:8] != b"ROBINLK\0" or side[24:56] != digest:
        raise ValueError("pack/side mismatch")
    sections = {}
    for key, pos, length, count, stride in struct.iter_unpack("<16sQQII8x", pack[toc:toc+n*48]):
        sections[key.rstrip(b"\0")] = pack[pos:pos+length]
    strings = sections[b"strings"]
    for _, offset, w, h, c, flags, total in struct.iter_unpack("<6IQ", sections[b"textures"]):
        key = strings[offset:strings.index(0, offset)].decode()
        if key != f"textures/{Path(key).stem}.rtex" or c != 4 or total != 32+w*h*4:
            raise ValueError(key)
        yield key, w, h, flags & 1


def convert():
    from PIL import Image
    from convert_assets import read_rtex
    textures = {}
    for key, w, h, srgb in records():
        a, b, c, flags, raw = read_rtex(BASE/key)
        if (a, b, flags & 1) != (w, h, srgb):
            raise ValueError(key)
        dst = (BASE/key).with_suffix(".webp")
        img = Image.frombytes("RGBA", (w, h), raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        img.save(dst, "WEBP", lossless=True, exact=True, quality=85, method=4)
        with Image.open(dst) as dec:
            if dec.convert("RGBA").transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes() != raw:
                raise ValueError(f"RGBA round trip failed for {key}")
        info = filespec(dst)
        textures[key] = dict(name=dst.stem, rtex=key, webp=dst.relative_to(BASE).as_posix(),
                             width=w, height=h, channels=c, flags=flags, srgb=bool(srgb),
                             internal_format="SRGB8_ALPHA8" if srgb else "RGBA8", lossless=True,
                             row_order="top-to-bottom", webgl2_unpack_flip_y=True,
                             rtex_bytes=len(raw)+32, webp_bytes=info["bytes"], sha256=info["sha256"])
        print(key, info["bytes"], flush=True)
    manifest = dict(version=1, source_format="RTEX v1 RGBA8 bottom-row-first", row_order="top-to-bottom",
                    flipped_from_rtex=True, webgl2_upload=dict(unpack_flip_y=True, unpack_premultiply_alpha=False,
                    unpack_colorspace_conversion="NONE"), pack=filespec(BASE/"Liuying.pack"),
                    sidecar=filespec(BASE/"look.side"), textures=textures)
    MANIFEST.write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf8")


def stage(dest):
    m = json.loads(MANIFEST.read_text(encoding="utf8"))
    assets = [MANIFEST, BASE/"Liuying.pack", BASE/"look.side"]
    if m["pack"] != filespec(assets[1]) or m["sidecar"] != filespec(assets[2]):
        raise ValueError("Stale manifest. Run tools/liuying_web.py again.")
    for key, w, h, srgb in records():
        item = m["textures"][key]
        path = (BASE/key).with_suffix(".webp")
        if (item["webp"], item["width"], item["height"], item["srgb"], item["sha256"]) != (
                path.relative_to(BASE).as_posix(), w, h, bool(srgb), filespec(path)["sha256"]):
            raise ValueError(key)
        assets.append(path)
    if len(m["textures"]) != len(assets)-3:
        raise ValueError("Unexpected texture count")
    for src in assets + [WEB/n for n in ("index.html","app.js","style.css","manifest.webmanifest")]:
        target = dest/src.relative_to(WEB)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage", type=Path, help="Validate public assets and copy to a clean site directory")
    args = parser.parse_args()
    if args.stage:
        stage(args.stage)
    else:
        convert()
