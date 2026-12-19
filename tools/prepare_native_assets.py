"""Stage and verify this repository's native assets. Run with Python -B."""
import filecmp
import json
import struct
import sys
from pathlib import Path

sys.dont_write_bytecode = True
from PIL import Image
from convert_assets import export_to_rtex, read_rtex

ROOT = Path(__file__).resolve().parents[1] / "web" / "assets"
OUT = ROOT / "textures_rtex"


def check(ok, label):
    if not ok:
        raise ValueError(f"Asset check failed: {label}")


def texture_records():
    data = (ROOT / "robin.pack").read_bytes()
    magic, version, header, count, toc, size, _ = struct.unpack_from("<8s4IQ32s", data)
    check((magic, version, header, size) == (b"ROBINPK\0", 1, 64, len(data)), "pack header")
    check(toc % 8 == 0 and toc + count * 48 <= size, "TOC")
    sections = {}
    for i in range(count):
        name, off, length, n, stride = struct.unpack_from("<16sQQII", data, toc + i * 48)
        name = name.rstrip(b"\0").decode()
        check(name not in sections and off % 64 == 0 and off + length <= size
              and length == n * (stride or 1), name)
        sections[name] = memoryview(data)[off:off + length]
    strings = bytes(sections["strings"])
    records = {}
    for _, f, w, h, ch, flags, total in struct.iter_unpack("<6IQ", sections["textures"]):
        path = strings[f:strings.index(b"\0", f)].decode()
        check(path not in records, path)
        records[path] = (w, h, ch, flags & 1, total)
    return records


def main():
    manifest = json.loads((ROOT / "manifest.json").read_text(encoding="utf-8"))
    textures = manifest["textures"]
    records = texture_records()
    check(records.keys() == textures.keys() and records, "texture list")
    check(manifest["flipped_from_rtex"] is True, "row order")
    for path, item in textures.items():
        stem = Path(path).stem
        check(path == item["rtex"] == f"textures/{stem}.rtex"
              and item["webp"] == f"textures/{stem}.webp", path)
        w, h, ch, flags, total = records[path]
        check((w, h, ch, flags, total) == (item["width"], item["height"], 4,
              item["flags"], 32 + w*h*4) and total == item["rtex_bytes"], path)
        with Image.open(ROOT / item["webp"]) as image:
            check(image.size == (w, h), path)

    if OUT.exists():
        print("Existing output: verification only.")
    else:
        OUT.mkdir()
        if export_to_rtex(ROOT, OUT):
            raise RuntimeError("Conversion failed")
    for name in ("robin.pack", "look.side"):
        check(filecmp.cmp(ROOT / name, OUT / name, shallow=False), name)
    for path, item in textures.items():
        w, h, ch, flags, pixels = read_rtex(OUT / path)
        check((w, h, ch, flags, len(pixels) + 32) == records[path], path)
        with Image.open(ROOT / item["webp"]) as image:
            restored = Image.frombytes("RGBA", (w, h), pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
            check(restored.tobytes() == image.convert("RGBA").tobytes(), path)
    print(f"Verified pack, sidecar and {len(records)} RTEX files including all RGBA pixels.")


if __name__ == "__main__":
    main()
