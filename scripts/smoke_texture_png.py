#!/usr/bin/env python3
"""Test the installed texture writer with a synthetic camera, image and plane.

Run with pixi run --locked python scripts/smoke_texture_png.py.
Use --texrecon PATH to check a staged build before installing it.
"""
import argparse
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile
import zlib

import cv2
import numpy as np


def make_scene(root):
    images = root / "images"
    images.mkdir()
    y, x = np.ogrid[:512, :512]
    rgb = np.empty((512, 512, 3), dtype=np.uint8)
    rgb[:, :, 0] = (x // 3 + y // 7) % 256
    rgb[:, :, 1] = (x // 7 + y // 3) % 256
    rgb[:, :, 2] = 40 + 120 * ((x // 32 + y // 32) % 2)
    if not cv2.imwrite(str(images / "plane.png"), rgb):
        raise RuntimeError("Failed to write fixture image")
    (images / "plane.cam").write_text("0 0 0 1 0 0 0 1 0 0 0 1\n1 0 0 1 0.5 0.5\n")
    (root / "plane.ply").write_text("""ply
format ascii 1.0
element vertex 4
property float x
property float y
property float z
element face 2
property list uchar int vertex_indices
end_header
-2 -2 5
2 -2 5
2 2 5
-2 2 5
3 0 2 1
3 0 3 2
""")


def check_png(data):
    # Decoders often ignore a second IEND, so inspect the chunk boundaries too.
    if not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise AssertionError("Invalid PNG signature")
    offset = 8
    while offset + 12 <= len(data):
        length = int.from_bytes(data[offset:offset + 4], "big")
        end = offset + length + 12
        chunk = data[offset + 4:end - 4]
        if end > len(data) or zlib.crc32(chunk) != int.from_bytes(data[end - 4:end], "big"):
            raise AssertionError("Invalid PNG chunk length or checksum")
        if chunk[:4] == b"IEND":
            if length or end != len(data):
                raise AssertionError("Expected a single IEND with no trailing data")
            return
        offset = end
    raise AssertionError("Missing IEND")


def texture(binary, root, level):
    output = root / (level or "default")
    output.mkdir()
    env = os.environ.copy()
    env.pop("ODM_TEXTURE_PNG_LEVEL", None)
    if level is not None:
        env["ODM_TEXTURE_PNG_LEVEL"] = level
    result = subprocess.run(
        [str(binary), str(root / "images"), str(root / "plane.ply"), str(output / "model"),
         "--max_texture_size=512", "--num_threads=1", "--no_intermediate_results"],
        cwd=output, env=env, capture_output=True, text=True, timeout=60,
    )
    if result.returncode:
        raise RuntimeError(result.stdout + result.stderr)
    atlas, = output.glob("*.png")
    raw = atlas.read_bytes()
    check_png(raw)
    pixels = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
    if pixels is None or pixels.dtype != np.uint8 or pixels.shape != (512, 512, 3) or pixels.std() == 0:
        raise AssertionError("Expected a nonempty RGB texture")
    return raw, pixels, (output / "model.obj").read_bytes(), (output / "model.mtl").read_bytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    name = "texrecon.exe" if os.name == "nt" else "texrecon"
    default = Path(__file__).resolve().parents[1] / "SuperBuild" / "install" / "bin" / name
    parser.add_argument("--texrecon", type=Path, default=default)
    binary = parser.parse_args().texrecon.resolve()
    with tempfile.TemporaryDirectory(prefix="odm-png-") as tmp:
        root = Path(tmp)
        make_scene(root)
        results = {level: texture(binary, root, level) for level in (None, "1", "6", "invalid")}
        expected = "1" if sys.platform == "darwin" and platform.machine() == "arm64" else "6"
        if results["1"][0] == results["6"][0]:
            raise AssertionError("Compression override had no effect")
        for level in (None, "invalid"):
            if results[level][0] != results[expected][0]:
                raise AssertionError(f"Expected PNG level {expected} for {level!r}")
        for _, pixels, obj, mtl in results.values():
            np.testing.assert_array_equal(pixels, results[None][1])
            if (obj, mtl) != results[None][2:]:
                raise AssertionError("Changing compression changed OBJ or MTL output")
    print(f"Texture PNG smoke passed (default level {expected}, identical RGB, OBJ and MTL, one IEND)")


if __name__ == "__main__":
    main()
