#!/usr/bin/env python3
"""Verify CPU vs Metal on an RGB seam shared by two camera views."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile

import cv2
import numpy as np


def make_scene(root):
    images = root / "images"
    images.mkdir()
    y, x = np.ogrid[:512, :512]
    for i, offset in enumerate((-1.75, 1.75)):
        img = np.empty((512, 512, 3), np.uint8)
        img[:, :, 0] = 20 + (x + 2*y + 30*i) % 225
        img[:, :, 1] = 10 + (3*x + y + 15*i) % 210
        img[:, :, 2] = 50 + 120*((x//8 + y//8) % 2)
        if not cv2.imwrite(str(images / f"{i}.png"), img):
            raise RuntimeError("Unable to create synthetic view")
        (images / f"{i}.cam").write_text(f"{offset} 0 0 1 0 0 0 1 0 0 0 1\n1 0 0 1 0.5 0.5\n")
    # Each camera sees only one half of this plane in its entirety.
    (root / "mesh.ply").write_text("""ply
format ascii 1.0
element vertex 6
property float x
property float y
property float z
element face 4
property list uchar int vertex_indices
end_header
-3.5 -2 5
0 -2 5
3.5 -2 5
-3.5 2 5
0 2 5
3.5 2 5
3 0 4 1
3 0 3 4
3 1 5 2
3 1 4 5
""")


def run(binary, root, case):
    out = root / case
    out.mkdir()
    env = dict(os.environ, ODM_METAL_TEXTURE="0" if case == "cpu" else "1")
    env.pop("ODM_NO_GPU", None)
    if case == "disabled":
        env["ODM_NO_GPU"] = "1"
    result = subprocess.run(
        [str(binary), str(root / "images"), str(root / "mesh.ply"), str(out / "model"),
         "-d", "gmi", "-o", "gauss_clamping", "-t", "none", "--no_intermediate_results",
         "--num_threads=1", "--max_texture_size=1024"],
        cwd=out, env=env, capture_output=True, text=True, timeout=60,
    )
    log = result.stdout + result.stderr
    pngs = sorted(out.glob("*.png"))
    if result.returncode or not pngs or "fallback to CPU" in log:
        raise RuntimeError(log)
    gradients = re.findall(r"Metal texture gradient 512x512", log)
    padding = re.findall(r"Metal texture padding \d+x\d+", log)
    expected = (2, len(pngs)) if case == "gpu" else (0, 0)
    if (len(gradients), len(padding)) != expected:
        raise AssertionError(f"Unexpected Metal work for {case}\n{log}")

    obj = (out / "model.obj").read_bytes()
    mtl = (out / "model.mtl").read_bytes()
    if sum(line.startswith(b"f ") for line in obj.splitlines()) != 4:
        raise AssertionError("Missing faces from the two-view plane")
    textures = {}
    for png in pngs:
        pixels = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
        if pixels is None or pixels.std() == 0:
            raise AssertionError("Empty texture")
        textures[png.name] = png.read_bytes()
    return obj, mtl, textures


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--texrecon", type=Path, default=Path(__file__).parent / "build/texrecon")
    binary = parser.parse_args().texrecon.resolve()
    if os.environ.get("ODM_NO_GPU"):
        parser.error("ODM_NO_GPU is set. Refusing to enable the GPU.")
    with tempfile.TemporaryDirectory(prefix="odm-texture-test-") as tmp:
        root = Path(tmp)
        make_scene(root)
        reference = run(binary, root, "cpu")
        for case in ("gpu", "disabled"):
            result = run(binary, root, case)
            if result != reference:
                raise AssertionError(f"Texture, material or model changed in {case} mode")
    print("Metal two-view test passed (identical OBJ, MTL and PNG, GPU override honored)")
