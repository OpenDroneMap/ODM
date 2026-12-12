"""Benchmark one isolated, georeferenced OpenMVS export on CPU and Metal.

Use a small scene with absolute input image paths. Results are left in the
new output directory for inspection. The source survey must use metric units.
"""
import argparse
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parent
EXE = ROOT / "build" / "DensifyPointCloud"


def run(scene, directory, level, workers, metal):
    directory.mkdir()
    config = directory / "Densify.ini"
    config.write_text("Optimize = 7\nMin Views Filter = 1\n")
    cmd = [
        str(EXE), str(scene), "-w", str(directory), "-o", str(directory / "scene_dense.mvs"),
        "--resolution-level", str(level), "--dense-config-file", str(config),
        "--max-resolution", "8064", "--min-resolution", "320", "--number-views-fuse", "2",
        "--fusion-filter", "1", "--fusion-depth-diff-threshold", "0.01",
        "--fusion-reprojection-threshold", "1.2", "--sub-resolution-levels", "2",
        "--postprocess-dmaps", "7", "--archive-type", "3", "--max-threads", str(workers),
        "--cuda-device", "-2", "--tower-mode", "3", "--up-axis", "2", "-v", "0",
    ]
    env = dict(os.environ, ODM_METAL_DEPTH=str(int(metal)), OMP_NUM_THREADS=str(workers))
    log = directory / "run.txt"
    with log.open("wb") as out:
        start = time.monotonic()
        subprocess.run(cmd, env=env, cwd=directory, stdout=out, stderr=subprocess.STDOUT, check=True)
        elapsed = time.monotonic() - start
    info = log.read_bytes()
    count = info.count(b"Metal patch weights ")
    fallback = info.count(b"Metal depth fallback")
    if bool(count) != metal or fallback:
        raise RuntimeError(f"Unexpected backend or fallback. Check {log}")
    maps = list(directory.glob("*.dmap"))
    if not maps or not (directory / "scene_dense.ply").is_file():
        raise RuntimeError(f"Missing depth maps or cloud. Check {log}")
    return dict(run=directory.name, seconds=elapsed, metal_dispatches=count, maps=len(maps))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path, help="New output directory")
    parser.add_argument("--level", type=int, default=3, choices=[1, 2, 3])
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if os.environ.get("ODM_NO_GPU"):
        parser.error("ODM_NO_GPU is set. Skipping the Metal benchmark.")
    if not EXE.is_file() or not args.scene.is_file() or args.workers < 1:
        parser.error("Build the prototype first, provide a scene and use a positive worker count.")
    root = args.output.resolve()
    root.mkdir(exist_ok=False)
    runs = []
    for name in ("cpu-1", "metal-1", "metal-2", "cpu-2"):
        entry = run(args.scene.resolve(), root / name, args.level,
                    args.workers, name.startswith("metal"))
        print(entry, flush=True)
        runs.append(entry)
        (root / "timings.json").write_text(json.dumps(runs, indent=2) + "\n")
    for prefix in ("cpu", "metal"):
        times = [r["seconds"] for r in runs if r["run"].startswith(prefix)]
        print(f"{prefix} mean {statistics.mean(times):.3f} s", flush=True)
    for a, b in (("cpu-1", "cpu-2"), ("metal-1", "metal-2"),
                 ("cpu-1", "metal-1"), ("cpu-2", "metal-2")):
        print(f"Comparing {a} with {b}", flush=True)
        subprocess.run([sys.executable, "-I", str(ROOT / "compare_depths.py"),
                        str(root / a), str(root / b)], check=True)


if __name__ == "__main__":
    main()
