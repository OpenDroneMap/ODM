"""Benchmark one isolated, georeferenced OpenMVS export on CPU and Metal.

Use a small scene with absolute input image paths. Results are left in the
new output directory for inspection. The source survey must use metric units.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import re
import statistics
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parent
EXE = ROOT / "build" / "DensifyPointCloud"
MODES = {"cpu": "0", "solve": "solve", "weights": "1", "audit": "audit"}


def verify_backend(log, backend, maps, fusion=False):
    """Require the pinned configuration's entire sequence, including geometry."""
    info = log.read_bytes()
    # OpenMVS writes progress to the same stream, sometimes without a newline.
    solves = Counter(re.findall(
        rb"Metal multiview solve [1-9]\d*x[1-9]\d* targets=[1-9]\d* passes=(\d+) geo=(-?\d+)\b",
        info))
    records = (info.count(b"Metal multiview solve "), info.count(b"Metal patch weights "),
               info.count(b"Metal frozen scores "))
    # Two sub-resolution levels plus full resolution, then two geometric passes.
    expected = Counter()
    if backend in ("solve", "audit"):
        expected = Counter({(b"3", b"-1"): 3*maps, (b"1", b"0"): maps, (b"1", b"1"): maps})
    runs = sum(expected.values())
    weights = 5*maps if backend == "weights" else 0
    audits = runs if backend == "audit" else 0
    reductions = re.findall(rb"Metal fusion reduced ([1-9]\d*) of ([1-9]\d*) accepted points", info)
    if (b"Metal fusion fallback" in info or len(reductions) != int(fusion)
            or any(done != total for done, total in reductions)):
        raise RuntimeError(f"Unexpected or incomplete Metal fusion. Check {log}")
    if (b"Metal depth fallback" in info or solves != expected or
            records != (runs, weights, audits) or
            len(re.findall(rb"Metal frozen scores count=[1-9]\d*\b", info)) != audits):
        raise RuntimeError(f"Incomplete or mixed {backend} run for {maps} maps. "
                           f"Found {records} solves/weights/audits. Check {log}")
    return runs + weights


POINT_FIELDS = (b"float32 x", b"float32 y", b"float32 z", b"uint8 red", b"uint8 green",
                b"uint8 blue", b"float32 nx", b"float32 ny", b"float32 nz", b"uint8 views")


def check_cloud(path):
    """Validate the pinned binary OpenMVS XYZ/RGB/normal/view payload."""
    with path.open("rb") as f:
        header = [f.readline(256).strip() for _ in range(14)]
        vertices = re.fullmatch(rb"element vertex ([1-9]\d*)", header[2])
        if (header[:2] != [b"ply", b"format binary_little_endian 1.0"] or not vertices or
                header[3:13] != [b"property " + field for field in POINT_FIELDS] or
                header[-1] != b"end_header" or path.stat().st_size != f.tell() + 28 * int(vertices[1])):
            raise RuntimeError(f"Incomplete or unexpected point cloud. Check {path}")
        return int(vertices[1])


def run(scene, directory, level, workers, backend, fusion=False):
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
    env = dict(os.environ, ODM_METAL_DEPTH=MODES[backend], ODM_METAL_FUSION="1" if fusion else "0",
               OMP_NUM_THREADS=str(workers))
    log = directory / "run.txt"
    with log.open("wb") as out:
        start = time.monotonic()
        subprocess.run(cmd, env=env, cwd=directory, stdout=out, stderr=subprocess.STDOUT, check=True)
        elapsed = time.monotonic() - start
    maps = sum(path.is_file() for path in directory.glob("*.dmap"))
    if not maps or not (directory / "scene_dense.ply").is_file():
        raise RuntimeError(f"Missing depth maps or cloud. Check {log}")
    count = verify_backend(log, backend, maps, fusion)
    count_points = check_cloud(directory / "scene_dense.ply")
    result = dict(run=directory.name, backend=backend, metal_fusion=fusion, seconds=elapsed,
                  metal_stages=count, maps=maps, points=count_points)
    if backend == "audit":
        samples = re.findall(
            rb"Metal frozen scores count=(\d+) sum=([\de+.-]+) max=([\de+.-]+) "
            rb"crossings=(\d+) cpu_only=(\d+) gpu_only=(\d+)", log.read_bytes())
        if len(samples) != count:
            raise RuntimeError(f"Incomplete score audit. Check {log}")
        n, total, high, crossings, cpu, gpu = zip(*samples)
        result.update(score_samples=sum(map(int, n)), max_error=max(map(float, high)),
                      mean_error=sum(map(float, total))/sum(map(int, n)),
                      threshold_crossings=sum(map(int, crossings)),
                      cpu_only=sum(map(int, cpu)), gpu_only=sum(map(int, gpu)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path, help="New output directory")
    parser.add_argument("--level", type=int, default=3, choices=[1, 2, 3])
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--backend", choices=["solve", "weights", "audit"], default="solve",
                        help="Metal solve (default), patch weights only, or solve with CPU score checks")
    parser.add_argument("--metal-fusion", action="store_true",
                        help="Also combine accepted view contributions on Metal during GPU trials")
    args = parser.parse_args()
    if os.environ.get("ODM_NO_GPU"):
        parser.error("ODM_NO_GPU is set. Skipping the Metal benchmark.")
    if not EXE.is_file() or not args.scene.is_file() or args.workers < 1:
        parser.error("Build the prototype first, provide a scene and use a positive worker count.")
    root = args.output.resolve()
    root.mkdir(exist_ok=False)
    runs = []
    for name in ("cpu-1", "metal-1", "metal-2", "cpu-2"):
        backend = args.backend if name.startswith("metal") else "cpu"
        entry = run(args.scene.resolve(), root / name, args.level, args.workers, backend,
                    fusion=args.metal_fusion and backend != "cpu")
        print(entry, flush=True)
        runs.append(entry)
        (root / "timings.json").write_text(json.dumps(runs, indent=2) + "\n")
    for prefix in ("cpu", "metal"):
        times = [r["seconds"] for r in runs if r["run"].startswith(prefix)]
        label = f"metal ({args.backend})" if prefix == "metal" else prefix
        print(f"{label} mean {statistics.mean(times):.3f} s", flush=True)
    for a, b in (("cpu-1", "cpu-2"), ("metal-1", "metal-2"),
                 ("cpu-1", "metal-1"), ("cpu-2", "metal-2")):
        print(f"Comparing {a} with {b}", flush=True)
        subprocess.run([sys.executable, "-I", str(ROOT / "compare_depths.py"),
                        str(root / a), str(root / b)], check=True)


if __name__ == "__main__":
    main()
