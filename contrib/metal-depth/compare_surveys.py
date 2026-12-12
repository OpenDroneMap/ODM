"""Compare two complete, single-component ODM surveys of the same photos.

Both must use metres, retain feature files and use the binary FPCFilter
layout with normals and view counts. Only aggregate statistics are emitted.
Quantile triples are median, 95th and 99th percentiles. Distances measure
agreement after aligning camera centres, not absolute dimensional accuracy.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def read_model(project):
    reconstruction = json.loads((project / "opensfm/reconstruction.json").read_text())
    if len(reconstruction) != 1:
        raise ValueError("Expected one aligned component per project")
    return {k: -Rotation.from_rotvec(v["rotation"]).inv().apply(v["translation"])
            for k, v in reconstruction[0]["shots"].items()}


def fit(reference, candidate):
    """Map candidate row vectors to reference by a proper similarity."""
    if len(reference) < 3 or len(reference) != len(candidate):
        raise ValueError("At least three common cameras are required")
    x = reference - reference.mean(0)
    y = candidate - candidate.mean(0)
    if min(np.linalg.matrix_rank(x), np.linalg.matrix_rank(y)) < 2:
        raise ValueError("Camera layout is collinear")
    u, _, vt = np.linalg.svd(y.T @ x)
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    rotation = u @ vt
    scale = ((y @ rotation) * x).sum() / (y * y).sum()
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid scale")
    return scale, rotation, reference.mean(0) - scale * candidate.mean(0) @ rotation


def quantiles(values):
    return [round(float(v), 4) for v in np.quantile(values, [.5, .95, .99]) * 1000]


def read_cloud(folder):
    path = folder / "odm_filterpoints/point_cloud.ply"
    dtype = np.dtype([("xyz", "<f4", 3), ("normal", "<f4", 3), ("color", "u1", 3), ("views", "u1")])
    with path.open("rb") as f:
        if f.readline(100).strip() != b"ply" or f.readline(100).strip() != b"format binary_little_endian 1.0":
            raise ValueError("Expected a little-endian binary PLY")
        fields = []
        count = 0
        for _ in range(256):
            line = f.readline(4096).strip()
            if line == b"end_header":
                break
            if line.startswith(b"element vertex "):
                count = int(line.split()[-1])
            if line.startswith(b"property "):
                fields.append(line.split()[1:])
        else:
            raise ValueError("Missing end_header")
        if (count < 13 or len(fields) != 10 or any(len(a) != 2 for a in fields) or
                [a[1] for a in fields[:6]] != b"x y z nx ny nz".split() or
                any(a[0] not in (b"float", b"float32") for a in fields[:6]) or
                any(a[0] not in (b"uchar", b"uint8") for a in fields[6:]) or
                fields[-1][1] != b"views" or path.stat().st_size != f.tell() + dtype.itemsize * count):
            raise ValueError("Unexpected or incomplete FPCFilter point layout")
        return np.memmap(path, offset=f.tell(), dtype=dtype, mode="r")


def features(a, b):
    def files(folder):
        return {p.name: p for p in (folder / "opensfm/features").glob("*.npz")}

    aa, bb = files(a), files(b)
    if not aa or aa.keys() != bb.keys():
        raise ValueError("Feature sets differ or are empty")
    stats = {key: dict(elements=0, changed=0, files=0, shapes_differ=0)
             for key in ("points", "descriptors", "colors")}
    for name in sorted(aa):
        with np.load(aa[name], allow_pickle=False) as x, np.load(bb[name], allow_pickle=False) as y:
            for key, v in stats.items():
                s, t = x[key], y[key]
                if s.shape != t.shape:
                    v["shapes_differ"] += 1
                    continue
                v["elements"] += s.size
                changes = int(np.count_nonzero(s != t))
                v["changed"] += changes
                v["files"] += int(changes > 0)
    stats["images"] = len(aa)
    return stats


def summarize(project):
    stats = json.loads((project / "opensfm/stats/stats.json").read_text())
    cloud = read_cloud(project)
    stages = {}
    for row in (project / "benchmark.txt").read_text().splitlines():
        key, value = row.split(" runtime: ")
        if key in stages:
            raise ValueError("Multiple runs in one project")
        stages[key] = float(value.split()[0])
    if len(stages) != 13 or not json.loads((project / "log.json").read_text())["success"]:
        raise ValueError("Incomplete benchmark")
    details = stats["reconstruction_statistics"]
    return dict(aligned=details["reconstructed_shots_count"], sparse=details["reconstructed_points_count"],
                reprojection_px=details["reprojection_error_pixels"], seconds=stages,
                feature_seconds=stats["processing_statistics"]["steps_times"]["Feature Extraction"],
                total_seconds=sum(stages.values()), filtered=len(cloud),
                three_view_pct=100 * np.count_nonzero(cloud["views"] >= 3) / len(cloud))


def compare(a, b, n=40000, regions=None):
    r, c = read_model(a), read_model(b)
    shared = sorted(set(r) & set(c))
    x, y = [np.array([scene[k] for k in shared]) for scene in (r, c)]
    scale, rot, shift = fit(x, y)
    out = dict(cameras=len(shared), scale=float(scale),
               camera_mm=quantiles(np.linalg.norm(x - (scale * (y @ rot) + shift), axis=1)),
               reference=summarize(a), candidate=summarize(b), features=features(a, b))
    aa, bb = read_cloud(a), read_cloud(b)

    def subset(cloud):
        idx = np.random.default_rng(11).choice(len(cloud), min(n, len(cloud)), replace=False)
        return cloud["xyz"][idx].astype(np.float64)

    def measure(cloud, own, other, unit, reference_frame):
        # Build one tree at a time, never a matrix of pairwise distances.
        tree = cKDTree(cloud["xyz"])
        distances, _ = tree.query(other, workers=4)
        _, ids = tree.query(own, 13, workers=4)
        neighbors = tree.data[ids[:, 1:]]
        center = neighbors.mean(axis=1)
        local = neighbors - center[:, None, :]
        _, eig = np.linalg.eigh(local.transpose(0, 2, 1) @ local)
        residual = np.abs(((own - center) * eig[:, :, 0]).sum(1))
        result = dict(samples=len(own), nearest_from_other_mm=quantiles(distances * unit),
                      within_50mm_pct=100 * float(np.mean(distances * unit < .05)),
                      local_plane_mm=quantiles(residual * unit))
        if regions:
            result["regions"] = {}
            for key, mask in regions(reference_frame).items():
                if mask.sum() > 50:
                    result["regions"][key] = dict(samples=int(mask.sum()),
                                                  local_plane_mm=quantiles(residual[mask] * unit))
        return result

    first, second = subset(aa), subset(bb)
    registered = scale * (second @ rot) + shift
    out["reference"].update(measure(aa, first, registered, 1., first))
    out["candidate"].update(measure(bb, second, ((first - shift) @ rot.T) / scale, scale, registered))
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--samples", type=int, default=40000)
    args = parser.parse_args()
    if not 1 <= args.samples <= 1000000:
        parser.error("--samples must be between 1 and 1000000")
    print(json.dumps(compare(args.reference, args.candidate, args.samples), indent=2, allow_nan=False))
