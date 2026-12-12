"""Read-only CPU/candidate OpenMVS .dmap comparison. Assumes metric camera-space depth."""
import argparse
from pathlib import Path
import struct
import numpy as np


def load(path):
    with path.open("rb") as f:
        def read(fmt):
            decoder = struct.Struct("<" + fmt)
            return decoder.unpack(f.read(decoder.size))
        magic, flags, iw, ih, w, h, _, _, length = read("2sBx4I2fH")
        if magic != b"DR" or not flags & 1 or not (0 < w <= iw and 0 < h <= ih):
            raise ValueError(f"{path} invalid OpenMVS depth header")
        image = Path(f.read(length).decode()).name
        n, = read("I")
        if not 1 <= n <= 255:
            raise ValueError(f"{path} invalid view count {n}")
        ids = read(f"{n}I")
        camera = np.array(read("21d"))
        start = f.tell()
    stride = 4 + 12*bool(flags & 2) + 4*bool(flags & 4) + 4*bool(flags & 8)
    if path.stat().st_size != start + w*h*stride:
        raise ValueError(f"{path} size does not match content flags and dimensions")
    depth = np.memmap(path, dtype="<f4", mode="r", offset=start, shape=(h, w))
    return (image, iw, ih, w, h), ids, camera, depth


def files(p):
    if p.is_file():
        return {"single": p}
    found = {f.name: f for f in p.glob("*.dmap") if f.is_file()}
    if not found:
        raise ValueError(f"No .dmap files directly under {p}")
    return found


def roughness(a, b, both):
    """Compare local variation at the same valid, low-gradient pixels.

    Inverse depth is affine on a plane in a pinhole image. Evaluate the
    centre against four neighbours, subsampling centres for memory use.
    This measures a mix of surface detail and noise, not survey accuracy.
    """
    def stencil(image):
        return (image[1:-1:4, 1:-1:4], image[:-2:4, 1:-1:4], image[2::4, 1:-1:4],
                image[1:-1:4, :-2:4], image[1:-1:4, 2::4])

    keep = np.logical_and.reduce(stencil(both))
    residuals = []
    for image in (a, b):
        center, *neighbors = stencil(image)
        inv = np.zeros_like(center)
        with np.errstate(divide='ignore', invalid='ignore', over='ignore'):
            for neighbor in neighbors:
                keep &= np.abs(neighbor - center) < 0.02 * center
                inv += 1.0 / neighbor
            residuals.append(np.abs(center - 4.0 / inv))
    return np.stack([r[keep] for r in residuals], axis=0)


def report(name, counts, errors):
    n, a, b, common = (int(v) for v in counts)
    def pct(x, y):
        return f"{100 * x/y:.3f}%" if y else "-"
    q = np.quantile(errors, [.50, .90, .95, .99, 1.], overwrite_input=True) * 1000 if len(errors) else []
    print(f"{name}: pixels={n} valid A={a} ({pct(a,n)}) B={b} ({pct(b,n)}) common={common} "
          f"lost={a-common} gained={b-common} Jaccard={pct(common,a+b-common)} "
          f"retained={pct(common,a)} B/A={pct(b,a)} abs_mm[p50,p90,p95,p99,max]=" +
          (",".join(f"{v:.3f}" for v in q) if len(q) else "-"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reference", type=Path)
    ap.add_argument("candidate", type=Path)
    args = ap.parse_args()
    aa, bb = files(args.reference), files(args.candidate)
    if aa.keys() != bb.keys():
        ap.error(f"Mismatched map sets. A only: {sorted(aa.keys()-bb.keys())}, B only: {sorted(bb.keys()-aa.keys())}")
    total = np.zeros(4, dtype=np.int64)
    pooled = []
    local = []
    for key in sorted(aa):
        ga, ia, ca, a = load(aa[key])
        gb, ib, cb, b = load(bb[key])
        if ga != gb or ia[0] != ib[0] or not np.allclose(ca,cb,atol=1e-8,rtol=1e-9):
            ap.error(f"{key} reference image, grid, or pose differs")
        if ia != ib:
            print(f"{key} neighbor IDs differ: {ia} vs {ib}")
        va, vb = np.isfinite(a) & (a > 0), np.isfinite(b) & (b > 0)
        both = va & vb
        local.append(roughness(a, b, both))
        errors = np.abs(a[both] - b[both])
        sizes = [a.size, va.sum(), vb.sum(), errors.size]
        report(key, sizes, errors)
        total += sizes
        pooled.append(errors)
    local = np.concatenate(local, axis=1)
    if local.shape[1]:
        for name, residual in zip(("A", "B"), local):
            med, high = np.quantile(residual, [0.5, 0.95]) * 1000
            print(f"{name} common local samples={len(residual)} residual_mm[p50,p95]={med:.3f},{high:.3f}")
    report(f"TOTAL ({len(aa)} maps)", total, np.concatenate(pooled))
