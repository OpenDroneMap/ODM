"""Compare SMRF settings on the same spatial sample of an ODM LAS/LAZ.

Read only. Statistics describe sampling and vertical spread within small
cells. Neither a dense sample nor a tight height range proves ground truth.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import pdal
from pyproj import CRS


def sample(path, step=None):
    reader = pdal.Reader.las(filename=str(path))
    info = reader.pipeline().quickinfo['readers.las']
    srs = info['metadata'].get('spatialreference')
    if srs:
        axes = CRS.from_user_input(srs).axis_info
        if any(not math.isclose(axis.unit_conversion_factor, 1.) for axis in axes):
            raise ValueError("Use a projected cloud in metres")
    count = info['num_points']
    if not count:
        raise ValueError("Empty source cloud")
    step = step or math.ceil(count / 2_000_000)
    pipeline = reader | pdal.Filter.decimation(step=step)
    dims = ['X', 'Y', 'Z', 'Classification', 'ReturnNumber', 'NumberOfReturns']
    arrays = list(pipeline.iterator(chunk_size=131072, allowed_dims=dims))
    if not arrays:
        raise ValueError("Empty sample")
    return np.concatenate(arrays), dict(source_points=count, step=step, crs_present=bool(srs))


def smrf(points, cell, threshold, slope=.15, scalar=1.25, window=18.):
    original = points.copy()
    original['Classification'] = 1
    stages = [dict(type='filters.smrf', cell=cell, slope=slope, scalar=scalar,
                   threshold=threshold, window=window)]
    pipeline = pdal.Pipeline(json.dumps(stages), arrays=[original])
    pipeline.execute()
    result = pipeline.arrays[0]
    if any(not np.array_equal(result[k], points[k]) for k in 'XYZ'):
        raise ValueError("SMRF changed the sample geometry or order")
    return result['Classification'] == 2


def diagnostics(points, cells, thresholds, evaluation_cell=.5, **options):
    # Sort once by XY cell and then elevation. Cell IDs are compact even if
    # the cloud has long empty strips. Use the same grid for all candidates.
    x = np.floor((points['X'] - points['X'].min()) / evaluation_cell).astype(np.int64)
    y = np.floor((points['Y'] - points['Y'].min()) / evaluation_cell).astype(np.int64)
    order = np.lexsort((points['Z'], x, y))
    boundary = (np.diff(x[order]) != 0) | (np.diff(y[order]) != 0)
    labels = np.cumsum(np.r_[0, boundary])
    current = points['Classification'] == 2

    def metrics(ground):
        selected = ground[order]
        counts = np.bincount(labels[selected])
        # At least 10 points for the 10th to 90th percentile comparison.
        usable = counts >= 10
        ends = np.cumsum(counts)[usable]
        size = counts[usable]
        start = ends - size
        heights = points['Z'][order[selected]]
        delta = heights[start + (size - 1)*9//10] - heights[start + (size - 1)//10]
        return dict(ground=int(ground.sum()), ground_pct=100.*float(ground.mean()),
                    cells_at_least_10=int(usable.sum()),
                    height_span_p50_m=float(np.median(delta)) if delta.size else None,
                    height_span_p95_m=float(np.percentile(delta, 95)) if delta.size else None,
                    gained_vs_input=int((ground & ~current).sum()),
                    lost_vs_input=int((~ground & current).sum()),
                    was_building=int((ground & (points['Classification'] == 6)).sum()))

    trials = []
    for cell in cells:
        for threshold in thresholds:
            mask = smrf(points, cell, threshold, **options)
            trials.append(dict(cell_m=cell, threshold_m=threshold, **metrics(mask)))
    return dict(sample_points=len(points), evaluation_cell_m=evaluation_cell,
                input=metrics(current), candidates=trials)


def positive(value):
    v = float(value)
    if not math.isfinite(v) or v <= 0:
        raise argparse.ArgumentTypeError("expected a finite positive value")
    return v


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cloud", type=Path)
    parser.add_argument("--step", type=int, help="Keep every Nth point. Default samples up to 2 million points.")
    parser.add_argument("--cells", type=positive, nargs='+', default=[1., .5])
    parser.add_argument("--thresholds", type=positive, nargs='+', default=[.5, .25])
    parser.add_argument("--evaluation-cell", type=positive, default=.5)
    parser.add_argument("--slope", type=positive, default=.15)
    parser.add_argument("--scalar", type=positive, default=1.25)
    parser.add_argument("--window", type=positive, default=18.)
    args = parser.parse_args()
    if args.step is not None and args.step < 1:
        parser.error("--step must be at least 1")
    try:
        points, meta = sample(args.cloud, args.step)
        options = dict(slope=args.slope, scalar=args.scalar, window=args.window)
        result = diagnostics(points, args.cells, args.thresholds, args.evaluation_cell, **options)
        print(json.dumps(dict(**meta, **options, **result), indent=2, allow_nan=False))
    except (OSError, ValueError, RuntimeError) as e:
        parser.error(str(e))


if __name__ == '__main__':
    main()
