"""Compare fresh image headings with a georeferenced OpenSfM solution.

Use a single flight with consistent orientation metadata. This reports a
relative alignment estimate. It never edits images or applies corrections.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from opendm.photo import ODM_Photo, PhotoCorruptedException
from opensfm import geometry


def signed_degrees(angle):
    return (angle + 180.) % 360. - 180.


def heading_correction(error):
    """Fit clockwise yaw about ENU Up, retaining roll and pitch residuals.

    The error is R_solved.T @ R_metadata using world-to-camera rotations.
    A clockwise heading offset adds a right-hand Rz factor on the right.
    Maximizing trace(error @ Rz) gives the closest heading even at nadir.
    """
    x = error[0, 0] + error[1, 1]
    y = error[0, 1] - error[1, 0]
    if np.hypot(x, y) < 1.e-8:
        return None  # Camera up axes oppose one another.
    return float(signed_degrees(np.degrees(np.arctan2(y, x))))


def median_offset(offsets):
    radians = np.radians(offsets)
    x, y = np.mean(np.cos(radians)), np.mean(np.sin(radians))
    if np.hypot(x, y) < 1.e-8:
        return None
    center = np.degrees(np.arctan2(y, x))
    return float(signed_degrees(center + np.median(signed_degrees(offsets - center))))


def residuals(errors, offset=0.):
    a = np.radians(offset)
    c, s = np.cos(a), np.sin(a)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    trace = np.trace(errors @ rotation, axis1=1, axis2=2)
    return np.degrees(np.arccos(np.clip((trace - 1.) / 2., -1., 1.)))


def stats(values):
    return dict(mean_deg=float(np.mean(values)), median_deg=float(np.median(values)),
                p95_deg=float(np.percentile(values, 95)))


def summarize(errors):
    """Summarize samples sorted by capture time, withholding the latter half."""
    offsets = [heading_correction(error) for error in errors]
    valid = np.array([v is not None for v in offsets])
    n = int(valid.sum())
    report = dict(samples=n, ambiguous=len(errors) - n)
    if n == 0:
        return report
    values = np.array([v for v in offsets if v is not None])
    errors = np.asarray(errors)[valid]
    estimate = median_offset(values)
    report.update(original=stats(residuals(errors)),
                  vertical=stats(np.degrees(np.arccos(np.clip(errors[:, 2, 2], -1., 1.)))),
                  offset_clockwise_deg=estimate)
    if estimate is None:
        return report
    report.update(in_sample=stats(residuals(errors, estimate)),
                  offset_spread=stats(np.abs(signed_degrees(values - estimate))))
    if n >= 4:
        cut = n // 2
        first = median_offset(values[:cut])
        if first is not None:
            report['holdout'] = dict(calibration_count=cut, validation_count=n-cut,
                                     calibration_offset_deg=first,
                                     original=stats(residuals(errors[cut:])),
                                     adjusted=stats(residuals(errors[cut:], first)))
    return report


def inspect(project):
    reconstruction = project / 'opensfm' / 'reconstruction.topocentric.json'
    with reconstruction.open() as f:
        models = json.load(f)
    reports = []
    for index, model in enumerate(models):
        # A different camera may have a different mount or heading bias.
        groups = {}
        skipped = 0
        for filename, shot in sorted(model['shots'].items(), key=lambda s: s[1].get('capture_time') or 0.):
            path = project / 'images' / filename
            if Path(filename).name != filename or not path.is_file():
                skipped += 1
                continue
            try:
                p = ODM_Photo(str(path))
            except PhotoCorruptedException:
                skipped += 1
                continue
            if not p.has_opk() or p.orientation not in (None, 1):
                skipped += 1
                continue
            solved = geometry.rotation_from_angle_axis(np.asarray(shot['rotation']))
            prior = geometry.rotation_from_opk(*np.radians([p.omega, p.phi, p.kappa]))
            groups.setdefault(shot['camera'], []).append(solved.T @ prior)
        for camera_index, sample in enumerate(groups.values()):
            reports.append(dict(component=index, camera_index=camera_index,
                                skipped_in_component=skipped, **summarize(sample)))
    if not reports:
        raise ValueError("No aligned, upright photos with usable camera metadata")
    return reports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path, help="ODM project containing images/ and opensfm/")
    args = parser.parse_args()
    try:
        print(json.dumps(inspect(args.project), indent=2, allow_nan=False))
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
