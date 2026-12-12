"""Checks on temporary classification results before replacing a LAS/LAZ."""
from collections import namedtuple
from hashlib import sha256
import json
import os

import numpy as np
import pdal
from pyproj import CRS

from opendm import log, system


GroundSummary = namedtuple("GroundSummary", "count ground mask_digest")


def _header(path):
    reader = pdal.Reader.las(filename=os.fspath(path)).pipeline()
    return reader.quickinfo['readers.las']


def _odm_records(header):
    """Include embedded ground control points, stored in ODM variable-length records."""
    return [value for key, value in header['metadata'].items()
            if key.startswith("vlr_") and value.get('user_id') == 'ODM']


def _restore_records(path, records):
    # pcclassify may omit the ODM records and PDAL forward=all can strip
    # descriptions. Replace the entire ODM group to avoid duplicate payloads.
    directory, name = os.path.split(path)
    fixed = os.path.join(directory, 'restored-' + name)
    pipeline = pdal.Pipeline(json.dumps([
        {'type': 'readers.las', 'filename': os.fspath(path), 'ignore_vlr': 'ODM'},
        {'type': 'writers.las', 'filename': fixed, 'forward': 'all', 'extra_dims': 'all',
         'compression': name.lower().endswith('.laz'), 'vlrs': records},
    ]))
    pipeline.execute_streaming(chunk_size=131072)
    del pipeline
    os.replace(fixed, path)


def _ground_summary(path, chunk_size=131072):
    """Hash one byte per point, independent of PDAL chunk boundaries."""
    count = ground = 0
    digest = sha256()
    reader = pdal.Reader.las(filename=os.fspath(path)).pipeline()
    for points in reader.iterator(chunk_size=chunk_size, allowed_dims=['Classification']):
        mask = points['Classification'] == 2
        count += len(mask)
        ground += int(np.count_nonzero(mask))
        digest.update(mask)
    return GroundSummary(count, ground, digest.digest())


def check_candidate(source, candidate, expected_ground=None, allow_extension=False):
    """Require complete point data, metadata and, after SMRF, the same ground mask.

    candidate must be inside a private temporary directory. Only the caller
    can replace the original file, after this check completes.
    """
    original, updated = _header(source), _header(candidate)
    records = _odm_records(original)
    if records and records != _odm_records(updated):
        _restore_records(candidate, records)
        updated = _header(candidate)
        if _odm_records(updated) != records:
            raise system.ExitException("Classification lost embedded ODM records")

    growth = updated['num_points'] - original['num_points']
    if updated['num_points'] <= 0 or growth < 0 or (growth and not allow_extension):
        raise system.ExitException("Classification changed the point count")
    if set(original['dimensions'].split(', ')) - set(updated['dimensions'].split(', ')):
        raise system.ExitException("Classification lost point dimensions")
    src_crs = original['metadata'].get('spatialreference')
    dst_crs = updated['metadata'].get('spatialreference')
    if src_crs and (not dst_crs or CRS.from_user_input(src_crs) != CRS.from_user_input(dst_crs)):
        raise system.ExitException("Classification changed the coordinate reference system")
    for axis in 'xyz':
        tolerance = abs(original['metadata']['scale_' + axis])
        for end in ('min', 'max'):
            key = end + axis
            # Optional rectification may add points, but cannot remove old extremes.
            change = updated['bounds'][key] - original['bounds'][key]
            if allow_extension:
                change = max(0., change if end == 'min' else -change)
            if abs(change) > tolerance:
                raise system.ExitException("Classification changed the point cloud bounds")

    result = _ground_summary(candidate)
    if result.count != updated['num_points']:
        raise system.ExitException("Classification produced incomplete point data")
    if expected_ground is not None and result != expected_ground:
        raise system.ExitException("OpenPointClass changed the SMRF ground mask")
    if expected_ground is None:
        operation = "Rectification" if allow_extension else "SMRF"
        log.ODM_INFO("{} labeled {:,} of {:,} points as ground ({:.2%})".format(
            operation, result.ground, result.count, result.ground / result.count))
        if not result.ground:
            log.ODM_WARNING("No class-2 ground points are available for a terrain model. Check the SMRF settings.")
    return result
