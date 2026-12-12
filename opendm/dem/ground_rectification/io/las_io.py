"""Read and write the point records used by optional terrain rectification."""
import json
import os

import numpy as np
import pdal

from ..extra_dimensions.userdata_dimension import UserDataDimension
from ..point_cloud import PointCloud


def read_cloud(point_cloud_path):
    # LAS 1.2/1.3 files can also carry a documented Extra Bytes VLR.
    reader = dict(type="readers.las", filename=os.fspath(point_cloud_path), use_eb_vlr=True)
    pipeline = pdal.Pipeline(json.dumps([reader]))
    pipeline.execute()
    records = pipeline.arrays[0]
    colors = [records[k] if k in records.dtype.names else np.zeros(len(records), np.uint16)
              for k in ('Red', 'Green', 'Blue')]
    cloud = PointCloud.with_dimensions(records["X"], records["Y"], records["Z"],
                                       records["Classification"].copy(), *colors)
    # Z and UserData already view this structured array. Keep it available
    # after concatenation without copying every field to every partition.
    cloud.source_records = records
    if "UserData" in records.dtype.names:
        cloud.add_dimension(UserDataDimension(), records["UserData"])
    return pipeline.metadata["metadata"]["readers.las"], cloud


def _copy_records(rows, cloud, start):
    """Preserve each original row by index. Only extensions get blank attributes."""
    source = cloud.source_records
    section = slice(start, start + len(rows))
    indices = cloud.indices[section]
    if (indices < 0).any():
        raise ValueError("Invalid source index in rectified point cloud")
    original = indices < len(source)
    if original.all():
        np.take(source, indices, out=rows)
    else:
        rows[:] = 0
        rows[original] = source[indices[original]]
        for key in ('Synthetic', 'ReturnNumber', 'NumberOfReturns'):
            if key in rows.dtype.names:
                rows[key][~original] = 1

    rows['X'], rows['Y'] = cloud.xy[section].T
    rows['Z'] = cloud.z[section]
    rows['Classification'] = cloud.classification[section]
    for column, key in enumerate(('Red', 'Green', 'Blue')):
        if key in rows.dtype.names:
            rows[key] = cloud.rgb[section, column]
    if 'UserData' in cloud.extra_dimensions:
        rows['UserData'] = cloud.extra_dimensions['UserData'][section]


def _copy_vlr(record):
    # PDAL creates these from the selected codec, CRS and output fields.
    # Forwarding their old versions would produce duplicate definitions.
    user_id = record['user_id']
    return (user_id not in ('laszip encoded', 'LASF_Projection', 'copc')
            and (user_id, record['record_id']) != ('LASF_Spec', 4))


def write_cloud(metadata, point_cloud, output_point_cloud_path):
    filename = os.fspath(output_point_cloud_path)
    writer = dict(type='writers.las', filename=filename,
                  compression=filename.lower().endswith('.laz'), extra_dims='all')
    for key in ('scale_x', 'scale_y', 'scale_z', 'offset_x', 'offset_y', 'offset_z',
                'dataformat_id', 'system_id', 'software_id', 'creation_doy', 'creation_year',
                'minor_version', 'major_version', 'file_source_id', 'global_encoding'):
        if key in metadata:
            writer[key] = metadata[key]
    if metadata.get('spatialreference'):
        writer['a_srs'] = metadata['spatialreference']
    writer['vlrs'] = [record for k, record in metadata.items()
                      if k.startswith('vlr_') and _copy_vlr(record)]

    # Refill a bounded buffer instead of constructing a second full cloud.
    total = point_cloud.len()
    if not total:
        raise ValueError("Cannot write an empty rectified point cloud")
    buffer = np.empty(min(total, 65536), dtype=point_cloud.source_records.dtype)
    start = 0

    def fill():
        nonlocal start
        n = min(len(buffer), total - start)
        if n:
            _copy_records(buffer[:n], point_cloud, start)
            start += n
        return n

    pipeline = pdal.Pipeline(json.dumps([writer]), arrays=[buffer], stream_handlers=[fill])
    if pipeline.execute_streaming(chunk_size=len(buffer)) != total:
        raise ValueError("Incomplete rectified point cloud")
