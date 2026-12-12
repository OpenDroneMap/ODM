"""Exercise the real LAS/LAZ reader, terrain extension and streaming writer."""
import base64
import json
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np
import pdal

from opendm.dem.ground_rectification.io.las_io import read_cloud, write_cloud
from opendm.dem.ground_rectification.rectify import run_rectification
from opendm.ground import check_candidate


def read(path):
    reader = pdal.Reader.las(filename=str(path), use_eb_vlr=True).pipeline()
    reader.execute()
    return reader.arrays[0], reader.metadata['metadata']['readers.las']


def fixture(path, n=21, legacy=False):
    # A gently sloping plane with a single missing grid position at (10, 10).
    x, y = np.mgrid[:n, :n]
    keep = (np.abs(x - 10) >= 5) | (np.abs(y - 10) >= 5)
    x, y = x[keep], y[keep]
    points = np.zeros(len(x), dtype=[
        ('X', 'f8'), ('Y', 'f8'), ('Z', 'f8'), ('Classification', 'u1'),
        ('ReturnNumber', 'u1'), ('NumberOfReturns', 'u1'), ('Intensity', 'u2'),
        ('Red', 'u2'), ('Green', 'u2'), ('Blue', 'u2'), ('UserData', 'u1'),
        ('PointSourceId', 'u2'), ('GpsTime', 'f8'), ('ScanAngleRank', 'f4'),
        ('KeyPoint', 'u1'), ('CustomCounter', 'u4'), ('QualityScore', 'f4'),
    ])
    index = np.arange(len(x))
    points['X'], points['Y'], points['Z'] = x, y, 10 + (x + y) * .1
    points['Classification'] = 2
    points['ReturnNumber'], points['NumberOfReturns'] = 1 + index % 2, 2
    points['Intensity'] = 1000 + index % 60000
    points['Red'], points['Green'], points['Blue'] = 60923, 32000 + x, 65535
    points['UserData'], points['PointSourceId'] = index % 251, 700 + index % 500
    points['GpsTime'] = 444444.5 + index * 0.125
    points['ScanAngleRank'], points['KeyPoint'] = 6., index % 2
    points['CustomCounter'], points['QualityScore'] = 90000 + index, (index % 9) * .125
    writer = dict(type='writers.las', filename=str(path), compression=path.suffix == '.laz',
                  minor_version=2 if legacy else 4, dataformat_id=3 if legacy else 7,
                  scale_x=.001, scale_y=.001, scale_z=.001, a_srs='EPSG:32632', extra_dims='all',
                  vlrs=[dict(user_id='ODM', record_id=2, description='test record',
                             data=base64.b64encode(b'test ground control').decode())])
    pdal.Pipeline(json.dumps([writer]), arrays=[points]).execute()


class TestRectifyLas(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_extension_preserves_records_and_adds_a_synthetic_point(self):
        quoted = '"site"' if os.name != 'nt' else 'site'
        src = self.root / ('before ü ' + quoted + '.laz')
        dst = self.root / ('after ü ' + quoted + '.laz')
        fixture(src)
        before, header = read(src)
        original_file = src.read_bytes()
        run_rectification(input=src, output=dst, extend_plan='one',
                          extend_grid_distance=5, min_points=10, min_area=20)
        after, output = read(dst)
        self.assertEqual(src.read_bytes(), original_file)
        self.assertEqual(len(after), len(before) + 1)
        self.assertEqual(after.dtype, before.dtype)
        np.testing.assert_array_equal(after[:-1], before)
        added = after[-1]
        self.assertEqual(tuple(added[k] for k in 'XYZ'), (10, 10, 12))
        self.assertEqual(added['Classification'], 2)
        self.assertEqual(added['Synthetic'], 1)
        self.assertEqual((added['Red'], added['Green'], added['Blue']), (60923, 32010, 65535))
        for name in ('Intensity', 'GpsTime', 'PointSourceId', 'UserData', 'CustomCounter', 'QualityScore'):
            self.assertEqual(added[name], 0, name)
        for name in ('ReturnNumber', 'NumberOfReturns'):
            self.assertEqual(added[name], 1, name)
        for key in ('scale_x', 'scale_y', 'scale_z', 'dataformat_id', 'minor_version'):
            self.assertEqual(output[key], header[key])
        vlrs = [(v['user_id'], v['record_id']) for k, v in output.items() if k.startswith('vlr_')]
        self.assertEqual(vlrs.count(('ODM', 2)), 1)
        self.assertEqual(vlrs.count(('LASF_Spec', 4)), 1)
        self.assertEqual(vlrs.count(('laszip encoded', 22204)), 1)
        check_candidate(src, dst, allow_extension=True)

    def test_legacy_extra_bytes_and_index_mapping_across_chunks(self):
        src, dst = self.root / 'original.las', self.root / 'modified.las'
        fixture(src, n=257, legacy=True)
        before, _ = read(src)
        metadata, cloud = read_cloud(src)
        indices = np.arange(len(before) - 1, 0, -1)
        self.assertGreater(len(indices), 65536)
        subset = cloud[indices]
        subset.classification[3] = 1
        write_cloud(metadata, subset, dst)
        after, _ = read(dst)
        expected = before[indices]
        expected['Classification'][3] = 1
        self.assertIn('CustomCounter', after.dtype.names)
        self.assertEqual(after.dtype, expected.dtype)
        np.testing.assert_array_equal(after, expected)
