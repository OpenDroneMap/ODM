import unittest
import json
import os
import tempfile
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch

from opendm import config, system
from opendm.arghelpers import find_rerun_stage
from opendm.dem import commands


class TestGroundAndReruns(unittest.TestCase):
    def test_change_rebuilds_first_consumer(self):
        with tempfile.TemporaryDirectory() as tmp:
            opts = Path(tmp) / "options.json"
            for opt, stage in (("smrf_scalar", "odm_georeferencing"), ("smrf_slope", "odm_georeferencing"),
                               ("smrf_window", "odm_georeferencing"), ("smrf_threshold", "odm_georeferencing"),
                               ("pc_quality", "opensfm"), ("orthophoto_resolution", "opensfm"), ("merge", "merge")):
                opts.write_text(json.dumps({opt: 1}))
                stages, _ = find_rerun_stage(opts, Namespace(**{opt: 2}), config.rerun_stages, config.processopts)
                self.assertEqual(stages[0], stage, opt)

    def test_dem_freshness_across_runs(self):
        from opendm import io
        with tempfile.TemporaryDirectory() as tmp:
            cloud = Path(tmp) / "cloud.laz"
            dem = Path(tmp) / "dtm.tif"
            cloud.touch()
            self.assertFalse(io.up_to_date(dem, cloud))
            dem.touch()
            os.utime(dem, (20, 20))
            os.utime(cloud, (10, 10))
            self.assertTrue(io.up_to_date(dem, cloud))
            os.utime(cloud, (30, 30))
            self.assertFalse(io.up_to_date(dem, cloud))

    def test_optional_ground_grid(self):
        with patch.object(system, 'run') as command:
            for size in (None, .5):
                commands.pdal.run_pdaltranslate_smrf("input file.laz", "output file.laz", 1, .1, .5, 18, size)
                cmd = command.call_args.args[0]
                self.assertIn('"input file.laz"', cmd)
                self.assertEqual("--filters.smrf.cell=" in cmd, size is not None)
        self.assertEqual(config.rerun_stages["smrf_cell"], "odm_georeferencing")

    def test_smrf_failure_keeps_original(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'test cloud.laz'
            path.write_bytes(b'original')
            def fail(src, dst, *args):
                Path(dst).write_bytes(b'partial')
                raise system.SubprocessException("failed", 1)
            with patch.object(commands.pdal, 'run_pdaltranslate_smrf', side_effect=fail):
                with self.assertRaises(system.SubprocessException):
                    commands.classify(str(path), 1., .1, .5, 18)
            self.assertEqual(path.read_bytes(), b'original')
            self.assertEqual(list(path.parent.iterdir()), [path])
