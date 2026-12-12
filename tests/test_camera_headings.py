import argparse
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from opendm import config, system
from opendm.arghelpers import find_rerun_stage
from opendm.geo import GeoEntry
from opendm.osfm import get_submodel_argv
from opendm.photo import ODM_Photo
from opensfm import geometry
from scripts import check_camera_headings as heading
from stages import dataset


def dji(yaw, pitch=-60, roll=0):
    p = ODM_Photo.__new__(ODM_Photo)
    p.filename = "test.jpg"
    p.camera_make = "DJI"
    p.latitude, p.longitude, p.altitude = 40., 45., 120.
    p.set_camera_angles({'@drone-dji:GimbalYawDegree': yaw,
                         '@drone-dji:GimbalPitchDegree': pitch,
                         '@drone-dji:GimbalRollDegree': roll})
    p.compute_opk()
    return p


def rotation(photo):
    return geometry.rotation_from_opk(*np.radians([photo.omega, photo.phi, photo.kappa]))


class TestCameraHeadings(unittest.TestCase):
    def test_gimbal_roll_rotates_image_around_view_axis(self):
        for yaw in (-170., 0., 90., 175.):
            for pitch in (-90., -60., -10.):
                level = dji(yaw, pitch)
                rolled = dji(yaw, pitch, -28.)
                self.assertEqual(rolled.pitch, 90. + pitch)
                np.testing.assert_allclose(rotation(rolled)[2], rotation(level)[2], atol=.0002)
                self.assertAlmostEqual(heading.residuals([rotation(rolled).T @ rotation(level)])[0],
                                       28., delta=.02)

    def test_split_xmp_and_invalid_tags(self):
        descriptions = [{'@drone-dji:GimbalYawDegree': '40/2', '@drone-dji:FlightYawDegree': '180'},
                        {'@drone-dji:GimbalPitchDegree': '-60', '@drone-dji:GimbalRollDegree': '.2'},
                        {'@drone-dji:FlightYawDegree': '190', '@drone-dji:GimbalYawDegree': 'NaN',
                         '@drone-dji:GimbalRollDegree': '', '@drone-dji:GimbalPitchDegree': '1/0'}]
        with patch.object(ODM_Photo, 'get_xmp', return_value=descriptions):
            photo = ODM_Photo("tests/assets/test_0001.jxl")
        self.assertEqual(photo.yaw, 20.)
        self.assertEqual(photo.roll, .2)
        for value in ('NaN', 'inf', 'bad', '1/0'):
            invalid = dji(90., value)
            self.assertFalse(invalid.has_ypr())
            self.assertFalse(invalid.has_opk())

    def test_heading_sign_and_wrap(self):
        errors = []
        for yaw, pitch in ((175, -90), (-150, -30), (35, -80), (0, -5), (-1, -40)):
            p = dji(yaw, pitch, 3.)
            target = rotation(dji(yaw + 12., pitch, 3.))
            errors.append(target.T @ rotation(p))
            p.apply_camera_yaw_offset(12.)
            self.assertAlmostEqual(p.yaw, heading.signed_degrees(yaw + 12.))
            np.testing.assert_allclose(rotation(p), target, atol=.0002)
        summary = heading.summarize(errors)
        self.assertAlmostEqual(summary['offset_clockwise_deg'], 12., delta=.02)
        self.assertEqual(summary['holdout']['validation_count'], 3)
        self.assertLess(summary['holdout']['adjusted']['p95_deg'], .02)
        seam = heading.median_offset(np.array([179., -179., -178.]))
        self.assertAlmostEqual(seam, -179.)
        self.assertIsNone(heading.heading_correction(np.diag([1., -1., -1.])))
        self.assertIsNone(heading.median_offset(np.array([90., -90.])))

    def test_geo_orientation_has_precedence(self):
        p = dji(20., -30., 15.)
        p.apply_camera_yaw_offset(-11.)
        entry = GeoEntry('test.jpg', 45., 40., 120.)
        p.update_with_geo_entry(entry)
        p.compute_opk()
        self.assertEqual(p.yaw, 9.)
        np.testing.assert_allclose(rotation(p), rotation(dji(9., -30., 15.)), atol=1.e-6)
        p.update_with_geo_entry(GeoEntry('test.jpg', 45., 40., 120., 90., 0., 0.))
        p.compute_opk()
        self.assertEqual(p.yaw, 90.)
        np.testing.assert_allclose(rotation(p), rotation(dji(90., -90., 0.)), atol=.0002)

    def test_metadata_cli_and_cached_settings(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(config, "args", None):
            args = ["--project-path", tmp, "test"]
            opts = Path(tmp) / 'options.json'
            opts.write_text("{}")
            self.assertIsNone(config.config(args).camera_yaw_offset)
            zero = config.config(args + ["--camera-yaw-offset", "0"])
            self.assertIsNone(zero.camera_yaw_offset)
            self.assertNotIn("--camera-yaw-offset", get_submodel_argv(zero))
            correction = config.config(args + ["--camera-yaw-offset", "-5.5"])
            submodel = get_submodel_argv(correction)
            self.assertEqual(submodel[submodel.index("--camera-yaw-offset") + 1], "-5.5")
            for v in ("181", "-181", "NaN", "inf"):
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    config.config(args + ["--camera-yaw-offset", v])
            def rerun(value):
                return find_rerun_stage(opts, argparse.Namespace(camera_yaw_offset=value),
                                        config.rerun_stages, config.processopts)[0]
            self.assertIsNone(rerun(None))
            self.assertEqual(rerun(-15.)[0], 'dataset')
            opts.write_text(json.dumps({'camera_yaw_offset': -15.}))
            self.assertIsNone(rerun(-15.))
            self.assertEqual(rerun(None)[0], 'dataset')

    def test_cached_heading_is_not_applied_twice(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(config, "args", None):
            args = config.config(["--project-path", tmp, "survey", "--camera-yaw-offset", "-10"])
            args.project_path = tmp
            images = Path(tmp) / 'images'
            images.mkdir()
            (images / "test_0001.jxl").write_bytes(Path("tests/assets/test_0001.jxl").read_bytes())
            stage = dataset.ODMLoadDatasetStage("dataset", args)
            with patch.object(dataset.types, "ODM_Reconstruction") as model:
                for _ in range(2):
                    stage.process(args, {})
                    p = model.call_args.args[0][0]
                    self.assertAlmostEqual(p.yaw, 95.780071)
                args.camera_yaw_offset = 1.
                with self.assertRaisesRegex(system.ExitException, "camera-yaw-offset"):
                    stage.process(args, {})
