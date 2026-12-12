"""Portable coverage for the experimental Metal DSP-SIFT subprocess."""
import ctypes
import os
import shlex
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from opendm import config, mac_features, osfm


class MetalFeaturesTest(unittest.TestCase):
    config = dict(feature_root=True, dspsift_peak_threshold=.006, dspsift_edge_threshold=10)
    image = np.zeros((51, 60), dtype=np.uint8)

    def test_opt_in(self):
        ctx = osfm.OSFMContext("survey with spaces")
        with patch.dict(os.environ, {}, clear=True), patch.object(osfm.system, "run") as command, \
                patch.object(mac_features, "unsupported_reason", return_value=None), \
                patch.object(sys, "platform", "darwin"), \
                patch.object(mac_features.platform, "machine", return_value="arm64"):
            ctx.run("detect_features")
            cpu = command.call_args
            self.assertNotIn("mac_features.py", cpu.args[0])
            os.environ["ODM_METAL_FEATURES"] = "1"
            ctx.run("detect_features")
            self.assertEqual(shlex.split(command.call_args.args[0]),
                             [sys.executable, "-I", "-B", mac_features.__file__,
                              "detect_features", "survey with spaces"])
            ctx.run("match_features")
            self.assertNotIn("mac_features.py", command.call_args.args[0])
            with patch.object(sys, "platform", "linux"):
                ctx.run("detect_features")
                self.assertEqual(command.call_args, cpu)
            os.environ["ODM_NO_GPU"] = "1"
            ctx.run("detect_features")
            self.assertEqual(command.call_args, cpu)

    def test_resolved_matcher_selects_extractor(self):
        # Both explicit BOW and the default for photos without GPS override
        # the requested feature type. An explicit FLANN choice still works.
        for gps, matcher, metal in ((True, "bow", False), (False, None, False),
                                    (True, None, True), (False, "flann", True)):
            with self.subTest(gps=gps, matcher=matcher), tempfile.TemporaryDirectory() as tmp, \
                    patch.object(config, "args", None), patch.object(osfm.context, "settings_path", None):
                opts = ["--project-path", tmp, "--feature-type", "dspsift", "--metal-features"]
                if matcher:
                    opts.extend(["--matcher-type", matcher])
                args = config.config(opts)
                coordinate = 1.0 if gps else None
                photo = SimpleNamespace(latitude=coordinate, longitude=coordinate, altitude=None,
                                        filename="test.jpg", mask=None, width=1200, height=900)
                scene = SimpleNamespace(photos=[photo], multi_camera=None, is_georeferenced=lambda: False,
                                        gcp=SimpleNamespace(gcp_path=None))
                ctx = osfm.OSFMContext(tmp)
                with patch.object(osfm.log, "ODM_INFO"), patch.object(osfm.log, "ODM_WARNING"):
                    ctx.setup(args, tmp, scene)
                # Also exercise the resumed-project path with a fresh context.
                with patch.dict(os.environ, {"ODM_METAL_FEATURES": "1"}), \
                        patch.object(mac_features, "enabled", return_value=True), \
                        patch.object(osfm.system, "run") as run, patch.object(osfm.log, "ODM_WARNING") as warning:
                    osfm.OSFMContext(tmp).run("detect_features")
                    self.assertEqual("mac_features.py" in run.call_args.args[0], metal)
                    if metal:
                        warning.assert_not_called()
                    else:
                        warning.assert_called_once()
                        self.assertIn("--metal-features", warning.call_args.args[0])
                        self.assertIn("HAHOG", warning.call_args.args[0])

    def test_unsupported_inputs(self):
        kernel, cpu = Mock(), Mock()
        backend = mac_features.DescriptorBackend(kernel, cpu)
        for image, config, limit in [
            (self.image.astype("f4"), self.config, 2),
            (self.image, dict(self.config, feature_root=False), 3),
            (self.image[:30], self.config, 10),
            (self.image, self.config, 0),
            (self.image, self.config, 100_001),
        ]:
            self.assertIs(backend(image, config, limit), cpu.return_value)
        kernel.assert_not_called()
        self.assertEqual((backend.cpu_images, backend.gpu_images), (5, 0))

    def test_invalid_output_is_discarded(self):
        for status in (-1, 6, OSError("device unavailable")):
            kernel = Mock(side_effect=[status])
            cpu = Mock()
            backend = mac_features.DescriptorBackend(kernel, cpu)
            self.assertIs(backend(self.image, self.config, 5), cpu.return_value)
            self.assertEqual((backend.cpu_images, backend.rows), (1, 0))

    def test_non_contiguous_and_bounds(self):
        src = np.arange(4000, dtype=np.uint8).reshape(50, 80)[:, ::2]
        point = np.array([[1, 2, 3, 4]], dtype=np.float32)

        def kernel(image, width, height, target, peak, edge, points, descriptors, checked, levels):
            self.assertEqual((width, height, target), (40, 50, 5))
            self.assertEqual(ctypes.string_at(image, width*height), src.tobytes())
            ctypes.memmove(points, point.ctypes.data, point.nbytes)
            ctypes.memset(descriptors, 37, 128)
            ctypes.cast(checked, ctypes.POINTER(ctypes.c_int))[0] = 1
            ctypes.cast(levels, ctypes.POINTER(ctypes.c_int))[0] = 6
            return 1

        cpu = Mock()
        backend = mac_features.DescriptorBackend(kernel, cpu)
        actual, descriptors = backend(src, self.config, 5)
        np.testing.assert_array_equal(actual, point)
        np.testing.assert_array_equal(descriptors, np.full((1, 128), 37, dtype=np.uint8))
        for value in (40, -1, np.nan):
            point[0, 0] = value
            self.assertIs(backend(src, self.config, 5), cpu.return_value)
        self.assertEqual((backend.gpu_images, backend.rows, backend.rechecks, backend.cpu_images, backend.scales),
                         (1, 1, 1, 3, 6))

    def test_library_load_failure_uses_original_extractor(self):
        from opensfm import features
        original = features.extract_features_dspsift
        with patch.object(mac_features, "enabled", return_value=True), \
                patch.object(mac_features, "load", side_effect=OSError("not installed")), \
                patch.object(mac_features.runpy, "run_path") as run, patch.object(sys, "path", sys.path[:]):
            mac_features.main()
            run.assert_called_once()
            self.assertIs(features.extract_features_dspsift, original)

    def test_open_sfm_error_propagates_and_restores_extractor(self):
        from opensfm import features
        original = features.extract_features_dspsift

        def run(*unused, **kwargs):
            self.assertIsInstance(features.extract_features_dspsift, mac_features.DescriptorBackend)
            raise RuntimeError("test interrupted")

        with patch.object(mac_features, "enabled", return_value=True), \
                patch.object(mac_features, "load", return_value=Mock()), \
                patch.object(mac_features.runpy, "run_path", side_effect=run), \
                patch.object(sys, "path", sys.path[:]):
            with self.assertRaisesRegex(RuntimeError, "test interrupted"):
                mac_features.main()
            self.assertIs(features.extract_features_dspsift, original)
