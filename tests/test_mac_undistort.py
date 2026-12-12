import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from opendm import context
from opendm.mac_undistort import MacImageIO, RemapBackend, load_metal, mac_undistortion
from opensfm import undistort


class TestMacUndistort(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(420)
        self.image = rng.integers(0, 256, (59, 113, 3), dtype=np.uint8)
        self.maps = [np.asfortranarray(rng.uniform(-3, n + 3, (59, 113)), dtype=np.float32)
                     for n in (113, 59)]

    def test_cpu_image_cache(self):
        backend = RemapBackend(cv2, None)
        args = (self.image, *self.maps, cv2.INTER_AREA)
        np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))
        cached = backend.maps
        self.assertTrue(cached[2].flags.c_contiguous)
        backend.remap(*args)
        self.assertIs(backend.maps, cached)
        different = [m.copy() for m in self.maps]
        different[0][:] = 0.
        args = (self.image, *different, cv2.INTER_AREA)
        np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))
        self.assertIsNot(backend.maps, cached)

    def test_fallback_and_busy(self):
        with patch('opendm.mac_undistort.load_metal') as mock:
            kernel = mock.return_value
            kernel.return_value = 4
            backend = RemapBackend(cv2, kernel)
            args = (self.image, *self.maps, cv2.INTER_AREA)
            with backend.gpu_slot:
                np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))
            kernel.assert_not_called()
            for _ in range(2):
                np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))
            kernel.assert_called_once()
            self.assertEqual(backend.count, 0)

    def test_allocation_failure_uses_original_maps_and_disables_cache(self):
        args = (self.image, *self.maps, cv2.INTER_AREA)
        expected = cv2.remap(*args)
        for operation, failures in (("ascontiguousarray", [MemoryError]),
                                    ("ascontiguousarray", [self.maps[0].copy(), MemoryError]),
                                    ("empty_like", [MemoryError])):
            with self.subTest(operation=operation, count=len(failures)):
                kernel = Mock()
                backend = RemapBackend(cv2, kernel)
                # Prepopulate the cache with another camera's maps.
                with backend.gpu_slot:
                    backend.remap(self.image, *(m.copy() for m in self.maps), cv2.INTER_AREA)
                self.assertIsNotNone(backend.maps)
                with patch.object(np, operation, side_effect=failures) as allocation, \
                        patch.object(cv2, "remap", wraps=cv2.remap) as cpu:
                    frames = [backend.remap(*args), backend.remap(*args)]
                    self.assertEqual(allocation.call_count, len(failures))
                    self.assertEqual(cpu.call_count, 2)
                    for call in cpu.call_args_list:
                        self.assertIs(call.args[1], self.maps[0])
                        self.assertIs(call.args[2], self.maps[1])
                for frame in frames:
                    np.testing.assert_array_equal(frame, expected)
                kernel.assert_not_called()
                self.assertIsNone(backend.kernel)
                self.assertIsNone(backend.maps)
                self.assertFalse(backend.gpu_slot.locked())
                self.assertEqual((backend.count, backend.cpu_count), (0, 3))

    def test_opencv_allocation_error_is_not_retried(self):
        backend = RemapBackend(cv2, None)
        with patch.object(cv2, "remap", side_effect=MemoryError) as cpu:
            with self.assertRaises(MemoryError):
                backend.remap(self.image, *self.maps, cv2.INTER_LINEAR)
            cpu.assert_called_once()

    def test_non_rgb_and_mask_bypass(self):
        def unexpected(*args):
            self.fail("kernel must not be called")
        backend = RemapBackend(cv2, unexpected)
        for image, method in ((self.image, cv2.INTER_NEAREST),
                              (self.image[:, :, 0], cv2.INTER_LINEAR),
                              (self.image.astype(np.float32), cv2.INTER_LINEAR)):
            args = (image, *self.maps, method)
            np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))

    def test_scoped_and_disabled(self):
        original = undistort.cv2
        handler = object()
        dataset = SimpleNamespace(io_handler=handler)
        with patch('opendm.mac_undistort.load_metal') as load:
            for flag, env in [(True, ''), (False, '1')]:
                with patch.dict(os.environ, {'ODM_NO_GPU': env}):
                    with self.assertRaises(ValueError):
                        with mac_undistortion(dataset, flag):
                            self.assertIsInstance(dataset.io_handler, MacImageIO)
                            self.assertIsNone(undistort.cv2.kernel)
                            raise ValueError
                self.assertIs(undistort.cv2, original)
                self.assertIs(dataset.io_handler, handler)
            load.assert_not_called()

    def test_lossless_intermediate(self):
        with tempfile.TemporaryDirectory() as tmp:
            name = str(Path(tmp) / "image.tif")
            MacImageIO.imwrite(name, self.image)
            np.testing.assert_array_equal(cv2.imread(name)[:, :, ::-1], self.image)

    @unittest.skipUnless(sys.platform == 'darwin' and os.path.isfile(os.path.join(
        context.superbuild_path, 'install', 'lib', 'libodm_remap.dylib')), 'requires built Metal library')
    def test_metal_matches_opencv(self):
        backend = RemapBackend(cv2, load_metal())
        # Include integer pixels, ties, boundaries and fractional coordinates.
        self.maps[0][0, :7] = [0, -1, 112, 113, 0.5, 5 / 64, 7 / 64]
        self.maps[1][0, :7] = 1
        args = (self.image, *self.maps, cv2.INTER_AREA)
        np.testing.assert_array_equal(backend.remap(*args), cv2.remap(*args))
        self.assertEqual(backend.count, 1)
