import json
import tempfile
import unittest
from pathlib import Path

from opendm import gsd
from opendm.boundary import compute_boundary_from_shots
from opendm.shots import has_gps_accuracy


class TestGSD(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.addCleanup(gsd.opensfm_reconstruction_average_gsd.cache_clear)
        self.path = str(Path(tmp.name) / "reconstruction.json")

    @staticmethod
    def shot(x=0, y=0, height=20, **metadata):
        return dict(camera="rgb", rotation=[0., 0., 0.],
                    translation=[-x, -y, -height], **metadata)

    def write(self, shots, n=9):
        points = {str(i): {"coordinates": [i, 0., 0.]} for i in range(n)}
        cameras = {"rgb": {"width": 8000, "focal_x": .5}}
        with open(self.path, "w") as f:
            json.dump([dict(shots=shots, cameras=cameras, points=points)], f)

    def test_current_and_legacy_accuracy(self):
        self.assertTrue(has_gps_accuracy({"gps_accuracy": [3, 3, 9]}))
        self.assertTrue(has_gps_accuracy({"gps_dop": 3}))
        self.assertTrue(has_gps_accuracy({"gps_dop": 0, "gps_accuracy": None}))
        for v in (None, True, [], "3", [3, 3], [3, 3, None], [3, -1, 3], [3, 3, 999999],
                  [3, 3, float('nan')], [3, 3, float('inf')]):
            with self.subTest(v=v):
                self.assertFalse(has_gps_accuracy({"gps_accuracy": v}))

    def test_mixed_shots_and_boundary(self):
        self.write({"a": self.shot(gps_accuracy=[3, 3, 9]),
                    "b": self.shot(10, gps_dop=3),
                    "c": self.shot(0, 10, gps_accuracy=[3, 3, 9]),
                    "missing": self.shot(90, 90, 100),
                    "sentinel": self.shot(100, 100, 100, gps_dop=999999)})
        self.assertAlmostEqual(gsd.opensfm_reconstruction_average_gsd(self.path), .5)
        self.assertAlmostEqual(gsd.cap_resolution(.3, self.path), .45)
        self.assertEqual(gsd.cap_resolution(1, self.path), 1)
        self.assertEqual(gsd.cap_resolution(.3, self.path, ignore_gsd=True), .3)
        self.assertAlmostEqual(gsd.opensfm_reconstruction_average_gsd(self.path, True), 1.3)
        poly = compute_boundary_from_shots(self.path)
        self.assertEqual(len(poly), 4)
        self.assertEqual(max(x for x, y in poly), 10)

    def test_single_ground_point_and_gcp_override(self):
        self.write({"a": self.shot()}, n=1)
        self.assertIsNone(gsd.opensfm_reconstruction_average_gsd(self.path))
        self.assertAlmostEqual(gsd.cap_resolution(.3, self.path, has_gcp=True), .45)

    def test_no_points(self):
        self.write({"a": self.shot(gps_dop=3)}, n=0)
        self.assertIsNone(gsd.opensfm_reconstruction_average_gsd(self.path))

    def test_zero_height_cannot_loop_in_image_scaling(self):
        self.write({"a": self.shot(height=0, gps_dop=3)})
        self.assertEqual(gsd.image_scale_factor(.3, self.path), 1.0)
