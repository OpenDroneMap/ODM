"""Portable checks for the full survey benchmark."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import compare_surveys as survey


class SurveyChecks(unittest.TestCase):
    def test_similarity(self):
        y = np.random.default_rng(6).normal(size=(10, 3))
        x = 1.05 * Rotation.from_rotvec([0., .23, -.7]).apply(y) + [4200, 100, -20]
        scale, rot, shift = survey.fit(x, y)
        self.assertAlmostEqual(scale, 1.05)
        self.assertAlmostEqual(np.linalg.det(rot), 1.)
        np.testing.assert_allclose(scale * (y @ rot) + shift, x, atol=1e-9, rtol=0.)
        with self.assertRaises(ValueError):
            survey.fit(y[:2], x[:2])
        with self.assertRaises(ValueError):
            survey.fit(np.zeros_like(y), x)

    def make_project(self, path, shift):
        sfm = path / "opensfm"
        (sfm / "features").mkdir(parents=True)
        (sfm / "stats").mkdir()
        (path / "odm_filterpoints").mkdir()
        shots = {str(i): dict(translation=[-x, -y, -shift], rotation=[0., 0., 0.])
                 for i, (x, y) in enumerate([(1., 0.), (2., 0.), (0., 1.)])}
        (sfm / "reconstruction.json").write_text(json.dumps([dict(shots=shots)]))
        stats = dict(reconstruction_statistics=dict(reconstructed_shots_count=3,
                     reconstructed_points_count=24, reprojection_error_pixels=.35),
                     processing_statistics=dict(steps_times={"Feature Extraction": .5}))
        (sfm / "stats/stats.json").write_text(json.dumps(stats))
        (path / "benchmark.txt").write_text("".join(f"{i} runtime: 1 seconds\n" for i in range(13)))
        (path / "log.json").write_text(json.dumps(dict(success=True)))
        np.savez(sfm / "features/test.npz", points=np.zeros(4), colors=np.zeros(3),
                 descriptors=np.array([int(shift != 0)]))
        ply = path / "odm_filterpoints/point_cloud.ply"
        fields = [f"property float {k}" for k in "x y z nx ny nz".split()]
        fields += [f"property uchar {k}" for k in "red blue green views".split()]
        samples = np.zeros((25, 7), dtype="<f4")
        samples[:, :2] = np.indices((5, 5)).reshape(2, -1).T
        samples[:, 2] = shift
        samples.view("u1")[:, -1] = 3
        ply.write_bytes(("ply\nformat binary_little_endian 1.0\nelement vertex 25\n" +
                         "\n".join(fields) + "\nend_header\n").encode() + samples.tobytes())
        return ply

    def test_complete_survey_and_truncated_cloud(self):
        with tempfile.TemporaryDirectory() as root:
            a, b = Path(root) / "cpu", Path(root) / "metal"
            self.make_project(a, 0.)
            ply = self.make_project(b, 4.)
            summary = survey.compare(a, b)
            self.assertEqual(summary["features"]["descriptors"]["changed"], 1)
            self.assertEqual(summary["camera_mm"], [0., 0., 0.])
            for role in ("reference", "candidate"):
                self.assertEqual(summary[role]["three_view_pct"], 100.)
                self.assertEqual(summary[role]["total_seconds"], 13.)
                self.assertEqual(summary[role]["nearest_from_other_mm"], [0., 0., 0.])
                self.assertEqual(summary[role]["local_plane_mm"], [0., 0., 0.])
            ply.write_bytes(ply.read_bytes()[:-1])
            with self.assertRaises(ValueError):
                survey.read_cloud(b)
