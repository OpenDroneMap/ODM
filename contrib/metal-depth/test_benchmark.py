"""Fast platform-independent checks for the depth benchmark and map reader."""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import benchmark
import compare_depths


class DepthChecks(unittest.TestCase):
    def test_planar_depth_and_mask(self):
        for side in range(8, 12):
            y, x = np.mgrid[:side, :side+2]
            a = 1. / (1. + 0.0005*x + 0.002*y)
            b = a.copy()
            b[1, 1] += 0.006
            good = np.ones_like(a, dtype=bool)
            residual = compare_depths.roughness(a, b, good)
            self.assertGreater(residual.shape[1], 1)
            self.assertAlmostEqual(residual[1, 0], .006)
            self.assertAlmostEqual(residual[0].max(), 0.)
            good[0, 1] = False
            masked = compare_depths.roughness(a, b, good)
            self.assertAlmostEqual(masked.max(), 0.)
            self.assertEqual(masked.shape[1], residual.shape[1]-1)

    def test_map_size_validation(self):
        header = (struct.pack("<2sBx4I2fH", b"DR", 7, 6, 4, 3, 2, 0., 10., 5)
                  + b"a.tif" + struct.pack("<III21d", 2, 4, 9, *range(21)))
        planes = np.arange(30, dtype="<f4").tobytes()
        with tempfile.TemporaryDirectory() as directory:
            src = Path(directory) / "example.dmap"
            src.write_bytes(header + planes)
            grid, ids, camera, values = compare_depths.load(src)
            self.assertEqual(grid, ("a.tif", 6, 4, 3, 2))
            self.assertEqual(ids, (4, 9))
            self.assertEqual(camera[-1], 20)
            np.testing.assert_array_equal(values, [[0., 1., 2.], [3., 4., 5.]])
            del values
            src.write_bytes(header + planes[:-1])
            with self.assertRaises(ValueError):
                compare_depths.load(src)

    def test_disallow_false_gpu_timings_and_output_reuse(self):
        def mock_run(cmd, *, cwd, env, stdout, **kwargs):
            self.assertEqual(env["ODM_METAL_DEPTH"], "1")
            self.assertEqual(env["OMP_NUM_THREADS"], "8")
            self.assertEqual(cmd[cmd.index("--resolution-level")+1], "3")
            stdout.write(b"Metal depth fallback to CPU at 512x512\n")
            (cwd / "depth0000.dmap").touch()
            (cwd / "scene_dense.ply").touch()

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(benchmark.subprocess, "run", side_effect=mock_run):
            trial = Path(directory) / "trial"
            with self.assertRaises(RuntimeError):
                benchmark.run("scene.mvs", trial, 3, 8, True)
            with self.assertRaises(FileExistsError):
                benchmark.run("scene.mvs", trial, 3, 8, True)


if __name__ == "__main__":
    unittest.main()
