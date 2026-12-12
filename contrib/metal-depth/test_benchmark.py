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

    def test_backend_sequence(self):
        record = b"Metal multiview solve 512x512 targets=5 passes="
        initial = record + b"3 geo=-1\n"
        geo0 = record + b"1 geo=0\n"
        geo1 = record + b"1 geo=1\n"
        audit = b"Metal frozen scores count=42 sum=0 max=0 crossings=0\n"
        solve = b"\rEstimated depth-maps..." + initial*3 + geo0 + geo1
        weights = b"Metal patch weights 512x512\n"*5
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "run.txt"
            for mode, data in (("cpu", b""), ("weights", weights), ("solve", solve),
                               ("audit", solve.replace(record, audit+record))):
                log.write_bytes(data*8)
                self.assertEqual(benchmark.verify_backend(log, mode, 8), 0 if mode == "cpu" else 40)
            for mode, data in (("cpu", weights), ("weights", weights*2),
                               ("solve", solve.replace(geo1, geo0)), ("solve", solve+weights),
                               ("solve", solve.replace(initial, b"")), ("audit", solve),
                               ("solve", solve+audit), ("solve", solve+b"Metal depth fallback to CPU")):
                log.write_bytes(data)
                with self.subTest(mode=mode, data=data), self.assertRaises(RuntimeError):
                    benchmark.verify_backend(log, mode, 1)

    def test_fusion_checks_reject_mixed_or_fallback_runs(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "run.txt"
            line = b"Metal fusion reduced 150 of 150 accepted points"
            log.write_bytes(line)
            benchmark.verify_backend(log, "cpu", 1, fusion=True)
            with self.assertRaises(RuntimeError):
                benchmark.verify_backend(log, "cpu", 1)
            for bad in [b"", line + line, line.replace(b"150 of", b"90 of"),
                        line + b"Metal fusion fallback to CPU"]:
                log.write_bytes(bad)
                with self.assertRaises(RuntimeError):
                    benchmark.verify_backend(log, "cpu", 1, fusion=True)

    @staticmethod
    def cloud():
        return (b"ply\nformat binary_little_endian 1.0\nelement vertex 212\n" +
                b"".join(b"property " + name + b"\n" for name in benchmark.POINT_FIELDS) +
                b"end_header\n" + bytes(28 * 212))

    def test_short_and_malformed_cloud(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scene_dense.ply"
            valid = self.cloud()
            for bad in (valid[:-1], valid[:-28*212], valid.replace(b"float32", b"float64"), valid + b"x"):
                path.write_bytes(bad)
                with self.assertRaises(RuntimeError):
                    benchmark.check_cloud(path)

    def test_audit_summary(self):
        def mock_run(cmd, *, cwd, stdout, **kwargs):
            for phase in (-1, -1, -1, 0, 1):
                passes = 3 if phase == -1 else 1
                stdout.write(b"Metal frozen scores count=50 sum=0.2 max=0.13 crossings=1 "
                             b"cpu_only=0 gpu_only=2\n")
                stdout.write(f"Metal multiview solve 32x32 targets=2 passes={passes} "
                             f"geo={phase}\n".encode())
            (cwd / "depth0000.dmap").touch()
            (cwd / "scene_dense.ply").write_bytes(self.cloud())

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(benchmark.subprocess, "run", side_effect=mock_run):
            stats = benchmark.run("scene.mvs", Path(directory) / "audit", 3, 8, "audit")
            self.assertEqual(stats["points"], 212)
            self.assertEqual(stats["score_samples"], 250)
            self.assertAlmostEqual(stats["mean_error"], .004)
            self.assertAlmostEqual(stats["max_error"], .13)
            self.assertEqual(stats["threshold_crossings"], 5)
            self.assertEqual(stats["gpu_only"], 10)

    def test_cli_fusion_only_for_opted_in_metal_trials(self):
        with tempfile.TemporaryDirectory() as directory:
            scene = Path(directory) / "scene.mvs"
            scene.touch()
            def trial(source, root, level, workers, mode, *, fusion):
                return dict(run=root.name, seconds=1.0)

            for enabled in (False, True):
                argv = ["benchmark.py", str(scene), str(Path(directory) / str(enabled))]
                if enabled:
                    argv.append("--metal-fusion")
                with patch.object(benchmark, "EXE", scene), patch.object(benchmark.sys, "argv", argv), \
                        patch.dict(benchmark.os.environ, {"ODM_NO_GPU": ""}), \
                        patch.object(benchmark, "run", side_effect=trial) as run, \
                        patch.object(benchmark.subprocess, "run"), patch("builtins.print"):
                    benchmark.main()
                    self.assertEqual([c.kwargs["fusion"] for c in run.call_args_list],
                                     [False, enabled, enabled, False])

    def test_trial_environment_and_output_reuse(self):
        def mock_run(cmd, *, cwd, env, stdout, **kwargs):
            self.assertEqual(env["ODM_METAL_DEPTH"], expected)
            self.assertEqual(env["OMP_NUM_THREADS"], "8")
            self.assertEqual(cmd[cmd.index("--resolution-level")+1], "3")
            stdout.write(b"Metal depth fallback to CPU at 512x512\n")
            (cwd / "depth0000.dmap").touch()
            (cwd / "scene_dense.ply").touch()

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(benchmark.subprocess, "run", side_effect=mock_run):
            for mode, expected in (("cpu", "0"), ("solve", "solve"), ("weights", "1"), ("audit", "audit")):
                trial = Path(directory) / mode
                with self.assertRaises(RuntimeError):
                    benchmark.run("scene.mvs", trial, 3, 8, mode)
            with self.assertRaises(FileExistsError):
                benchmark.run("scene.mvs", trial, 3, 8, mode)


if __name__ == "__main__":
    unittest.main()
