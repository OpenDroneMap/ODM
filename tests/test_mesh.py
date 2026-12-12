import shlex
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from opendm import mesh, point_cloud, system
from stages import openmvs


def cloud(points=1):
    header = (b"ply\nformat binary_little_endian 1.0\nelement vertex %d\n"
              b"property float32 x\nproperty float32 y\nproperty float32 z\nend_header\n")
    return header % points + bytes(12 * points)


class TestMesh(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.output = str(self.root / "mesh.ply")
        self.dirty = self.root / "mesh.dirty.ply"

    def test_poisson_failure_discards_partial_mesh_and_keeps_error(self):
        error = system.SubprocessException("PoissonRecon failed", 134)

        def fail(command):
            self.assertIn("PoissonRecon", command)
            self.assertFalse(self.dirty.exists())
            self.dirty.write_bytes(b"partial")
            raise error

        with patch.object(mesh.platform, "machine", return_value="arm64"), patch.object(system, "run", side_effect=fail) as run:
            with self.assertRaises(system.SubprocessException) as caught:
                mesh.screened_poisson_reconstruction("cloud.ply", self.output, threads=2)
        self.assertIs(caught.exception, error)
        self.assertEqual(run.call_count, 2)
        self.assertFalse(self.dirty.exists())
        self.assertFalse((self.root / "mesh-tmp").exists())

    def test_interrupted_mesh_is_discarded_without_retry(self):
        for code in (130, 143):
            def interrupted(cmd):
                self.dirty.write_bytes(b"partial")
                raise system.SubprocessException("cancelled", code)
            with patch.object(system, "run", side_effect=interrupted) as run:
                with self.assertRaises(system.SubprocessException) as error:
                    mesh.screened_poisson_reconstruction("cloud.ply", self.output, threads=8)
                self.assertEqual(error.exception.errorCode, code)
                run.assert_called_once()
                self.assertFalse(self.dirty.exists())

    def test_poisson_missing_or_empty_output(self):
        for empty_file in (False, True):
            with self.subTest(empty_file=empty_file), patch.object(system, "run") as run:
                if empty_file:
                    run.side_effect = lambda command: self.dirty.touch()
                with self.assertRaisesRegex(system.ExitException, "PoissonRecon"):
                    mesh.screened_poisson_reconstruction("cloud.ply", self.output, threads=1)
                run.assert_called_once()
                self.assertFalse(self.dirty.exists())

    def test_poisson_retry_then_cleanup_with_reduced_threads(self):
        def retry(command):
            if "PoissonRecon" in command:
                self.assertFalse(self.dirty.exists())
                self.dirty.write_bytes(b"mesh")
                if "--threads 6" in command:
                    raise system.SubprocessException("Failed", 1)

        with patch.object(mesh.platform, "machine", return_value="arm64"), patch.object(system, "run", side_effect=retry) as run:
            mesh.screened_poisson_reconstruction("cloud.ply", self.output, threads=6)
        first, second, cleanup = [call.args[0] for call in run.call_args_list]
        self.assertIn("--threads 6", first)
        self.assertIn("--threads 3", second)
        self.assertIn("--max-threads 3", cleanup)
        self.assertFalse(self.dirty.exists())

    def test_gridded_cleanup_respects_thread_limit(self):
        with patch.object(system, "run", side_effect=lambda command: self.dirty.touch()) as run:
            mesh.dem_to_mesh_gridded("dsm.tif", self.output, 200000, maxConcurrency=8)
        self.assertIn("--max-threads 8", run.call_args.args[0])

    def _openmvs(self, mode):
        args = SimpleNamespace(
            max_concurrency=8, pc_quality="ultra", pc_filter=5, pc_fusion_filter="fuse",
            pc_fusion_depth_diff=0.01, pc_fusion_reprojection=1.2, pc_skip_geometric=False,
            pc_crop_to_roi=False, optimize_disk_space=False, rerun=None, rerun_all=False,
            rerun_from=None,
        )
        folder = self.root / mode
        folder.mkdir()
        (folder / "scene.mvs").touch()
        tree = SimpleNamespace(opensfm=str(self.root), openmvs=str(folder),
                               openmvs_model=str(folder / "scene_dense_dense_filtered.ply"))
        outputs = dict(tree=tree, undist_image_max_size=8064,
                       reconstruction=SimpleNamespace(photos=[SimpleNamespace(width=8064, height=6048)]))
        stage = openmvs.ODMOpenMVSStage("openmvs", args)
        return stage, outputs, folder

    def test_openmvs_filter_and_tiled_commands_respect_thread_limit(self):
        for mode in ("normal", "tiled", "tiled-skip", "killed"):
            with self.subTest(mode=mode):
                tiled = mode != "normal"
                stage, outputs, folder = self._openmvs(mode)
                args = stage.args
                tree = outputs["tree"]
                args.pc_skip_geometric = mode == "tiled-skip"

                def densify(command):
                    if not tiled:
                        (folder / "scene_dense.mvs").touch()
                        if "--filter-point-cloud" in command:
                            Path(tree.openmvs_model).write_bytes(cloud())
                    elif "--fusion-mode" in command:
                        return
                    elif "--sub-scene-area" in command:
                        (folder / "scene_0001.mvs").touch()
                    elif "--filter-point-cloud" in command:
                        (folder / "scene_0001_dense_dense_filtered.ply").write_bytes(cloud())
                    elif "scene_0001.mvs" in command:
                        (folder / "scene_0001_dense.ply").write_bytes(cloud())
                        if mode == "killed":
                            raise system.SubprocessException("Killed during fusion", 137)
                    else:
                        raise system.SubprocessException("Out of memory", 137)

                with patch.object(openmvs, "has_gpu", return_value=False), patch.object(stage, "update_progress"), \
                        patch.object(system, "run", side_effect=densify) as run:
                    if mode == "killed":
                        with self.assertRaises(system.SubprocessException) as error:
                            stage.process(args, outputs)
                        self.assertEqual(error.exception.errorCode, 137)
                        self.assertFalse(Path(tree.openmvs_model).exists())
                        continue
                    stage.process(args, outputs)
                self.assertIn("--filter-point-cloud", run.call_args.args[0])
                for call in run.call_args_list:
                    tokens = shlex.split(call.args[0])
                    self.assertLessEqual(tokens.count("--geometric-iters"), 1)
                    self.assertEqual(tokens.count("--max-threads"), 1)
                    self.assertEqual(tokens[tokens.index("--max-threads") + 1], "8")

    def test_openmvs_cancellation_and_filter_memory_fallback(self):
        for phase, code in (("densify", 143), ("filter", 143), ("filter", 137), ("filter", 3221226505)):
            with self.subTest(phase=phase, code=code):
                stage, outputs, folder = self._openmvs(f"{phase}-{code}")
                output = Path(outputs["tree"].openmvs_model)

                def run(command):
                    if phase == "filter" and "--filter-point-cloud" not in command:
                        (folder / "scene_dense.mvs").touch()
                        (folder / "scene_dense.ply").write_bytes(cloud())
                        return
                    if phase == "filter":
                        output.write_bytes(b"partial")
                    raise system.SubprocessException("stopped", code)

                with patch.object(openmvs, "has_gpu", return_value=False), patch.object(stage, "update_progress"), \
                        patch.object(system, "run", side_effect=run) as tool:
                    if code == 143:
                        with self.assertRaises(system.SubprocessException) as caught:
                            stage.process(stage.args, outputs)
                        self.assertEqual(caught.exception.errorCode, code)
                        self.assertFalse(output.exists())
                    else:
                        stage.process(stage.args, outputs)
                        self.assertEqual(output.read_bytes(), cloud())
                    self.assertEqual(tool.call_count, 1 if phase == "densify" else 2)

    def test_failed_or_incomplete_second_tile_prevents_merge(self):
        for mode in ("exit1", "missing", "truncated", "filter", "cached"):
            with self.subTest(mode=mode):
                stage, outputs, folder = self._openmvs(mode)
                stage.args.pc_filter = 5 if mode == "filter" else 0
                second = folder / "scene_0002_dense_dense_filtered.ply"
                if mode == "cached":
                    second.write_bytes(cloud()[:-1])

                def run(command):
                    if "--fusion-mode" in command:
                        return
                    if "--sub-scene-area" in command:
                        for i in (1, 2):
                            (folder / f"scene_{i:04}.mvs").touch()
                    elif "scene_0001" in command:
                        suffix = "_dense_dense_filtered" if "--filter-point-cloud" in command else "_dense"
                        (folder / f"scene_0001{suffix}.ply").write_bytes(cloud())
                    elif "scene_0002" in command:
                        if "--filter-point-cloud" in command:
                            second.write_bytes(cloud()[:-1])
                        elif mode != "missing":
                            data = cloud()[:-1] if mode == "truncated" else cloud()
                            (folder / "scene_0002_dense.ply").write_bytes(data)
                            if mode == "exit1":
                                raise system.SubprocessException("fusion failed", 1)
                    else:
                        raise system.SubprocessException("memory", 3221226505)

                with patch.object(openmvs, "has_gpu", return_value=False), patch.object(stage, "update_progress"), \
                        patch.object(system, "run", side_effect=run), patch.object(openmvs, "fast_merge_ply") as merge:
                    expected = system.SubprocessException if mode == "exit1" else system.ExitException
                    with self.assertRaises(expected):
                        stage.process(stage.args, outputs)
                    merge.assert_not_called()
                self.assertFalse(Path(outputs["tree"].openmvs_model).exists())

    def test_tile_merge_checks_layout_and_stages_publication(self):
        tiles = [self.root / "a.ply", self.root / "b.ply"]
        tiles[0].write_bytes(cloud())
        tiles[1].write_bytes(cloud().replace(b"float32 z", b"int32 z"))
        with self.assertRaises(system.ExitException):
            openmvs._publish_tiles(tiles, self.output)
        tiles[1].write_bytes(cloud(2))
        with patch.object(openmvs, "fast_merge_ply", side_effect=lambda paths, dst: Path(dst).write_bytes(cloud())):
            with self.assertRaises(system.ExitException):
                openmvs._publish_tiles(tiles, self.output)
        self.assertFalse(Path(self.output).exists())
        openmvs._publish_tiles(tiles, self.output)
        self.assertEqual(Path(self.output).read_bytes(), cloud(3))

    def test_merge_streams_binary_ply_payloads(self):
        header = b"ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty uchar red\nend_header\n"
        payloads = [bytes(range(256)) * 4097, b"\x00\xff\n"]
        paths = [self.root / "a.ply", self.root / "b.ply"]
        for path, data in zip(paths, payloads):
            path.write_bytes(header % len(data) + data)
        with patch.object(shutil, "copyfileobj", wraps=shutil.copyfileobj) as copy:
            point_cloud.fast_merge_ply(paths, self.output)
        self.assertEqual(copy.call_count, 2)
        for call in copy.call_args_list:
            self.assertGreater(call.kwargs["length"], 0)
        combined = b"".join(payloads)
        self.assertEqual(Path(self.output).read_bytes(), header % len(combined) + combined)
