import shlex
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from opendm import mesh, point_cloud, system
from stages import openmvs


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

    def test_openmvs_filter_and_tiled_commands_respect_thread_limit(self):
        args = SimpleNamespace(
            max_concurrency=8, pc_quality="ultra", pc_filter=5, pc_fusion_filter="fuse",
            pc_fusion_depth_diff=0.01, pc_fusion_reprojection=1.2, pc_skip_geometric=False,
            pc_crop_to_roi=False, optimize_disk_space=False, rerun=None, rerun_all=False,
            rerun_from=None,
        )
        for mode in ("normal", "tiled", "tiled-skip", "killed"):
            with self.subTest(mode=mode):
                tiled = mode != "normal"
                args.pc_skip_geometric = mode == "tiled-skip"
                folder = self.root / mode
                folder.mkdir()
                (folder / "scene.mvs").touch()
                tree = SimpleNamespace(opensfm=str(self.root), openmvs=str(folder),
                                       openmvs_model=str(folder / "scene_dense_dense_filtered.ply"))
                outputs = dict(tree=tree, undist_image_max_size=8064,
                               reconstruction=SimpleNamespace(photos=[SimpleNamespace(width=8064, height=6048)]))
                stage = openmvs.ODMOpenMVSStage("openmvs", args)

                def densify(command):
                    if not tiled:
                        (folder / "scene_dense.mvs").touch()
                    elif "--fusion-mode" in command:
                        return
                    elif "--sub-scene-area" in command:
                        (folder / "scene_0001.mvs").touch()
                    elif "--filter-point-cloud" in command:
                        (folder / "scene_0001_dense_dense_filtered.ply").touch()
                    elif "scene_0001.mvs" in command:
                        (folder / "scene_0001_dense.ply").touch()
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
