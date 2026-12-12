import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from opendm import config, context, metal
from opendm.arghelpers import args_to_dict, find_rerun_stage, save_opts


class TestMetalCLI(unittest.TestCase):
    switches = ["--metal-features", "--metal-depth", "--metal-fusion", "--metal-texture"]

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        for p in (patch.object(config, "args", None), patch.dict(os.environ, {}, clear=False),
                  patch.object(metal.sys, "platform", "darwin"),
                  patch.object(metal.platform, "machine", return_value="arm64"),
                  patch.object(context, "root_path", str(self.root)),
                  patch.object(context, "superbuild_path", str(self.root / "SuperBuild"))):
            p.start()
            self.addCleanup(p.stop)
        os.environ.pop("ODM_NO_GPU", None)
        for path in [Path(metal.depth_binary()), Path(metal.texture_binary()),
                     self.root / "SuperBuild/install/lib/libodm_features.dylib"]:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch(mode=0o755)

    def parse(self, *options):
        args = config.config(["--project-path", str(self.root), "field", *options])
        metal.configure(args)
        return args

    def check_cpu(self, args):
        self.assertEqual(metal.densifier(args), context.omvs_densify_path)
        self.assertEqual(metal.texturer(args), context.mvstex_path)
        for key in ("FEATURES", "FUSION", "DEPTH", "TEXTURE"):
            self.assertNotIn("ODM_METAL_" + key, os.environ)
            self.assertIsNone(getattr(args, "metal_" + key.lower()))

    def test_activation_and_legacy_defaults(self):
        os.environ["ODM_METAL_DEPTH"] = "solve"
        args = self.parse()
        self.check_cpu(args)
        options = self.root / "previous.json"
        options.write_text(json.dumps({k: v for k, v in args_to_dict(args).items()
                                       if not k.startswith("metal_")}))
        for flags, expected in [([], None), (self.switches, "opensfm"),
                                (["--metal-fusion"], "openmvs"), (["--metal-depth"], "openmvs"),
                                (["--metal-texture"], "mvs_texturing")]:
            args = self.parse(*flags)
            stages, _ = find_rerun_stage(options, args, config.rerun_stages, config.processopts)
            self.assertEqual(stages[0] if stages else None, expected)
        args = self.parse(*self.switches)
        self.assertEqual(metal.densifier(args), metal.depth_binary())
        self.assertEqual(metal.texturer(args), metal.texture_binary())
        self.assertEqual(os.environ["ODM_METAL_DEPTH"], "solve")
        for key in ("FEATURES", "FUSION", "TEXTURE"):
            self.assertEqual(os.environ["ODM_METAL_" + key], "1")
        options.write_text(json.dumps(args_to_dict(args)))
        stages, _ = find_rerun_stage(options, self.parse(), config.rerun_stages, config.processopts)
        self.assertEqual(stages[0], "opensfm")

    def test_grouped_project_restarts_before_split(self):
        options = self.root / "options.json"
        for explicit in (True, False):
            groups = self.root / ("custom.txt" if explicit else "image_groups.txt")
            groups.write_text("image.jpg 1\n")
            flags = ["--split-image-groups", str(groups)] if explicit else []
            options.write_text(json.dumps(args_to_dict(self.parse(*flags))))
            for switch in self.switches:
                stages, diff = find_rerun_stage(options, self.parse(*flags, switch),
                                                config.rerun_stages, config.processopts)
                self.assertEqual(stages[0], "dataset")
                self.assertEqual(list(diff), [switch[2:].replace("-", "_")])
            self.assertIsNone(find_rerun_stage(options, self.parse(*flags), config.rerun_stages,
                                               config.processopts)[0])

    def test_resume_after_partial_run_or_removed_intermediates(self):
        path = self.root / "options.json"

        def resume(*flags):
            stages, _ = find_rerun_stage(path, self.parse(*flags), config.rerun_stages, config.processopts)
            return stages[0] if stages else None

        save_opts(path, self.parse("--optimize-disk-space"))
        for switch in self.switches:
            self.assertEqual(resume(switch), "opensfm")
        self.assertIsNone(resume())
        save_opts(path, self.parse("--end-with", "dataset", "--metal-depth"))
        self.assertEqual(resume("--metal-depth"), "opensfm")
        self.assertEqual(resume(), "opensfm")
        save_opts(path, self.parse("--metal-depth"))
        self.assertIsNone(resume("--metal-depth"))
        self.assertEqual(resume(), "openmvs")

        save_opts(path, self.parse("--rerun", "dataset", "--camera-yaw-offset", "12"))
        self.assertEqual(resume("--camera-yaw-offset", "12"), "dataset")
        self.assertEqual(resume("--metal-depth"), "dataset")

    def test_removed_inputs_survive_an_intermediate_options_save(self):
        path = self.root / "options.json"
        folder = self.root / "opensfm/undistorted"
        folder.mkdir(parents=True)
        (folder / "nominal_done.txt").touch()
        save_opts(path, self.parse("--optimize-disk-space"))
        save_opts(path, self.parse())

        def first():
            stages, _ = find_rerun_stage(path, self.parse("--metal-depth"), config.rerun_stages,
                                         config.processopts)
            return stages[0]

        self.assertEqual(first(), "opensfm")
        (folder / "images").mkdir()
        (folder / "tracks.csv").touch()
        self.assertEqual(first(), "opensfm")
        (folder / "reconstruction.json").touch()
        self.assertEqual(first(), "openmvs")

    def test_no_gpu_and_env_win(self):
        self.check_cpu(self.parse(*self.switches, "--no-gpu"))
        self.assertEqual(os.environ["ODM_NO_GPU"], "1")
        os.environ["ODM_NO_GPU"] = "disabled"
        self.check_cpu(self.parse(*self.switches))

    def test_unsupported_and_missing(self):
        with patch.object(metal.platform, "machine", return_value="x86_64"):
            self.check_cpu(self.parse(*self.switches))
        args = self.parse(*self.switches, "--pc-fusion-filter", "merge", "--feature-type", "orb")
        self.assertIsNone(args.metal_fusion)
        self.assertIsNone(args.metal_features)
        self.assertTrue(args.metal_depth)
        Path(metal.depth_binary()).unlink()
        self.check_cpu(self.parse("--metal-depth", "--metal-fusion"))
        args = self.parse("--metal-texture")
        self.assertTrue(args.metal_texture)
        self.assertIsNone(args.metal_depth)
