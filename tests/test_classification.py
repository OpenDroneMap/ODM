"""Small offline classification, metadata and restart checks."""
import base64
import json
import os
import shlex
from pathlib import Path
import tempfile
import unittest
from argparse import Namespace
from unittest.mock import patch

import numpy as np
import pdal

from opendm import ground, opc, point_cloud, system
from opendm.dem import commands
from scripts import check_ground


def options(rectify=False):
    return Namespace(pc_classify=True, pc_rectify=rectify, pc_csv=False, pc_las=False,
                     pc_ept=False, pc_copc=False, smrf_cell=.5, smrf_scalar=1.25,
                     smrf_slope=.15, smrf_threshold=.25, smrf_window=18., max_concurrency=8,
                     optimize_disk_space=False, rerun=None, rerun_all=False, rerun_from=None)


def hillside():
    # 2% east slope and 3% north slope, with deterministic 12 mm noise.
    y, x = np.mgrid[0:52:.125, 0:60:.125]
    surface = 30. + .02*x + .03*y + np.random.default_rng(2).normal(0, .012, x.shape)
    roof = (x >= 12) & (x <= 25) & (y >= 12) & (y <= 26)
    pad = (x >= 35) & (x <= 39) & (y >= 32) & (y <= 37)
    z = surface + roof*8. + pad*.45
    points = np.zeros(x.size, dtype=[('X', 'f8'), ('Y', 'f8'), ('Z', 'f8'), ('Classification', 'u1'),
                                     ('ReturnNumber', 'u1'), ('NumberOfReturns', 'u1')])
    for key, arr in zip('XYZ', [x, y, z]):
        points[key] = arr.ravel()
    points['NumberOfReturns'] = points['ReturnNumber'] = 1
    points['Classification'] = np.where((pad | roof).ravel(), 6, 2)
    return points, roof.ravel(), pad.ravel()


def write_cloud(path, labels, record=None):
    arr = np.zeros(len(labels), dtype=[('X', 'f8'), ('Y', 'f8'), ('Z', 'f8'), ('Classification', 'u1')])
    arr['X'] = np.arange(len(labels), dtype=float)
    arr['Classification'] = labels
    writer = dict(type="writers.las", filename=str(path), compression=True)
    if record is not None:
        writer['vlrs'] = [dict(user_id="ODM", record_id=2, description=record,
                               data=base64.b64encode(b"sample").decode())]
    pdal.Pipeline(json.dumps([writer]), arrays=[arr]).execute()


class TestGroundChecks(unittest.TestCase):
    def test_merge_publishes_only_complete_clouds(self):
        old = b"prior cloud"
        self.output.write_bytes(old)

        def writer(cmd):
            dst = Path(shlex.split(cmd)[-1])
            self.assertNotEqual(dst, self.output)
            self.assertEqual(dst.parent.parent, self.root)
            if mode == "interrupted":
                dst.write_bytes(b"partial")
                raise system.SubprocessException("interrupted", 143)
            write_cloud(dst, [2] * (1 if mode == "short" else count))

        count = 2 * ground._header(self.path)["num_points"]
        with patch.object(system, "run", side_effect=writer):
            for mode, error in (("interrupted", system.SubprocessException), ("short", system.ExitException)):
                with self.assertRaises(error):
                    point_cloud.merge([str(self.path)] * 2, str(self.output))
                self.assertEqual(self.output.read_bytes(), old)
            mode = "complete"
            point_cloud.merge([str(self.path)] * 2, str(self.output))
            self.assertEqual(ground._header(self.output)["num_points"], count)

    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.path = self.root / 'original cloud.laz'
        self.output = self.root / 'output.laz'
        write_cloud(self.path, [2, 2, 1, 1, 1], "Ground control")

    def test_embedded_record_is_restored_once(self):
        before = self.path.read_bytes()
        for record in (None, ''):
            write_cloud(self.output, [2, 2, 6, 1, 3], record)
            result = ground.check_candidate(self.path, self.output, ground._ground_summary(self.path))
            self.assertEqual((result.count, result.ground), (5, 2))
            self.assertEqual(ground._odm_records(ground._header(self.output)),
                             ground._odm_records(ground._header(self.path)))
        self.assertEqual(self.path.read_bytes(), before)

    def test_swapped_ground_mask_is_rejected_even_if_counts_match(self):
        write_cloud(self.output, [2, 1, 2, 1, 1])
        with self.assertRaisesRegex(system.ExitException, 'ground mask'):
            ground.check_candidate(self.path, self.output, ground._ground_summary(self.path))

    def test_incomplete_output_never_replaces_source(self):
        before = self.path.read_bytes()
        def truncate(src, dst, *args):
            write_cloud(dst, [2, 2, 1])
        with patch.object(commands.pdal, 'run_pdaltranslate_smrf', side_effect=truncate), \
                self.assertRaisesRegex(system.ExitException, 'point count'):
            commands.classify(str(self.path), 1.25, .15, .5, 18.)
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(list(self.root.iterdir()), [self.path])

    def test_optional_classifier_failure_preserves_ground_and_siblings(self):
        before = self.path.read_bytes()
        sibling = self.root / 'original cloud.classified.laz'
        sibling.write_bytes(b'unrelated')
        def bad_output(*args, **kwargs):
            [tmp] = [p for p in self.root.iterdir() if p.is_dir()]
            write_cloud(tmp / self.path.name, [1, 1, 1, 1, 1])
        with patch.object(opc, 'get_model', return_value='model'), \
                patch.object(opc, 'run', side_effect=bad_output), patch.object(opc.log, 'ODM_WARNING') as warn:
            ok = opc.classify(str(self.path), expected_ground=ground._ground_summary(self.path))
        self.assertFalse(ok)
        self.assertIn('ground mask', warn.call_args.args[0])
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(sibling.read_bytes(), b'unrelated')
        self.assertEqual(len(list(self.root.iterdir())), 2)

    def test_stale_cloud_marker_and_failed_retry(self):
        tree = Namespace(odm_georeferencing=str(self.root), odm_georeferencing_model_laz=str(self.path))
        args = options()
        marker = self.root / 'pc_classify_done.txt'
        marker.write_text("old")
        os.utime(marker, (1, 1))
        summary = ground._ground_summary(self.path)
        with patch.object(commands, 'classify', return_value=summary) as smrf, \
                patch.object(point_cloud, 'classify', return_value=True) as classify:
            point_cloud.post_point_cloud_steps(args, tree)
            self.assertIn("SMRF ground points: 2 of 5", marker.read_text())
            classify.assert_called_once_with(str(self.path), 8, expected_ground=summary)
            point_cloud.post_point_cloud_steps(args, tree)
            smrf.assert_called_once()
            smrf.side_effect = RuntimeError('test interrupt')
            with self.assertRaises(RuntimeError):
                point_cloud.post_point_cloud_steps(args, tree, rerun=True)
            self.assertFalse(marker.exists())

    def test_legacy_and_partial_markers(self):
        tree = Namespace(odm_georeferencing=str(self.root), odm_georeferencing_model_laz=str(self.path))
        args = options()
        args.smrf_cell = None
        marker = self.root / 'pc_classify_done.txt'
        marker.write_text('Classify: smrf\nScalar: 1.25\nSlope: 0.15\nThreshold: 0.25\nWindow: 18.0\n')
        self.assertFalse(point_cloud.classification_pending(args, tree))
        args.smrf_threshold = .5
        self.assertTrue(point_cloud.classification_pending(args, tree))
        args.smrf_threshold = .25
        marker.write_text('Classify: smrf\n')
        self.assertTrue(point_cloud.classification_pending(args, tree))
        marker.write_bytes(b'\xff')
        self.assertTrue(point_cloud.classification_pending(args, tree))
        args.pc_classify = False
        self.assertFalse(point_cloud.classification_pending(args, tree))

    def test_existing_cloud_retries_missing_classification_and_refreshes_dtm(self):
        from opendm.types import ODM_Tree
        from stages import odm_georeferencing as geo, odm_dem as dem
        tree = ODM_Tree(str(self.root))
        Path(tree.odm_georeferencing).mkdir(exist_ok=True)
        tree.odm_georeferencing_model_laz = str(self.path)
        args = options()
        model = Namespace(has_gcp=lambda: False, is_georeferenced=lambda: True,
                          has_geotagged_photos=lambda: True)
        state = dict(tree=tree, reconstruction=model, large=False)
        stage = geo.ODMGeoreferencingStage('odm_georeferencing', args)
        with patch.object(commands, 'classify', return_value=ground._ground_summary(self.path)) as smrf, \
                patch.object(point_cloud, 'classify', return_value=True):
            stage.process(args, state)
            self.assertTrue(state['ground_updated'])
            stage.process(args, state)
            smrf.assert_called_once()

        args.dsm, args.dtm, args.dem_euclidean_map = False, True, False
        args.dem_resolution, args.ignore_gsd, args.dem_gapfill_steps = 5., False, 3
        args.dem_decimation, args.crop, args.boundary = 1, 0, None
        args.tiles = args.cog = False
        Path(tree.path("odm_dem")).mkdir(exist_ok=True)
        Path(tree.path("odm_dem", "dtm.tif")).touch()
        stage = dem.ODMDEMStage('odm_dem', args)
        with patch.object(dem.gsd, 'cap_resolution', return_value=5.), \
                patch.object(dem, 'add_raster_meta_tags'), patch.object(stage, 'update_progress'), \
                patch.object(commands, 'get_dem_radius_steps', return_value=[.1]), \
                patch.object(commands, 'create_dem') as create:
            stage.process(args, state)
            create.assert_called_once()
            state.pop('ground_updated')
            stage.process(args, state)
            create.assert_called_once()

    def test_merged_cloud_retries_missing_classification(self):
        from opendm.types import ODM_Tree
        from stages import splitmerge
        tree = ODM_Tree(str(self.root))
        for folder in (tree.odm_georeferencing, tree.submodels_path, tree.odm_report):
            Path(folder).mkdir(exist_ok=True)
        tree.odm_georeferencing_model_laz = str(self.path)
        Path(tree.odm_georeferencing, 'odm_georeferenced_model.bounds.gpkg').touch()
        Path(tree.odm_report, 'shots.geojson').touch()
        Path(tree.path('cameras.json')).touch()
        args = options()
        args.merge = 'pointcloud'
        stage = splitmerge.ODMMergeStage('merge', args)
        with patch.object(commands, 'classify', return_value=ground._ground_summary(self.path)) as smrf, \
                patch.object(point_cloud, 'classify', return_value=True), \
                patch.object(stage, 'last_stage'), patch.object(stage, 'update_progress'):
            for _ in range(2):
                stage.process(args, dict(tree=tree, reconstruction=None, large=True))
            tree.odm_georeferencing_model_laz = str(self.root / 'no-input.laz')
            with patch.object(splitmerge, 'get_submodel_paths', return_value=[]), \
                    patch.object(point_cloud, 'post_point_cloud_steps') as process:
                stage.process(args, dict(tree=tree, reconstruction=None, large=True))
                process.assert_not_called()
            smrf.assert_called_once()

    def test_ground_digest_is_independent_of_chunk_boundaries(self):
        whole = ground._ground_summary(self.path)
        for size in (1, 2, 3, 4, 5, 6):
            self.assertEqual(ground._ground_summary(self.path, chunk_size=size), whole)

    def test_rectification_and_marker_follow_the_new_cloud(self):
        tree = Namespace(odm_georeferencing=str(self.root), odm_georeferencing_model_laz=str(self.path))
        args = options(rectify=True)
        marker = self.root / 'pc_classify_done.txt'
        summary = ground._ground_summary(self.path)
        before = self.path.read_bytes()

        def failed(**kwargs):
            self.assertNotEqual(kwargs['input'], kwargs['output'])
            Path(kwargs['output']).write_bytes(b"partial")
            raise RuntimeError("interrupted")

        def extend(**kwargs):
            write_cloud(kwargs["output"], [2, 2, 1, 1, 1, 2])

        with patch.object(commands, 'classify', return_value=summary) as smrf, \
                patch.object(point_cloud, 'classify', return_value=True), \
                patch.object(commands, 'run_rectification', side_effect=failed) as rectify:
            point_cloud.post_point_cloud_steps(args, tree)
            self.assertEqual(self.path.read_bytes(), before)
            self.assertNotIn("Rectified: yes", marker.read_text())
            rectify.side_effect = extend
            point_cloud.post_point_cloud_steps(args, tree)
            self.assertIn("Rectified: yes", marker.read_text())
            self.assertEqual(ground._ground_summary(self.path).count, 6)
            point_cloud.post_point_cloud_steps(args, tree)
            self.assertEqual(rectify.call_count, 2)
            smrf.assert_called_once()

    def test_smrf_on_sloped_ground_and_elevated_objects(self):
        points, roof, pad = hillside()
        before = points.copy()
        mask = check_ground.smrf(points, .5, .25)
        np.testing.assert_array_equal(points, before)
        self.assertGreater(mask[~(roof | pad)].mean(), .99)
        self.assertLess(mask[roof].mean(), .01)
        self.assertLess(mask[pad].mean(), .1)
        study = check_ground.diagnostics(points, [.5], [.5, .25])
        self.assertLess(study['candidates'][1]['was_building'], study['candidates'][0]['was_building'])
        self.assertGreater(study['input']['cells_at_least_10'], 0)
