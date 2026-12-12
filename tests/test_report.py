import datetime
import os
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from opendm import log, types
from stages import odm_report


class TestTimings(unittest.TestCase):
    def test_all_stages_have_timings_on_success_and_error(self):
        for success in (True, False):
            with self.subTest(success=success):
                logger = log.ODMLogger()
                logger.init_json_output(['unused'], SimpleNamespace())
                now = logger.start_time
                logger.log_json_stage_run('dataset', now)
                logger.log_json_stage_run('opensfm', now + datetime.timedelta(seconds=2.25))
                with patch.object(log, 'datetime', wraps=datetime) as clock:
                    clock.datetime.now.return_value = now + datetime.timedelta(seconds=6)
                    clock.datetime.fromisoformat = datetime.datetime.fromisoformat
                    if success:
                        logger.log_json_success()
                    else:
                        logger.log_json_stage_error('failed', 1)
                first, second = logger.json['stages']
                self.assertEqual(first['endTime'], second['startTime'])
                self.assertEqual(second['endTime'], logger.json['endTime'])
                self.assertEqual((first['totalTime'], second['totalTime']), (2.25, 3.75))
                self.assertEqual(logger.json['success'], success)

    def test_duration_rounding(self):
        self.assertEqual(odm_report.hms(4.1), '4s')
        self.assertEqual(odm_report.hms(2688.74), '44m:49s')
        self.assertEqual(odm_report.hms(3599.8), '1h:0m:0s')


class TestReport(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.tree = types.ODM_Tree(str(root))
        self.report = root / 'odm_report'
        self.report.mkdir()
        (self.report / 'shots.geojson').touch()
        (self.report / 'camera_mappings.npz').touch()
        self.source = root / 'opensfm' / 'stats' / 'stats.json'
        self.source.parent.mkdir(parents=True)
        self.stats = self.report / 'stats.json'
        self.args = SimpleNamespace(
            rerun=None, rerun_all=False, rerun_from=None, skip_report=False,
            crop=0, boundary=None, fast_orthophoto=False, dsm=True, dtm=True)
        self.stage = odm_report.ODMReport('odm_report', self.args)
        self.outputs = {'tree': self.tree, 'reconstruction': Mock(), 'start_time': datetime.datetime.now()}

    @patch.object(odm_report.OSFMContext, 'export_report')
    def test_missing_statistics(self, export):
        self.stage.process(self.args, self.outputs)
        self.source.write_text('{}')
        self.stage.process(self.args, self.outputs)
        self.source.write_text('{"reconstruction_statistics": {"components": 1}}')
        self.stage.process(self.args, self.outputs)
        pc = Path(self.tree.filtered_point_cloud)
        pc.parent.mkdir()
        pc.touch()
        pc.with_suffix('.info.json').write_text('{}')
        self.stage.process(self.args, self.outputs)
        export.assert_not_called()
        self.assertFalse(self.stats.exists())

    @patch.object(odm_report.OSFMContext, 'export_report')
    def test_cached_statistics_can_rebuild_a_missing_pdf(self, export):
        cached = {
            'reconstruction_statistics': {'components': 1},
            'point_cloud_statistics': {'stats': {'statistic': [{'count': 12}]}},
            'dtm_statistics': {'max': 4, 'source': 'preview'},
        }
        self.stats.write_text(json.dumps(cached))
        self.stage.process(self.args, self.outputs)
        pdf = self.report / 'report.pdf'
        export.assert_called_once_with(str(pdf), cached, rerun=False)
        pdf.touch()
        self.stage.process(self.args, self.outputs)
        self.assertEqual(export.call_count, 1)

    @patch.object(odm_report.OSFMContext, 'export_report')
    def test_repaired_cloud_invalidates_cached_statistics(self, export):
        pc = Path(self.tree.odm_georeferencing_model_laz)
        pc.parent.mkdir()
        pc.touch()
        info = pc.with_suffix('.info.json')
        info.write_text('{}')
        self.stats.write_text('{"reconstruction_statistics": {"components": 1}}')
        (self.report / 'report.pdf').touch()
        self.source.write_text(self.stats.read_text())
        os.utime(self.stats, (1, 1))
        os.utime(info, (1, 1))
        with patch.object(odm_report, 'export_info_json') as refresh:
            self.stage.process(self.args, dict(self.outputs))
            refresh.assert_called_once_with(str(pc), str(info))
        export.assert_not_called()

    @patch.object(odm_report.OSFMContext, 'export_report')
    def test_dem_statistics_saved_with_report(self, export):
        self.source.write_text('{"reconstruction_statistics": {"components": 1}}')
        pc = Path(self.tree.odm_georeferencing_model_laz)
        pc.parent.mkdir()
        pc.touch()
        bounds = dict(minx=0, miny=0, maxx=10, maxy=20)
        info = {'stats': {'bbox': {'native': {'bbox': bounds}}, 'statistic': [{'count': 12}]}}
        pc.with_suffix('.info.json').write_text(json.dumps(info))
        dem = Path(self.tree.path('odm_dem'))
        dem.mkdir()
        for name in ['dsm.tif', 'dtm.tif']:
            (dem / name).touch()
        with patch.object(odm_report.system, 'run'), \
             patch.object(odm_report.gsd, 'opensfm_reconstruction_average_gsd', return_value=0.4), \
             patch.object(odm_report, 'get_raster_stats', side_effect=[[{'max': 12}], [{'max': 4}]]), \
             patch.object(odm_report, 'generate_colored_hillshade', return_value=[''] * 3):
            self.stage.process(self.args, self.outputs)
        saved = json.loads(self.stats.read_text())
        self.assertEqual(saved['dsm_statistics']['max'], 12)
        self.assertEqual(saved['dtm_statistics']['max'], 4)
        self.assertEqual(saved['dtm_statistics']['source'], 'preview')
        self.assertEqual(saved['dsm_statistics']['width'], 1400)
        self.assertEqual(saved, export.call_args.args[1])
        self.assertEqual(saved['odm_processing_statistics']['average_gsd'], 0.4)
