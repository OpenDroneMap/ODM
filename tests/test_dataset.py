import argparse
import json
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image
from opendm import system
from stages import dataset


class TestImageCache(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / 'survey'
        self.images = self.root / 'images'
        self.images.mkdir(parents=True)
        self.db = self.root / 'images.json'
        self.db.write_text('[{"filename":"old.JPG"}]')
        self.args = argparse.Namespace(project_path=str(self.root), name='survey',
                                       rerun_all=False, rerun_from=None, rerun=None)
        self.old = self.images / 'old.JPG'
        Image.new('RGB', (4, 4)).save(self.old)

    def test_added_photo_stops_cli_before_app_and_log(self):
        previous = self.root / 'log.json'
        previous.write_text('previous run')
        Image.new('RGB', (4, 4)).save(self.images / 'new.jpg')
        self.args.project_path = str(self.root.parent)
        with patch('opendm.config.config', return_value=self.args), \
             patch('opendm.progress.progressbc.set_project_name'), \
             patch('stages.odm_app.ODMApp') as app, \
             patch('opendm.log.ODM_ERROR') as error, \
             self.assertRaises(SystemExit) as result:
            runpy.run_path('run.py', run_name='__main__')
        self.assertEqual(result.exception.code, 1)
        self.assertIn('1 added, 0 removed', error.call_args.args[0])
        self.assertIn('--rerun-from dataset', error.call_args.args[0])
        app.assert_not_called()
        self.assertEqual(previous.read_text(), 'previous run')
        self.assertFalse((self.root / '.dataset.running').exists())

    def test_replaced_photo_under_same_name(self):
        self.db.write_text(json.dumps([{'filename': 'old.JPG', 'source_bytes': self.old.stat().st_size}]))
        dataset.check_image_cache(self.args)
        self.old.write_bytes(b'partial')
        with self.assertRaisesRegex(system.ExitException, '1 changed size'):
            dataset.check_image_cache(self.args)

    def test_removed_or_renamed_photo(self):
        self.old.rename(self.images / 'renamed.jpg')
        with self.assertRaisesRegex(system.ExitException, '1 added, 1 removed'):
            dataset.check_image_cache(self.args)
        (self.images / 'renamed.jpg').unlink()
        with self.assertRaisesRegex(system.ExitException, '0 added, 1 removed'):
            dataset.check_image_cache(self.args)

    def test_explicit_rebuilds_and_recovery(self):
        self.old.unlink()
        self.args.rerun_from = ['opensfm']
        with self.assertRaises(system.ExitException):
            dataset.check_image_cache(self.args)
        self.args.rerun_from = ['dataset', 'opensfm']
        dataset.check_image_cache(self.args)
        self.args.rerun_from = None
        self.args.rerun_all = True
        dataset.check_image_cache(self.args)
        self.args.rerun_all = False
        (self.root / '.dataset.running').touch()
        dataset.check_image_cache(self.args)

    def test_excludes_masks_video_frames_and_corrupt_files(self):
        self.db.write_text(json.dumps([{'filename': 'old.JPG'}, {'filename': 'frame1.jpg'}]))
        (self.images / 'frames.json').write_text('["frame1.jpg", "frame2.jpg"]')
        for name in ['old_mask.png', 'frame2.jpg']:
            Image.new('RGB', (4, 4)).save(self.images / name)
        (self.images / 'broken.jpg').write_bytes(b'unreadable')
        (self.images / 'folder.jpg').mkdir()
        dataset.check_image_cache(self.args)

    def test_new_project_or_no_images_directory(self):
        self.images.rename(self.root / 'archived')
        dataset.check_image_cache(self.args)
        self.images.mkdir()
        self.db.unlink()
        dataset.check_image_cache(self.args)

    def test_unchanged_cache_does_not_reparse_photos(self):
        with patch.object(dataset.types, 'ODM_Photo') as parse:
            dataset.check_image_cache(self.args)
        parse.assert_not_called()

    def test_background_mask_failure_names_the_input(self):
        self.db.unlink()
        other = self.images / 'second.jpg'
        Image.new('RGB', (4, 4)).save(other)
        vars(self.args).update(gcp=None, geo=None, align=None, camera_lens='auto',
                               sky_removal=False, bg_removal=True, max_concurrency=1,
                               boundary=None, sfm_algorithm='incremental', rolling_shutter=False)
        stage = dataset.ODMLoadDatasetStage('dataset', self.args)
        with patch.object(dataset.types, 'ODM_Reconstruction'), \
             patch.object(dataset.ai, 'get_model', return_value='test'), \
             patch.object(dataset, 'BgFilter') as bg, \
             patch.object(dataset.log, 'ODM_WARNING') as warn:
            bg.return_value.run_img.side_effect = [None, RuntimeError('filter failure')]
            stage.process(self.args, {})
        messages = [call.args[0] for call in warn.call_args_list if 'Cannot generate mask' in call.args[0]]
        self.assertEqual(len(messages), 2)
        self.assertIn(str(self.old), ' '.join(messages))
        self.assertIn(str(other), ' '.join(messages))
        self.assertIn('filter failure', messages[1])
