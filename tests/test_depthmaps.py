import unittest
from argparse import Namespace
from types import SimpleNamespace

from opendm import utils


class TestDepthMaps(unittest.TestCase):
    def test_depth_maps(self):
        photo = SimpleNamespace(width=8064, height=6048)
        for quality, expected in (("ultra", 2016), ("ultra-plus", 4032), ("high", 1008)):
            self.assertEqual(utils.get_depthmap_resolution(Namespace(pc_quality=quality), [photo]), expected)
        for w, h in [(4032, 3024), (1280, 720)]:
            photos = [SimpleNamespace(width=w, height=h)]
            self.assertEqual(utils.get_depthmap_resolution(Namespace(pc_quality="ultra-plus"), photos),
                             utils.get_depthmap_resolution(Namespace(pc_quality="ultra"), photos))
