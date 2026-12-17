"""sim/scene_builder/context.py: the inputs of one scene build."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from portal_core.config import load_config
from tests.fixtures.repository import ROOT


class LogicalAssetPaths(unittest.TestCase):
    """The scene builder writes repository-relative paths even when asset roots point elsewhere."""

    def test_builder_writes_logical_paths_when_roots_point_elsewhere(self):
        from sim.scene_builder.context import make_context
        elsewhere = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (elsewhere / 'src').mkdir()
        (elsewhere / 'lab').mkdir()
        cfg = load_config(ROOT, environ={}, overrides={'runtime': {
            'source_scan_root': str(elsewhere / 'src'), 'lab_assets_root': str(elsewhere / 'lab')}})
        ctx = make_context(ROOT, cfg)
        self.assertTrue(ctx.in_repo)
        self.assertEqual(ctx.rel(elsewhere / 'src' / 'projectroom' / 'cameras.usda'), './source/projectroom/cameras.usda')
        self.assertEqual(ctx.rel(elsewhere / 'lab' / 'room_lidar_proxy.usdc'), './lab/room_lidar_proxy.usdc')
        self.assertEqual(ctx.rel(ROOT / 'assets' / 'cart' / 'rail_cart.usd'), './cart/rail_cart.usd')
        portable = ctx.portable_cfg()
        self.assertEqual(portable['runtime']['source_scan_root'], 'assets/source')
        self.assertEqual(portable['runtime']['lab_assets_root'], 'assets/lab')
        self.assertEqual(portable['lab_room']['source']['dir'], 'assets/source/projectroom')
        self.assertNotIn(elsewhere.as_posix(), json.dumps(portable))
        self.assertIn(elsewhere.as_posix(), json.dumps(ctx.cfg))       # the build itself still reads the real roots
