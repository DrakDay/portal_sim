"""sim/scene_builder/cart/frozen_asset.py: the drift signature of the frozen cart and its component path."""
from __future__ import annotations

import copy
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from portal_core.config import load_config
from sim.scene_builder.cart import frozen_asset
from tests.fixtures.repository import ROOT


class CartSourceTests(unittest.TestCase):
    """Drift signature of the frozen cart and its component path."""

    def setUp(self):
        self.app = load_config(environ={})
        self.cfg = self.app.as_dict()

    def hashes(self, cfg):
        return frozen_asset.cart_source_hashes(ROOT, self.app.files['cart_model'], cfg)

    def test_signature_covers_every_cart_input(self):
        base = self.hashes(self.cfg)
        self.assertEqual(set(base), {'cart_model.yaml', 'cart_inputs', 'cart_refinement.py', 'scene/cart.py',
                                     'usd_geom.py', 'geometry.py'})
        red = load_config(environ={}, overrides={'scene': {'display_colors': {'red': [0.6, 0.1, 0.1]}}}).as_dict()
        derived = copy.deepcopy(self.cfg)
        derived['cart_model']['wheel']['center_y'] += 0.001          # portal.rail.gauge feeds the wheel position
        splat = copy.deepcopy(self.cfg)
        sidecar = json.loads((ROOT / 'assets/environments/projectroom/derived/gs_cart_only.json').read_text(encoding='utf-8'))
        sidecar['hollow_cart'][0]['max'][2] += 0.01                  # different cart splat selection -> other bake
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'cart_only.usdc'
            out.with_suffix('.json').write_text(json.dumps(sidecar), encoding='utf-8')
            splat['lab_room']['cart_display']['output'] = str(out)
            changed = {name: self.hashes(cfg) for name, cfg in (('red', red), ('derived', derived), ('splat', splat))}
        for name, h in changed.items():
            with self.subTest(change=name):
                self.assertNotEqual(h['cart_inputs'], base['cart_inputs'])
                self.assertEqual({k: v for k, v in h.items() if k != 'cart_inputs'},
                                 {k: v for k, v in base.items() if k != 'cart_inputs'})
        lights = load_config(environ={}, overrides={'scene': {'dome_light_intensity': 700.0}}).as_dict()
        self.assertEqual(self.hashes(lights), base)                  # unrelated scene settings do not mark the cart stale

    def test_signature_is_independent_of_asset_roots(self):
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copytree(ROOT / 'assets/environments', Path(tmp) / 'environments',
                            ignore=shutil.ignore_patterns('*.usdc'))
            moved = load_config(environ={'PORTAL_SIM_LAB_ASSETS_ROOT': str(Path(tmp) / 'environments')}).as_dict()
            self.assertEqual(self.hashes(moved), self.hashes(self.cfg))

    def test_frozen_reference_target(self):
        prims = {'/World/Cart/test'}
        target = frozen_asset.frozen_reference_target
        self.assertEqual(target('a.usd', None, '/World/Cart/test', prims.__contains__), '/World/Cart/test')   # legacy asset
        self.assertEqual(target('a.usd', '/World/Cart/test', '/World/Cart/mesh', prims.__contains__), '/World/Cart/test')
        with self.assertRaisesRegex(frozen_asset.CartAssetError, r"no cart component prim '/World/Cart/mesh'.*--rebuild-cart"):
            target('a.usd', None, '/World/Cart/mesh', prims.__contains__)
