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
        self.assertEqual(set(base), {'cart_model.yaml', 'cart_inputs', 'cart_refinement.py',
                                     'cart_geometry_refine.py', 'cart_materials.py', 'cart_splat_baker.py',
                                     'cart_uv_atlas.py', 'scene/cart.py', 'usd_geom.py', 'geometry.py'})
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


class CartSourceCoverage(unittest.TestCase):
    """Every file that can change the generated cart is in the drift signature.

    The 2026-12-20 split moved the refinement work out of refinement.py into three new modules. Had they not
    been added to CART_SOURCE_FILES, editing the wheel profile or the appearance bake would no longer have
    marked the frozen cart stale, and a build would have kept serving an asset that no longer matched its
    generator without saying so.
    """

    def test_every_cart_module_is_in_the_signature(self):
        listed = {Path(rel).as_posix() for rel in frozen_asset.CART_SOURCE_FILES.values()}
        on_disk = {p.relative_to(ROOT).as_posix() for p in (ROOT / 'sim/scene_builder/cart').glob('*.py')}
        # build.py reaches the generator through these; __init__ and frozen_asset itself hold no geometry.
        not_generators = {'sim/scene_builder/cart/__init__.py', 'sim/scene_builder/cart/frozen_asset.py'}
        self.assertEqual(on_disk - not_generators - listed, set(),
                         'a cart generator module is missing from CART_SOURCE_FILES')

    def test_each_listed_file_exists_and_changes_the_signature(self):
        app = load_config(environ={})
        base = frozen_asset.cart_source_hashes(ROOT, app.files['cart_model'], app.as_dict())
        for key, rel in frozen_asset.CART_SOURCE_FILES.items():
            with self.subTest(source=key):
                path = ROOT / rel
                self.assertTrue(path.is_file(), f'{rel} is listed in CART_SOURCE_FILES but does not exist')
                self.assertIn(key, base)
