"""portal_core/config/views.py: the portal geometry fusion/ is given, built in one place.

Four callers assembled this mapping by hand and two of them left out the cart's `length_x`, so
`tools/bench_fusion.py` and `evaluation/icp_benchmark.py` raised

    KeyError: portal.cart is missing ['length_x']

on every run with segmentation enabled (reproduced 2026-12-20 on pass_20261219_154528). Object
segmentation identifies the cart by its measured envelope, so it needs all three dimensions.
"""
from __future__ import annotations

import ast
import unittest

from portal_core.config.views import FUSION_CART_KEYS, FUSION_ENVELOPE_KEYS, fusion_portal_config
from tests.fixtures.repository import CFG, ROOT


CALLERS = ('tools/bench_fusion.py', 'tools/run_fusion.py', 'evaluation/icp_benchmark.py', 'backend/__main__.py')


class FusionPortalConfig(unittest.TestCase):
    def test_it_carries_every_dimension_segmentation_requires(self):
        out = fusion_portal_config(CFG.as_dict()['portal'])
        self.assertEqual(set(out), {'cart', 'envelope'})
        self.assertEqual(set(out['cart']), set(FUSION_CART_KEYS))
        self.assertEqual(set(out['envelope']), set(FUSION_ENVELOPE_KEYS))
        self.assertIn('length_x', out['cart'], 'the key whose absence crashed two tools')

    def test_the_values_are_the_measured_ones_as_plain_floats(self):
        portal = CFG.portal
        out = fusion_portal_config(CFG.as_dict()['portal'])
        self.assertEqual(out['cart']['length_x'], float(portal.cart.length_x))
        self.assertEqual(out['cart']['width_y'], float(portal.cart.width_y))
        self.assertEqual(out['cart']['height'], float(portal.cart.height))
        self.assertEqual(out['envelope']['lateral_tolerance'], float(portal.envelope.lateral_tolerance))
        for value in (*out['cart'].values(), *out['envelope'].values()):
            with self.subTest(value=value):
                self.assertIsInstance(value, float)        # a manifest carries plain JSON numbers

    def test_a_portal_missing_a_dimension_is_refused_here(self):
        """Refused where the mapping is built, not deep inside the segmentation constructor."""
        portal = CFG.as_dict()['portal']
        for key in FUSION_CART_KEYS:
            short = dict(portal, cart={k: v for k, v in portal['cart'].items() if k != key})
            with self.subTest(missing=key), self.assertRaises(KeyError):
                fusion_portal_config(short)

    def test_what_segmentation_requires_is_what_this_view_provides(self):
        """Read from fusion/lidar/segmentation.py, so the two cannot drift apart silently."""
        source = (ROOT / 'fusion' / 'lidar' / 'segmentation.py').read_text(encoding='utf-8-sig')
        tree = ast.parse(source)
        required = None
        for node in ast.walk(tree):
            # missing = [k for k in ('length_x', 'width_y', 'height') if k not in cart]
            if isinstance(node, ast.ListComp) and 'not in cart' in ast.unparse(node):
                for gen in node.generators:
                    if isinstance(gen.iter, ast.Tuple):
                        required = {e.value for e in gen.iter.elts if isinstance(e, ast.Constant)}
        self.assertIsNotNone(required, 'segmentation no longer states which cart keys it needs')
        self.assertEqual(required, set(FUSION_CART_KEYS))

    def test_no_caller_hand_builds_the_mapping_any_more(self):
        """The defect was four copies that disagreed; one builder is the fix."""
        for rel in CALLERS:
            with self.subTest(caller=rel):
                source = (ROOT / rel).read_text(encoding='utf-8-sig')
                self.assertIn('fusion_portal_config', source)
                self.assertNotIn("cart=dict(width_y=", source,
                                 'builds the fusion portal mapping by hand instead of using the view')


if __name__ == '__main__':
    unittest.main()
