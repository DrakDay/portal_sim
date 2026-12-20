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
from tests.fixtures.source_tree import source_files


# The files that hand fusion its portal geometry. Derived, not hardcoded: the list was a literal until
# 2026-12-20, when the icp_benchmark split moved its call into evaluation/icp/__init__.py and the guard went
# on passing against a path that no longer held the call. Anything that builds an OnlineLidarFusion must get
# the mapping from the view, so that is what this looks for.
# Derived, not hardcoded. The list was four literal paths until 2026-12-20, when the icp_benchmark split
# moved its call into evaluation/icp/__init__.py and the guard went on passing against a path that no longer
# held the call -- a guard that silently stops guarding. What must go through the view is BUILDING this
# mapping, so what is detected is a dict literal carrying both of its keys. Receiving a ready-made portal_cfg
# argument is fine (backend/fusion_worker.py and evaluation/icp/runners.py both do), and so is reading
# portal['envelope'] for something else (tools/export_layout.py).
BUILDS_CART = ('cart=dict(', "'cart': dict(", "'cart': {")
BUILDS_ENVELOPE = ('envelope=dict(', 'envelope=cfg', "'envelope': dict(", "'envelope': cfg", "'envelope': {")


def mapping_builders() -> list[str]:
    """Every source file outside fusion/ that assembles the portal mapping fusion is given."""
    out = []
    for rel in source_files():
        if rel.startswith('fusion/') or rel == 'portal_core/config/views.py':
            continue
        source = (ROOT / rel).read_text(encoding='utf-8-sig')
        if any(m in source for m in BUILDS_CART) and any(m in source for m in BUILDS_ENVELOPE):
            out.append(rel)
    return out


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
        """Read from fusion/lidar/tracking.py, so the two cannot drift apart silently."""
        source = (ROOT / 'fusion' / 'lidar' / 'tracking.py').read_text(encoding='utf-8-sig')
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
        callers = mapping_builders()
        for rel in callers:
            with self.subTest(caller=rel):
                source = (ROOT / rel).read_text(encoding='utf-8-sig')
                self.assertIn('fusion_portal_config', source)
                self.assertNotIn("cart=dict(width_y=", source,
                                 'builds the fusion portal mapping by hand instead of using the view')


if __name__ == '__main__':
    unittest.main()
