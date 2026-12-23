"""fusion.projection: shared by every modality, inherited by none from another.

The eight projection keys describe the geometry of putting a camera's pixels onto the fused cloud: which voxel a pixel
belongs to, and when a voxel is hidden. That is the same for the RGB trio and the thermal heads, so they share one block.
Neither may read the other's block as a fallback.
"""
from __future__ import annotations

import unittest

from fusion.projection import PROJECTION_KEYS, resolve_projection
from portal_core.config import ConfigError, load_config
from tests.fixtures.repository import CFG


SHARED = dict(selection='nearest', min_depth_m=0.05, image_margin_px=2, occlusion=True,
              zbuffer_width_cells=128, zbuffer_dilate_voxels=0.75, zbuffer_max_dilate_cells=12,
              occlusion_tolerance_m=0.03)


class ResolveProjection(unittest.TestCase):
    def test_no_override_gives_the_shared_block(self):
        self.assertEqual(resolve_projection(SHARED, None), SHARED)
        self.assertEqual(resolve_projection(SHARED, {k: None for k in PROJECTION_KEYS}), SHARED)

    def test_a_non_null_override_wins_for_that_key_only(self):
        out = resolve_projection(SHARED, dict(occlusion=False, zbuffer_width_cells=64))
        self.assertIs(out['occlusion'], False)
        self.assertEqual(out['zbuffer_width_cells'], 64)
        for key in set(PROJECTION_KEYS) - {'occlusion', 'zbuffer_width_cells'}:
            with self.subTest(key=key):
                self.assertEqual(out[key], SHARED[key])

    def test_an_incomplete_shared_block_is_refused(self):
        """A partial block must be refused, because a fallback would take the key from somewhere else."""
        for key in PROJECTION_KEYS:
            with self.subTest(missing=key), self.assertRaises(KeyError):
                resolve_projection({k: v for k, v in SHARED.items() if k != key}, None)

    def test_an_unknown_selection_rule_is_refused(self):
        with self.assertRaises(ValueError):
            resolve_projection(dict(SHARED, selection='closest'), None)
        with self.assertRaises(ValueError):
            resolve_projection(SHARED, dict(selection='closest'))


class ConfiguredProjection(unittest.TestCase):
    def test_the_shipped_configuration_carries_a_shared_block(self):
        proj = CFG.fusion.projection
        for key in PROJECTION_KEYS:
            with self.subTest(key=key):
                self.assertIsNotNone(getattr(proj, key))

    def test_both_modalities_resolve_to_the_shipped_values(self):
        """Neither modality overrides anything today, so both get the shared values."""
        d = CFG.as_dict()['fusion']
        shared = d['projection']
        for modality in ('rgb_colour', 'thermal'):
            with self.subTest(modality=modality):
                resolved = resolve_projection(shared, d[modality].get('projection'))
                self.assertEqual(resolved, {k: shared[k] for k in PROJECTION_KEYS})

    def test_overriding_one_modality_leaves_the_other_alone(self):
        """The property the old fallback could not give: two modalities that differ on purpose."""
        cfg = load_config(environ={}, overrides={'fusion': {'thermal': {'projection': {'occlusion': False}}}})
        d = cfg.as_dict()['fusion']
        thermal = resolve_projection(d['projection'], d['thermal']['projection'])
        rgb = resolve_projection(d['projection'], d['rgb_colour']['projection'])
        self.assertIs(thermal['occlusion'], False)
        self.assertIs(rgb['occlusion'], True, 'the RGB colouring must not follow the thermal override')

    def test_an_out_of_range_override_is_refused_by_the_schema(self):
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'fusion': {'thermal': {'projection': {'zbuffer_width_cells': 2}}}})


if __name__ == '__main__':
    unittest.main()
