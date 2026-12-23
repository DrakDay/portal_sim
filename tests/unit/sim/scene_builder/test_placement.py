"""sim/scene_builder/portal/placement.py: instrument poses from configuration."""
from __future__ import annotations

import ast
import copy
import unittest
from typing import get_args

import numpy as np

from portal_core.calibration.scene_baseline import check_scene_calibration, load_scene_calibration
from portal_core.config import ConfigError, load_config
from portal_core.config.schema.sensors import Mount, SUPPORTED_MOUNTS, SensorType
from sim.scene_builder.portal.placement import MOUNTS, calibration_record, place, place_all
from tests.fixtures.repository import ROOT


class PlacementTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(environ={}).as_dict()

    def test_configured_instruments_match_calibration_baseline(self):
        placements = place_all(self.cfg['portal'], self.cfg['sensors'])
        self.assertEqual([p.id for p in placements], [i['id'] for i in self.cfg['sensors']['instances']])
        check_scene_calibration({p.id: calibration_record(p) for p in placements}, load_scene_calibration(ROOT))

    def test_instrument_set_comes_from_config(self):
        sensors = copy.deepcopy(self.cfg['sensors'])
        sensors['instances'] = [i for i in sensors['instances'] if i['type'] != 'acoustic']
        placements = place_all(self.cfg['portal'], sensors)
        self.assertEqual(len(placements), len(sensors['instances']))
        with self.assertRaisesRegex(ConfigError, 'sensor names differ'):
            check_scene_calibration({p.id: calibration_record(p) for p in placements}, load_scene_calibration(ROOT))

    def test_right_side_mirrors_left(self):
        by_id = {p.id: p for p in place_all(self.cfg['portal'], self.cfg['sensors'])}
        for kind in ('lidar', 'thermal', 'acoustic'):
            left, right = by_id[f'{kind}_left'], by_id[f'{kind}_right']
            self.assertEqual(right.rpy_deg[2], -left.rpy_deg[2])
            self.assertAlmostEqual(left.origin[0], right.origin[0], places=12)       # same position along the track

    def test_every_type_and_mount_has_a_builder(self):
        self.assertEqual(set(MOUNTS), set(get_args(Mount)))
        self.assertEqual(set(SUPPORTED_MOUNTS), set(get_args(Mount)))
        self.assertEqual(set().union(*SUPPORTED_MOUNTS.values()), set(get_args(SensorType)))
        tree = ast.parse((ROOT / 'sim/scene_builder/portal/instruments.py').read_text(encoding='utf-8'))
        registered = {d.args[0].value for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) for d in n.decorator_list
                      if isinstance(d, ast.Call) and getattr(d.func, 'id', '') == 'sensor_type'}
        self.assertEqual(registered, set(get_args(SensorType)))


    def test_every_supported_combination_places(self):
        """Config validation accepts what the placement code can build, and nothing else."""
        for mount_name, types in SUPPORTED_MOUNTS.items():
            for sensor_type in sorted(types):
                for side in (('left', 'right') if mount_name == 'post_inner_face' else (None,)):
                    inst = dict(id=f'{sensor_type}_x', type=sensor_type, mount=mount_name, side=side, frame='portal/x')
                    with self.subTest(inst=inst):
                        p = place(self.cfg['portal'], self.cfg['sensors'], inst)
                        self.assertTrue(np.isfinite(p.origin).all())


class SideMounts(unittest.TestCase):
    """Left and right side-camera mounts are configured independently."""

    def test_side_mount_parameters_are_independent(self):
        from sim.scene_builder.portal.placement import place_all
        original = load_config(environ={}).as_dict()
        changed = load_config(environ={}, overrides={'sensors': {'rgb': {'side_mount': {
            'mount_x': {'left': .22}, 'mount_z': {'right': .15}}}}}).as_dict()
        before = {p.id: p for p in place_all(original['portal'], original['sensors'])}
        after = {p.id: p for p in place_all(changed['portal'], changed['sensors'])}
        self.assertAlmostEqual(after['rgb_left'].origin[0], .22)
        self.assertAlmostEqual(after['rgb_right'].origin[2], .15)
        np.testing.assert_allclose(after['rgb_top'].origin, before['rgb_top'].origin)
        self.assertAlmostEqual(after['rgb_left'].origin[2], before['rgb_left'].origin[2])
        self.assertAlmostEqual(after['rgb_right'].origin[0], before['rgb_right'].origin[0])
