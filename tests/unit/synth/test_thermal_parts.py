"""synth/thermal_parts.py: part temperatures, faults and apparent temperature."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core.config import load_config


class ThermalSynthesisParts(unittest.TestCase):
    def setUp(self):
        cfg = load_config(environ={}).as_dict()
        self.t, self.paths = cfg['temperatures'], cfg['scene']['paths']

    def test_parts_faults_and_apparent_temperature(self):
        from synth.thermal_parts import apparent_temperature_c, check_defect, reflected_temperature_c, resolve
        self.assertEqual(reflected_temperature_c(self.t), 20.0)
        cart = self.paths['cart_component']
        hot = [dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)]
        self.assertEqual(resolve(f'{cart}/bearing_1_left_washer', self.t, self.paths, hot).temperature_c, 75.0)
        self.assertEqual(resolve(f'{cart}/bearing_1_left', self.t, self.paths, hot).fault, 'hot_bearing')
        self.assertEqual(resolve(f'{cart}/bearing_2_left', self.t, self.paths, hot).temperature_c, 35.0)
        wheel = resolve(f'{cart}/wheel_2_right/profile/tread', self.t, self.paths,
                        [dict(type='hot_wheel', axle=2, side='right', delta_c=20.0)])
        self.assertEqual((wheel.part, wheel.temperature_c), ('wheel', 48.0))
        self.assertEqual(resolve(f'{cart}/side_frame_left_top_bar', self.t, self.paths).part, 'body')
        # The rails are named meshes of the unified room asset since 2026-12-18, so the rule must pick
        # them out of the same subtree the walls are in -- and the walls must not read as rails.
        room = self.paths['room_unified']
        self.assertEqual(resolve(f'{room}/room/Cube_016/Mesh', self.t, self.paths).part, 'rails')
        self.assertEqual(resolve(f'{room}/room/Cube_021/Mesh', self.t, self.paths).part, 'portal')
        self.assertEqual(resolve(f'{room}/room/projectroom_detailed_lidar/Mesh', self.t, self.paths).part, 'room')
        self.assertEqual(resolve(f'{room}/room/Cube_01/Mesh', self.t, self.paths).part, 'room')
        self.assertEqual(resolve('', self.t, self.paths).part, 'background')
        np.testing.assert_allclose(apparent_temperature_c([50.0], [1.0], 20.0), [50.0])
        a = float(apparent_temperature_c(50.0, 0.3, 20.0))
        self.assertTrue(20.0 < a < 50.0)
        with self.assertRaises(ValueError):
            check_defect(self.t, dict(type='hot_bearing', axle=1, side='left', delta_c=5.0), 2)
