"""sim/scene_builder/authoring/prim_paths.py: the /World/... paths built from config scene.paths."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from sim.scene_builder.authoring.prim_paths import ScenePaths


class ScenePathTests(unittest.TestCase):
    def test_default_paths_keep_the_usd_contract(self):
        paths = ScenePaths.from_config(load_config(environ={}).as_dict()['scene']['paths'])
        self.assertEqual(paths.sensor_body('lidar_left'), '/World/Portal/sensors/lidar_left/body')
        self.assertEqual(paths.sensor_camera('rgb_top'), '/World/Portal/sensors/rgb_top/camera')
        self.assertEqual(paths.cart_component, '/World/Cart/test')
        self.assertEqual(paths.cart_component_name, 'test')
        self.assertEqual(paths.room_unified_room(), '/World/RoomUnified/room')
        self.assertEqual(paths.environment_room(), '/World/Environment/room')

    def test_portal_scene_compatibility_view(self):
        resolved = load_config(environ={}).as_dict()
        self.assertIs(resolved['portal']['scene'], resolved['scene'])       # evaluation/m1_lidar.py until P3
