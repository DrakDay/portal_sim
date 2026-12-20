"""sim/liveview/robot_runners.py: which policy runner drives the robot, and where it spawns.

The registry and the spawn pose are pure Python, so they are driven for real; only the factory itself
needs Isaac, and it is the one thing not exercised here.
"""
from __future__ import annotations

import math
import unittest

from portal_core.config import load_config
from sim.liveview import robot_runners as rr


class ThePlatformComesFromTheAsset(unittest.TestCase):
    """No new configuration key was invented for the extraction: the asset path already says it."""

    def test_the_configured_robot_resolves_to_a_registered_platform(self):
        asset = load_config(environ={}).as_dict()['robot']['asset']
        platform = rr.platform_of(asset)
        self.assertIn(platform, rr.ROBOT_RUNNERS,
                      f'robot.asset {asset} is platform {platform!r}, which has no runner')

    def test_both_separators(self):
        for asset in ('assets/platforms/spot/spot.usd', r'assets\platforms\spot\spot.usd'):
            with self.subTest(asset=asset):
                self.assertEqual(rr.platform_of(asset), 'spot')

    def test_a_path_with_no_platform_directory_is_refused(self):
        """Refused rather than guessed: a wrong guess spawns the wrong policy on the wrong robot."""
        for asset in ('assets/spot.usd', 'spot.usd', 'assets/platforms/spot.usd', ''):
            with self.subTest(asset=asset):
                with self.assertRaises(RuntimeError):
                    rr.platform_of(asset)

    def test_an_unknown_platform_names_what_is_known(self):
        with self.assertRaisesRegex(RuntimeError, r"platform 'rover'.*known platforms: \['spot'\]"):
            rr.spawn_runner('assets/platforms/rover/rover.usd', prim_path='/World/Robot',
                            dock=dict(position_xyz_m=(0, 0, 0), yaw_deg=0.0, spawn_height_m=0.1))


class TheSpawnPose(unittest.TestCase):
    """The dock pose goes to the constructor: restart_from_default_state discards a later set_world_poses."""

    def test_the_robot_spawns_above_its_dock_by_the_configured_height(self):
        dock = dict(position_xyz_m=(1.60, 1.20, -0.317), yaw_deg=180.0, spawn_height_m=0.8)
        position, orientation = rr.dock_spawn(dock)
        self.assertEqual(position[:2], [1.60, 1.20])
        self.assertAlmostEqual(position[2], -0.317 + 0.8)
        self.assertAlmostEqual(sum(c * c for c in orientation), 1.0, places=12)

    def test_yaw_only_and_the_quaternion_is_w_first(self):
        """w, x, y, z with x and y zero: a quadruped spawns upright whatever its heading."""
        for yaw in (0.0, 90.0, 180.0, -45.0):
            with self.subTest(yaw=yaw):
                _, (w, x, y, z) = rr.dock_spawn(dict(position_xyz_m=(0, 0, 0), yaw_deg=yaw, spawn_height_m=0.0))
                self.assertEqual((x, y), (0.0, 0.0))
                self.assertAlmostEqual(w, math.cos(math.radians(yaw) / 2))
                self.assertAlmostEqual(z, math.sin(math.radians(yaw) / 2))

    def test_the_configured_dock_spawns_cleanly(self):
        robot = load_config(environ={}).as_dict()['robot']
        position, orientation = rr.dock_spawn(robot['dock'])
        self.assertGreater(position[2], robot['dock']['position_xyz_m'][2],
                           'the robot spawns above the floor with its legs hanging')
        self.assertAlmostEqual(sum(c * c for c in orientation), 1.0, places=12)


if __name__ == '__main__':
    unittest.main()
