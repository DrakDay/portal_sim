"""portal_core/sensors/lidar.py: hardware profile (kept rings, minimum range) and per-device settings."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core import LidarProfile, select_points
from portal_core.config import load_config
from portal_core.sensors.lidar import resolve_lidar_devices
from tests.fixtures.lidar_recording import NATIVE_ELEVATIONS, lidar_points


class LidarProfileSelection(unittest.TestCase):
    def test_uniform_64_from_128_and_min_range(self):
        prof = LidarProfile(64, 0.5, tuple(NATIVE_ELEVATIONS))
        kept = prof.kept_rings()
        self.assertEqual(len(kept), 64)
        self.assertTrue(np.all(np.diff(kept) == 2))                   # every other beam of a monotonic table
        xyz = np.array([[0.3, 0, 0], [1.0, 0, 0], [1.0, 0, 0]])
        p = lidar_points(xyz, np.zeros(3), ring=0)
        p['ring'] = [kept[0], kept[0], kept[0] + 1]
        out = select_points(p, prof)
        self.assertEqual(len(out), 1)                                 # too close / thinned ring dropped


class LidarDevices(unittest.TestCase):
    """Per-device hardware settings: recorded manifest first, configuration as the fallback."""

    def test_device_manifest_and_legacy_precedence(self):
        lidar = load_config(environ={}).as_dict()['sensors']['lidar']
        manifest = {'devices': {
            'lidar_left': {'kind': 'lidar', 'hardware': {'channels': 32, 'min_range_m': 0.3, 'rotation_hz': 20}},
            'lidar_right': {'kind': 'lidar', 'scan_period_ns': 50_000_000, 'sim_variant': 'OS0_REV7_128ch20hz512res'},
        }}
        effective = resolve_lidar_devices(manifest, lidar)
        self.assertEqual(effective['lidar_left'].values['channels'], 32)
        self.assertEqual(effective['lidar_left'].sources['channels'], 'manifest.hardware')
        self.assertEqual(effective['lidar_right'].values['rotation_hz'], 20)
        self.assertEqual(effective['lidar_right'].values['horizontal_resolution'], 512)
        self.assertEqual(effective['lidar_right'].sources['channels'], 'legacy_config_fallback')
        overridden = resolve_lidar_devices(manifest, lidar, override=True)
        self.assertEqual(overridden['lidar_left'].values['channels'], lidar['channels'])
        self.assertEqual(overridden['lidar_left'].sources['min_range_m'], 'config_override')
