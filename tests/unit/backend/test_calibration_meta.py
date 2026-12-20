"""backend/calibration_meta.py: reading a recorded device's placement and optics from a pass manifest.

Commit 4.1 (2026-12-20) merged two copies of this arithmetic -- `GatewayState._device_meta` and
`client_config._replay_instrument`. These tests pin what both copies did, so the merge cannot quietly
change one of the two answers.
"""
from __future__ import annotations

import math
import unittest

import numpy as np

from backend.calibration_meta import (camera_fov_deg, lidar_fov_deg, placement, ring_elevations,
                                      vfov_bounds_deg)
from portal_core.calibration.pinhole import rotmat_to_rpy_deg

# A pose with a non-trivial rotation, so rpy_deg is derived rather than read off zeros.
YAW, PITCH = math.radians(35.0), math.radians(-12.0)
RZ = np.array([[math.cos(YAW), -math.sin(YAW), 0], [math.sin(YAW), math.cos(YAW), 0], [0, 0, 1]])
RY = np.array([[math.cos(PITCH), 0, math.sin(PITCH)], [0, 1, 0], [-math.sin(PITCH), 0, math.cos(PITCH)]])
T = np.eye(4)
T[:3, :3] = RZ @ RY
T[:3, 3] = [1.25, -0.5, 2.75]
SENSOR_TO_PORTAL = T.tolist()


class Placement(unittest.TestCase):
    def test_a_recorded_pose_is_passed_through_untouched(self):
        """A manifest that states origin and rpy is believed: nothing here recomputes a calibration."""
        cal = dict(origin=[1.0, 2.0, 3.0], rpy_deg=[4.0, 5.0, 6.0], sensor_to_portal=SENSOR_TO_PORTAL)
        self.assertEqual(placement(cal), ([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]))

    def test_a_missing_pose_is_derived_from_the_transform(self):
        origin, rpy = placement(dict(sensor_to_portal=SENSOR_TO_PORTAL))
        np.testing.assert_allclose(origin, [1.25, -0.5, 2.75], atol=1e-12)
        np.testing.assert_allclose(rpy, rotmat_to_rpy_deg(SENSOR_TO_PORTAL), atol=1e-12)

    def test_each_half_is_derived_independently(self):
        """A manifest that recorded the origin but not the rotation keeps its origin."""
        origin, rpy = placement(dict(origin=[9.0, 9.0, 9.0], sensor_to_portal=SENSOR_TO_PORTAL))
        self.assertEqual(origin, [9.0, 9.0, 9.0])
        self.assertIsNotNone(rpy)
        origin, rpy = placement(dict(rpy_deg=[0.0, 0.0, 0.0], sensor_to_portal=SENSOR_TO_PORTAL))
        self.assertEqual(rpy, [0.0, 0.0, 0.0])
        np.testing.assert_allclose(origin, [1.25, -0.5, 2.75], atol=1e-12)

    def test_an_uncalibrated_device_reports_unknown_rather_than_a_guess(self):
        for cal in (None, {}, dict(frame_id='portal'), dict(sensor_to_portal=None)):
            self.assertEqual(placement(cal), (None, None), cal)

    def test_a_truncated_transform_is_not_read(self):
        """Fewer than three rows is not a pose; indexing it would raise inside a /api/config build."""
        self.assertEqual(placement(dict(sensor_to_portal=[[1, 0, 0, 0], [0, 1, 0, 0]])), (None, None))


class RingElevations(unittest.TestCase):
    def test_the_measured_attribute_wins_over_the_configured_list(self):
        dev = dict(emitter_elevation_deg_attr=[-10.0, 10.0], ring_elevation_deg=[-20.0, 20.0])
        self.assertEqual(ring_elevations(dev), [-10.0, 10.0])

    def test_nulls_from_a_partial_readback_are_dropped(self):
        self.assertEqual(ring_elevations(dict(ring_elevation_deg=[-5.0, None, 5.0])), [-5.0, 5.0])

    def test_bounds_and_span_from_the_same_elevations(self):
        dev = dict(ring_elevation_deg=[2.0, -17.996, 20.004, 0.0])
        self.assertEqual(vfov_bounds_deg(dev), [-18.0, 20.0])
        self.assertEqual(lidar_fov_deg(dev), [360.0, 38.0])

    def test_fewer_than_two_rings_reports_nothing(self):
        for dev in (None, {}, dict(ring_elevation_deg=[]), dict(ring_elevation_deg=[1.0]),
                    dict(ring_elevation_deg=[None, None])):
            self.assertIsNone(vfov_bounds_deg(dev), dev)
            self.assertIsNone(lidar_fov_deg(dev), dev)


class CameraFov(unittest.TestCase):
    def test_a_stated_pair_is_used_as_recorded(self):
        """Thermal intrinsics carry vfov_deg; it is the model's own answer, not one to recompute."""
        self.assertEqual(camera_fov_deg(dict(hfov_deg=24.0, vfov_deg=18.0, fy=500.0, height=512)), [24.0, 18.0])

    def test_without_a_stated_vfov_it_comes_from_height_and_fy(self):
        """The RGB path: portal_core pinhole intrinsics state hfov_deg, fx/fy and the frame size."""
        out = camera_fov_deg(dict(hfov_deg=60.0, fy=900.0, height=1080))
        self.assertEqual(out[0], 60.0)
        self.assertAlmostEqual(out[1], math.degrees(2 * math.atan(1080 / (2 * 900.0))))

    def test_intrinsics_that_say_nothing_report_nothing(self):
        for intr in (None, {}, dict(fy=900.0, height=1080), dict(hfov_deg=60.0), dict(hfov_deg=60.0, fy=0, height=10)):
            self.assertIsNone(camera_fov_deg(intr), intr)


if __name__ == '__main__':
    unittest.main()
