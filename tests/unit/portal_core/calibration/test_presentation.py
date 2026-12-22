"""portal_core/calibration/presentation.py: calibration of the presentation camera (presets and free view)."""
from __future__ import annotations

import math
import unittest

import numpy as np

from portal_core.calibration.pinhole import project_point
from portal_core.calibration.presentation import (FREE_VIEW, all_presentation_presets_calibration,
                                                  free_presentation_camera_calibration, presentation_camera_calibration)
from tests.fixtures.free_camera import VALID_CAMERA
from tests.fixtures.repository import CFG


class PresentationCalibration(unittest.TestCase):
    """The presentation camera is described by the same calibration record as an instrument."""

    def test_presentation_camera_calibration_uses_config_and_follow_offset(self):
        pc = CFG.as_dict()['presentation']
        ov0 = presentation_camera_calibration(pc, 'overview', offset_x=0.0)
        ov1 = presentation_camera_calibration(pc, 'overview', offset_x=0.75)
        self.assertEqual(ov0['pose'], ov1['pose'])                # stationary preset ignores offset_x
        self.assertFalse(ov0['instrument'])
        self.assertEqual(ov0['frame'], 'portal')

        cf0 = presentation_camera_calibration(pc, 'cart_follow', offset_x=0.0)
        cf1 = presentation_camera_calibration(pc, 'cart_follow', offset_x=0.75)
        self.assertTrue(cf0['follow_cart'])
        self.assertAlmostEqual(cf1['pose']['eye'][0] - cf0['pose']['eye'][0], 0.75, places=9)
        self.assertAlmostEqual(cf1['pose']['target'][0] - cf0['pose']['target'][0], 0.75, places=9)
        self.assertEqual(cf1['pose']['eye'][1:], cf0['pose']['eye'][1:])

        all_cams = all_presentation_presets_calibration(pc)
        self.assertEqual(set(all_cams), set(pc['presets']))
        with self.assertRaises(KeyError):
            presentation_camera_calibration(pc, 'no_such_preset')


class FreeViewCalibration(unittest.TestCase):
    def test_pose_and_projection(self):
        pc = CFG.as_dict()['presentation']
        cal = free_presentation_camera_calibration(pc, VALID_CAMERA['eye'], VALID_CAMERA['target'], 12.0)
        self.assertEqual((cal['preset'], cal['instrument'], cal['follow_cart']), (FREE_VIEW, False, False))
        self.assertEqual(cal['pose']['eye'], VALID_CAMERA['eye'])
        self.assertAlmostEqual(cal['intrinsics']['focal_mm'], 12.0)
        u, v, depth = project_point(VALID_CAMERA['target'], cal)                  # the target is the image centre
        self.assertAlmostEqual(u, cal['intrinsics']['cx'], places=6)
        self.assertAlmostEqual(v, cal['intrinsics']['cy'], places=6)
        self.assertAlmostEqual(depth, math.dist(VALID_CAMERA['eye'], VALID_CAMERA['target']), places=6)


class OrbitPresetMatchesPresentation(unittest.TestCase):
    """User 2026-12-16: the 3D fusion default view looks from the same side as the Isaac overview camera."""

    def test_default_orbit_follows_overview_direction(self):
        import math
        orbit = CFG.viewer.display.orbit_presets[0]
        ov = CFG.presentation.presets[CFG.presentation.default_preset]
        d = np.asarray(ov.eye, float) - np.asarray(ov.target, float)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        pitch = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
        self.assertLess(abs((orbit.yaw_deg - yaw + 180.0) % 360.0 - 180.0), 3.0, (orbit.yaw_deg, yaw))
        self.assertLess(abs(orbit.pitch_deg - pitch), 3.0, (orbit.pitch_deg, pitch))


class FollowRobotCalibration(unittest.TestCase):
    """Where a follow_robot preset stands: with the robot, on its configured side, inside the room."""

    def setUp(self):
        from tests.fixtures.repository import CFG
        self.pc = CFG.as_dict()['presentation']
        self.name = next((n for n, p in self.pc['presets'].items() if p.get('follow_robot')), None)
        if self.name is None:
            self.skipTest('no follow_robot preset configured')
        self.robot = (1.378, 3.562, -0.317)

    def test_the_pose_follows_the_robot_in_every_axis(self):
        from portal_core.calibration.presentation import presentation_camera_calibration
        base = dict(self.pc['presets'][self.name], stand_toward_m=None)       # the plain offset, no side to choose
        cal = presentation_camera_calibration(dict(self.pc, presets={self.name: base}), self.name, robot_xyz=self.robot)
        for i in range(3):
            self.assertAlmostEqual(cal['pose']['eye'][i], base['eye'][i] + self.robot[i], places=6)
            self.assertAlmostEqual(cal['pose']['target'][i], base['target'][i] + self.robot[i], places=6)
        self.assertTrue(cal['follow_robot'])

    def test_it_stands_on_the_side_of_the_configured_point(self):
        """Same distance and height as the offset, turned about the robot to face the point."""
        from portal_core.calibration.presentation import preset_look_at
        base = dict(self.pc['presets'][self.name], eye=[-3.0, -4.0, 1.5], stand_toward_m=[0.0, 0.0])
        pc = dict(self.pc, presets={self.name: base})
        eye, target, _ = preset_look_at(pc, self.name, robot_xyz=(-20.0, 0.0, 0.5))
        self.assertEqual([round(v, 9) for v in eye], [-15.0, 0.0, 2.0])
        self.assertEqual(target[0], base['target'][0] - 20.0)
        # The robot on the point itself: no side is defined, and the camera must still stand off it.
        eye, _, _ = preset_look_at(pc, self.name, robot_xyz=(0.0, 0.0, 0.0))
        self.assertEqual(eye, [-3.0, -4.0, 1.5])

    def test_it_stays_inside_the_room_wherever_the_mission_takes_the_robot(self):
        """At wp_2 the camera stood behind the wall and the view was a blur (measured 2026-12-22)."""
        from portal_core.calibration.presentation import preset_look_at
        from tests.fixtures.repository import CFG
        robot = CFG.robot
        stops = [robot.dock.position_xyz_m, *(w.position_xyz_m for w in robot.waypoints), robot.dock.position_xyz_m]
        # The inner wall faces, measured from the room mesh 2026-12-22 (portal frame).
        x0, x1, y0, y1 = -3.317, 3.502, -1.409, 4.374
        for a, b in zip(stops, stops[1:]):
            for k in range(21):
                at = [p + (q - p) * k / 20 for p, q in zip(a, b)]
                eye, _, _ = preset_look_at(self.pc, self.name, robot_xyz=at)
                with self.subTest(robot=[round(v, 2) for v in at]):
                    self.assertTrue(x0 + 0.5 < eye[0] < x1 - 0.5 and y0 + 0.5 < eye[1] < y1 - 0.5, eye)

    def test_it_matches_what_places_the_usd_camera(self):
        """What is reported is where the camera is."""
        from tests.fixtures.usd import load_pxr
        if load_pxr() is None:
            self.skipTest('pxr unavailable')
        from portal_core.calibration.presentation import presentation_camera_calibration
        from sim.scene_builder.presentation_camera import preset_pose
        eye, target, focal = preset_pose(self.pc, self.name, 0.75, self.robot)
        cal = presentation_camera_calibration(self.pc, self.name, offset_x=0.75, robot_xyz=self.robot)
        for i in range(3):
            self.assertAlmostEqual(cal['pose']['eye'][i], float(eye[i]), places=6)
            self.assertAlmostEqual(cal['pose']['target'][i], float(target[i]), places=6)
        self.assertAlmostEqual(cal['intrinsics']['focal_mm'], focal, places=6)

    def test_the_cart_offset_does_not_move_a_robot_preset(self):
        from portal_core.calibration.presentation import presentation_camera_calibration
        a = presentation_camera_calibration(self.pc, self.name, offset_x=0.0, robot_xyz=self.robot)
        b = presentation_camera_calibration(self.pc, self.name, offset_x=5.0, robot_xyz=self.robot)
        self.assertEqual(a['pose']['eye'], b['pose']['eye'])

    def test_without_a_robot_it_reports_the_configured_offsets(self):
        """A scene with no robot can say so; it must not invent a position."""
        from portal_core.calibration.presentation import presentation_camera_calibration
        base = self.pc['presets'][self.name]
        cal = presentation_camera_calibration(self.pc, self.name, robot_xyz=None)
        self.assertEqual(cal['pose']['eye'], [float(v) for v in base['eye']])
