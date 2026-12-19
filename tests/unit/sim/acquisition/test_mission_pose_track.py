"""Where the LiDAR is told the walking robot was, at each ray's own time.

The posed-body intersection (test_posed_body.py) is only correct if it is handed the right pose. The
mission samples the robot's articulation once per update; a scan's rays are spread across a scan period
and the robot keeps walking through it, so the poses have to be interpolated onto the ray times. These
checks pin the convention and the interpolation against hand-computed answers.

`world_from_body` and `MissionPhase.body_pose_at` are importable without Isaac; the mission itself is not,
so `body_pose_at` is exercised on an object that carries only a pose track.
"""
from __future__ import annotations

import math
import unittest

import numpy as np

from sim.liveview.mission_phase import MissionPhase, world_from_body
from tests.fixtures.raycast_helpers import raycast_transforms


class _Track:
    """Just enough of a MissionPhase to answer body_pose_at: its recorded samples."""

    body_pose_at = MissionPhase.body_pose_at

    def __init__(self, samples, collection_pose=None):
        self.pose_track = list(samples)
        self.collection_pose = np.eye(4) if collection_pose is None else collection_pose


class WorldFromBodyTests(unittest.TestCase):
    """The convention, against USD's own: translate(1,2,0) + rotateZ(90) sends body +X to world +Y."""

    def test_matches_usd_row_vector_convention(self):
        m = world_from_body(1.0, 2.0, 0.0, math.radians(90))[0]
        np.testing.assert_allclose(m[3, :3], [1, 2, 0], atol=1e-12)
        # body +X -> world +Y, about the body's own origin, then translated.
        np.testing.assert_allclose(np.r_[1, 0, 0, 1] @ m, [1, 3, 0, 1], atol=1e-12)
        np.testing.assert_allclose(np.r_[0, 1, 0, 1] @ m, [0, 2, 0, 1], atol=1e-12)

    def test_identity_when_the_body_is_at_the_origin_facing_x(self):
        np.testing.assert_allclose(world_from_body(0, 0, 0, 0)[0], np.eye(4), atol=1e-12)

    def test_a_ray_taken_into_the_body_frame_comes_back_consistent(self):
        """The whole point: rays_into_body must undo exactly what world_from_body applied."""
        rays_into_body, _ = raycast_transforms()
        pose = world_from_body([2.0], [-1.0], [0.35], [math.radians(40)])
        origin = np.array([[0.0, 0.0, 1.0]])
        direction = np.array([[1.0, 0.0, 0.0]])
        ob, db = rays_into_body(origin, direction, pose)
        # Put the body-frame ray back in the world by the same transform: it must be the original ray.
        np.testing.assert_allclose(np.c_[ob, np.ones(1)] @ pose[0], np.c_[origin, np.ones(1)], atol=1e-12)
        np.testing.assert_allclose(db @ pose[0][:3, :3], direction, atol=1e-12)

    def test_z_comes_from_the_sample_not_a_constant(self):
        self.assertAlmostEqual(world_from_body(0, 0, 0.61, 0)[0][3, 2], 0.61)


class BodyPoseAtTests(unittest.TestCase):
    """Interpolating the recorded samples onto the ray times."""

    def track(self):
        # (t, x, y, z, yaw_deg): walking +X at 1 m/s, turning 90 deg over the second.
        return _Track([(1.0, 0.0, 0.0, 0.5, 0.0), (2.0, 1.0, 0.0, 0.5, 90.0)])

    def test_between_samples_it_interpolates(self):
        m = self.track().body_pose_at(np.array([1.5]))[0]
        np.testing.assert_allclose(m[3, :3], [0.5, 0.0, 0.5], atol=1e-12)
        self.assertAlmostEqual(math.degrees(math.atan2(m[0, 1], m[0, 0])), 45.0, places=9)

    def test_outside_the_samples_it_holds_the_nearest(self):
        """Before dispatch the robot stood at its dock; after the last sample it has stopped."""
        poses = self.track().body_pose_at(np.array([0.0, 9.0]))
        np.testing.assert_allclose(poses[0][3, :3], [0.0, 0.0, 0.5], atol=1e-12)
        np.testing.assert_allclose(poses[1][3, :3], [1.0, 0.0, 0.5], atol=1e-12)

    def test_the_heading_is_unwrapped_before_interpolating(self):
        """179 deg to -179 deg is a two degree turn through 180, not a 358 degree spin back through 0."""
        track = _Track([(0.0, 0.0, 0.0, 0.0, 179.0), (1.0, 0.0, 0.0, 0.0, -179.0)])
        m = track.body_pose_at(np.array([0.5]))[0]
        yaw = math.degrees(math.atan2(m[0, 1], m[0, 0]))
        self.assertAlmostEqual(abs(yaw), 180.0, places=9)

    def test_one_matrix_per_ray_time(self):
        poses = self.track().body_pose_at(np.linspace(1.0, 2.0, 7))
        self.assertEqual(poses.shape, (7, 4, 4))
        # Monotonically advancing along +X, as a robot walking does.
        self.assertTrue(np.all(np.diff(poses[:, 3, 0]) > 0))

    def test_before_the_first_sample_the_body_is_where_it_was_collected(self):
        """A scan that lands before the mission's first step must put the robot at its dock. Identity
        would put it at the world origin instead, which is metres away and a different room entirely."""
        dock = world_from_body(-3.1, 1.4, 0.52, math.radians(15))[0]
        poses = _Track([], collection_pose=dock).body_pose_at(np.array([0.0, 1.0]))
        np.testing.assert_allclose(poses, np.tile(dock, (2, 1, 1)), atol=1e-12)


if __name__ == '__main__':
    unittest.main()
