"""portal_core/robot/command.py: mission phase + observed pose -> base-frame velocity command.

The robot walks on a gait that lands within ~0.6 m of a commanded pose, so these tests check the decisions the
controller makes (turn first, walk forward, slow down, stop), not a numeric trajectory it cannot deliver.
"""
from __future__ import annotations

import math
import unittest

from portal_core.robot.command import STOP, BaseCommand, CommandLimits, command_for
from portal_core.robot.mission import Phase, PhaseKind

LIMITS = CommandLimits()


def phase(kind=PhaseKind.APPROACH, target=(1.0, 0.0, 0.0), yaw=0.0, speed=1.0, **kw) -> Phase:
    return Phase(kind=kind, target_xyz_m=target, target_yaw_deg=yaw, speed_mps=speed, **kw)


class StationaryTests(unittest.TestCase):
    def test_no_phase_is_a_stop(self):
        self.assertEqual(command_for(None, (0.0, 0.0, 0.0), 0.0), STOP)

    def test_settle_and_capture_hold_still(self):
        """The robot is being photographed: any motion smears the image and moves the recorded pose."""
        for kind in (PhaseKind.SETTLE, PhaseKind.CAPTURE):
            with self.subTest(kind=kind):
                p = phase(kind=kind, target=(5.0, 5.0, 0.0), speed=0.0)
                self.assertEqual(command_for(p, (0.0, 0.0, 0.0), 0.0), STOP)

    def test_zero_speed_phase_is_a_stop_whatever_the_distance(self):
        p = phase(speed=0.0, target=(10.0, 0.0, 0.0))
        self.assertEqual(command_for(p, (0.0, 0.0, 0.0), 0.0), STOP)


class HeadingTests(unittest.TestCase):
    def test_walks_forward_when_already_facing_the_target(self):
        p = phase(target=(5.0, 0.0, 0.0), speed=1.0)
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertAlmostEqual(cmd.vx_mps, 1.0, places=6)
        self.assertAlmostEqual(cmd.yaw_rate_dps, 0.0, places=6)

    def test_turns_in_place_when_badly_misaligned(self):
        """Walking while facing the wrong way sweeps a wide arc; clearance beside the track bed is 0.1 m."""
        p = phase(target=(0.0, 5.0, 0.0), speed=1.0)       # target is 90 deg to the left
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertEqual(cmd.vx_mps, 0.0)
        self.assertGreater(cmd.yaw_rate_dps, 0.0)

    def test_turn_direction_follows_the_shorter_way_round(self):
        left = command_for(phase(target=(0.0, 5.0, 0.0)), (0.0, 0.0, 0.0), 0.0, LIMITS)
        right = command_for(phase(target=(0.0, -5.0, 0.0)), (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertGreater(left.yaw_rate_dps, 0.0)
        self.assertLess(right.yaw_rate_dps, 0.0)

    def test_wraps_across_the_180_degree_seam(self):
        """A robot at +170 deg heading a target at -170 deg must turn 20 deg, not 340."""
        p = phase(target=(-5.0, -0.9, 0.0), speed=1.0)     # bearing about -170 deg
        cmd = command_for(p, (0.0, 0.0, 0.0), 170.0, LIMITS)
        self.assertLessEqual(abs(cmd.yaw_rate_dps), LIMITS.max_yaw_rate_dps)
        self.assertGreater(cmd.yaw_rate_dps, 0.0)          # shorter way is through 180

    def test_walks_and_turns_together_when_slightly_off(self):
        p = phase(target=(5.0, 1.0, 0.0), speed=1.0)       # about 11 deg off
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertGreater(cmd.vx_mps, 0.0)
        self.assertGreater(cmd.yaw_rate_dps, 0.0)


class ArrivalTests(unittest.TestCase):
    def test_slows_down_near_the_target(self):
        p = phase(target=(5.0, 0.0, 0.0), speed=1.0)
        far = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        near = command_for(p, (4.75, 0.0, 0.0), 0.0, LIMITS)
        self.assertLess(near.vx_mps, far.vx_mps)
        self.assertGreater(near.vx_mps, 0.0)

    def test_turns_to_the_target_heading_once_on_the_spot(self):
        """At the target position the remaining job is the heading the camera needs."""
        p = phase(target=(0.0, 0.0, 0.0), yaw=-90.0, speed=1.0)
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertEqual(cmd.vx_mps, 0.0)
        self.assertLess(cmd.yaw_rate_dps, 0.0)             # turn towards -90

    def test_stops_turning_when_the_heading_is_reached(self):
        p = phase(target=(0.0, 0.0, 0.0), yaw=-90.0, speed=1.0)
        cmd = command_for(p, (0.0, 0.0, 0.0), -90.0, LIMITS)
        self.assertAlmostEqual(cmd.yaw_rate_dps, 0.0, places=6)
        self.assertEqual(cmd.vx_mps, 0.0)


class MinimumEffectiveSpeedTests(unittest.TestCase):
    """A legged gait has a minimum effective speed; below it the policy shifts weight without stepping.

    Measured 2026-12-17: the robot parked 0.15 m short of wp_1 under a commanded 0.09 m/s and timed out, with 304
    of 600 updates commanding 0 < vx < 0.15 m/s for 0.61 m of travel in total.
    """

    def test_a_creeping_command_is_raised_to_the_gait_minimum(self):
        p = phase(target=(5.0, 0.0, 0.0), speed=1.0)
        cmd = command_for(p, (4.85, 0.0, 0.0), 0.0, LIMITS)     # 0.15 m out: would scale to 0.3 * speed
        self.assertGreaterEqual(cmd.vx_mps, LIMITS.min_effective_mps - 1e-9)

    def test_it_never_exceeds_what_the_phase_asked_for(self):
        """The refining phase is deliberately slow; the floor must not override it upwards."""
        p = phase(target=(5.0, 0.0, 0.0), speed=0.1)
        cmd = command_for(p, (4.9, 0.0, 0.0), 0.0, LIMITS)
        self.assertLessEqual(cmd.vx_mps, 0.1 + 1e-9)

    def test_a_stationary_phase_is_still_a_stop(self):
        """The floor applies to moving, not to holding still for a photograph."""
        p = phase(kind=PhaseKind.CAPTURE, target=(5.0, 0.0, 0.0), speed=0.0)
        self.assertEqual(command_for(p, (4.9, 0.0, 0.0), 0.0, LIMITS), STOP)

    def test_turning_in_place_near_the_target_commands_no_forward_speed(self):
        """Arrived on position: the remaining job is heading, and the floor must not push the robot past it."""
        p = phase(target=(0.0, 0.0, 0.0), yaw=-90.0, speed=1.0)
        cmd = command_for(p, (0.05, 0.0, 0.0), 0.0, LIMITS)
        self.assertEqual(cmd.vx_mps, 0.0)


class LimitTests(unittest.TestCase):
    def test_linear_speed_is_capped_at_the_trained_envelope(self):
        """mission.speed_mps is the intent; the policy's trained command range is the envelope."""
        p = phase(target=(50.0, 0.0, 0.0), speed=99.0)
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertLessEqual(cmd.vx_mps, LIMITS.max_linear_mps + 1e-9)

    def test_yaw_rate_is_capped(self):
        p = phase(target=(-5.0, 0.0, 0.0), speed=1.0)      # 180 deg away: maximum possible error
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertLessEqual(abs(cmd.yaw_rate_dps), LIMITS.max_yaw_rate_dps + 1e-9)

    def test_a_slower_phase_speed_is_respected(self):
        """The refining phase commands a lower speed; the controller must not raise it to the cap."""
        p = phase(target=(5.0, 0.0, 0.0), speed=0.3)
        cmd = command_for(p, (0.0, 0.0, 0.0), 0.0, LIMITS)
        self.assertAlmostEqual(cmd.vx_mps, 0.3, places=6)


class PolicyFormatTests(unittest.TestCase):
    def test_yaw_rate_is_converted_to_radians_for_the_policy(self):
        """The controller works in degrees (as the config does); the policy observes rad/s."""
        cmd = BaseCommand(vx_mps=0.5, vy_mps=0.0, yaw_rate_dps=90.0)
        vx, vy, wz = cmd.as_policy_command()
        self.assertAlmostEqual(vx, 0.5, places=9)
        self.assertAlmostEqual(vy, 0.0, places=9)
        self.assertAlmostEqual(wz, math.pi / 2, places=9)

    def test_command_round_trips_through_its_record(self):
        cmd = BaseCommand(vx_mps=1.0, vy_mps=-0.25, yaw_rate_dps=-12.5)
        self.assertEqual(cmd.as_dict(), {'vx_mps': 1.0, 'vy_mps': -0.25, 'yaw_rate_dps': -12.5})


if __name__ == '__main__':
    unittest.main()
