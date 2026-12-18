"""sim/scene_builder/robot/mission_driver.py: the loop that joins the mission, the controller and PhysX.

Driven against a fake runner. The point is the wiring that cannot be checked in either pure module: the command is
held across substeps, physics advances the configured number of times, the pose is read from the articulation (not
from truth), and an achieved pose reaches the capture record.
"""
from __future__ import annotations

import math
import unittest

from portal_core.config import load_config
from portal_core.robot.command import CommandLimits
from portal_core.robot.mission import PhaseKind, plan_mission
from sim.scene_builder.robot.mission_driver import MissionDriver, yaw_deg_from_quat


class FakeArticulation:
    """Reports a pose the test controls, in the shape isaacsim's Articulation returns."""

    def __init__(self, position=(0.0, 0.0, 0.0), yaw_deg=0.0):
        self.set_pose(position, yaw_deg)

    def set_pose(self, position, yaw_deg):
        half = math.radians(yaw_deg) / 2.0
        self.position = tuple(float(v) for v in position)
        self.quat = (math.cos(half), 0.0, 0.0, math.sin(half))

    def get_world_poses(self):
        return [self.position], [self.quat]


class FakeRunner:
    """Records what the driver asked of the policy."""

    def __init__(self, position=(0.0, 0.0, 0.0), yaw_deg=0.0):
        self.articulation = FakeArticulation(position, yaw_deg)
        self.commands = []
        self.restarts = []

    def restart_from_default_state(self, command=None):
        self.restarts.append(command)

    def step(self, dt, command=None):
        self.commands.append((dt, tuple(command) if command is not None else None))


def _plan():
    cfg = load_config(environ={}, overrides={'robot': {'enabled': True}})
    return plan_mission(cfg.robot)


class QuaternionTests(unittest.TestCase):
    """An error here silently rotates every recorded capture pose, so it is checked directly."""

    def test_identity_is_zero_yaw(self):
        self.assertAlmostEqual(yaw_deg_from_quat(1.0, 0.0, 0.0, 0.0), 0.0, places=9)

    def test_known_yaws_round_trip(self):
        for yaw in (-180.0, -90.0, -45.0, 0.0, 30.0, 90.0, 179.0):
            with self.subTest(yaw=yaw):
                half = math.radians(yaw) / 2.0
                got = yaw_deg_from_quat(math.cos(half), 0.0, 0.0, math.sin(half))
                self.assertAlmostEqual(abs((got - yaw + 180.0) % 360.0 - 180.0), 0.0, places=6)

    def test_roll_and_pitch_do_not_leak_into_yaw(self):
        """A quadruped's body tilts while walking; the capture pose must still report heading."""
        roll = math.radians(12.0) / 2.0
        q = (math.cos(roll), math.sin(roll), 0.0, 0.0)      # pure roll
        self.assertAlmostEqual(yaw_deg_from_quat(*q), 0.0, places=6)


class PhysicsCallbackTests(unittest.TestCase):
    """The policy advances from the physics callback, once per physics tick.

    Measured 2026-12-17: driving it from the timeline loop instead desynchronises its controller clock from
    PhysX and the robot does not walk -- 1.6 m then frozen, even on the vendor's flat grid at the trained rate.
    """

    def setUp(self):
        self.runner = FakeRunner()
        self.driver = MissionDriver(runner=self.runner, plan=_plan(), physics_dt=1.0 / 480.0, substeps=8)

    def test_the_callback_does_nothing_before_start(self):
        self.driver.on_physics_step(1.0 / 480.0)
        self.assertEqual(self.runner.commands, [])
        self.assertEqual(self.driver.steps, 0)

    def test_each_callback_advances_the_policy_once(self):
        self.driver.start()
        for _ in range(8):
            self.driver.on_physics_step(1.0 / 480.0)
        self.assertEqual(len(self.runner.commands), 8)
        self.assertEqual(self.driver.steps, 8)

    def test_the_current_command_is_what_the_callback_sends(self):
        self.driver.start()
        self.driver.observe(0.0)
        expected = self.driver.command.as_policy_command()
        self.driver.on_physics_step(1.0 / 480.0)
        self.assertEqual(self.runner.commands[-1][1], expected)

    def test_the_physics_dt_of_the_callback_is_passed_through(self):
        """PhysX reports the step it actually took; the driver must not substitute its own."""
        self.driver.start()
        self.driver.on_physics_step(1.0 / 123.0)
        self.assertAlmostEqual(self.runner.commands[-1][0], 1.0 / 123.0, places=12)

    def test_a_zero_dt_falls_back_to_the_configured_step(self):
        self.driver.start()
        self.driver.on_physics_step(0.0)
        self.assertAlmostEqual(self.runner.commands[-1][0], 1.0 / 480.0, places=12)

    def test_a_policy_error_is_recorded_and_never_raised(self):
        """A physics callback that raises would tear down the run mid-step."""
        class Failing(FakeRunner):
            def step(self, dt, command=None):
                raise RuntimeError('policy exploded')

        driver = MissionDriver(runner=Failing(), plan=_plan(), physics_dt=1.0 / 480.0, substeps=8)
        driver.start()
        driver.on_physics_step(1.0 / 480.0)          # must not raise
        self.assertIn('policy exploded', driver.failure)
        self.assertIn('policy_failure', driver.as_dict())
        driver.on_physics_step(1.0 / 480.0)          # and stays stopped
        self.assertEqual(driver.steps, 0)

    def test_start_puts_the_policy_in_its_default_state_with_a_stop(self):
        self.driver.start()
        self.assertEqual(self.runner.restarts, [(0.0, 0.0, 0.0)])


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.plan = _plan()
        self.runner = FakeRunner()
        self.driver = MissionDriver(runner=self.runner, plan=self.plan, physics_dt=1.0 / 480.0, substeps=8)
        self.driver.start()

    def test_pose_comes_from_the_articulation(self):
        self.runner.articulation.set_pose((1.5, -2.5, -0.317), 42.0)
        position, yaw = self.driver.pose()
        self.assertEqual(position, (1.5, -2.5, -0.317))
        self.assertAlmostEqual(yaw, 42.0, places=6)

    def test_observe_advances_the_mission_and_returns_a_command(self):
        cmd = self.driver.observe(0.0)
        self.assertIsNotNone(cmd)
        self.assertIsNotNone(self.driver.state.phase_started_s)

    def test_a_capture_records_the_achieved_pose_not_the_commanded_one(self):
        """The whole reason the mission is a state machine: with a dynamic gait the image is only interpretable
        together with where the robot actually stood."""
        target = next(p for p in self.plan.phases if p.capture)
        # Stand slightly off the commanded pose, as a real gait would.
        achieved = (target.target_xyz_m[0] + 0.2, target.target_xyz_m[1] - 0.1, target.target_xyz_m[2])
        self.runner.articulation.set_pose(achieved, target.target_yaw_deg + 5.0)
        # Walk the mission forward until the capture happens.
        t = 0.0
        for _ in range(4000):
            self.driver.observe(t)
            t += 1.0 / 60.0
            if self.driver.state.captures:
                break
        self.assertTrue(self.driver.state.captures, 'no capture was recorded')
        record = self.driver.state.captures[0]
        self.assertEqual(record.achieved_xyz_m, achieved)
        self.assertNotEqual(record.achieved_xyz_m, record.commanded_xyz_m)
        self.assertGreater(record.position_error_m, 0.0)

    def test_the_record_carries_the_physics_rate_it_ran_at(self):
        for _ in range(8):
            self.driver.on_physics_step(1.0 / 480.0)
        record = self.driver.as_dict()
        self.assertEqual(record['physics']['substeps_per_update'], 8)
        self.assertAlmostEqual(record['physics']['rate_hz'], 480.0, places=3)
        self.assertEqual(record['physics']['steps'], 8)


if __name__ == '__main__':
    unittest.main()
