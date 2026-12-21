"""Mission planning and the arrival state machine (portal_core/robot/mission.py).

The robot walks on a dynamically simulated gait, so these tests drive the state machine with poses that miss their
target the way a real gait does, and check that the mission still terminates, records what was achieved, and never
blocks on a waypoint it cannot reach.
"""
from __future__ import annotations

import math
import unittest
from dataclasses import dataclass, field, replace

from portal_core.robot.mission import MissionState, PhaseKind, plan_mission, select_waypoints


# Minimal stand-ins for the typed config, so the tests do not depend on config/platforms/robot.yaml's current values.
@dataclass(frozen=True)
class FakePtz:
    pan_deg: float = 0.0
    tilt_deg: float = -10.0
    zoom: float = 2.0


@dataclass(frozen=True)
class FakeWaypoint:
    id: str
    position_xyz_m: tuple[float, float, float]
    yaw_deg: float = -90.0
    ptz: FakePtz = FakePtz()
    capture: bool = True


@dataclass(frozen=True)
class FakeDock:
    position_xyz_m: tuple[float, float, float] = (-1.6, 1.2, -0.317)
    yaw_deg: float = 0.0


@dataclass(frozen=True)
class FakeMission:
    speed_mps: float = 1.0
    settle_s: float = 1.5
    arrive_tolerance_m: float = 0.35
    arrive_yaw_tolerance_deg: float = 20.0
    refine_enabled: bool = True
    refine_within_m: float = 0.8
    refine_speed_mps: float = 0.3
    arrive_timeout_s: float = 30.0
    mission_timeout_s: float = 300.0
    return_to_dock: bool = True
    trigger: str = 'on_alert'


@dataclass(frozen=True)
class FakeScenario:
    speed_scale: float = 1.0


@dataclass(frozen=True)
class FakeRobot:
    dock: FakeDock = FakeDock()
    waypoints: tuple[FakeWaypoint, ...] = (
        FakeWaypoint('wp_1', (-1.07, 1.05, -0.317)),
        FakeWaypoint('wp_2', (-0.53, 1.05, -0.317)),
    )
    mission: FakeMission = FakeMission()
    scenario: FakeScenario = FakeScenario()


def run_mission(state, *, poses, dt=1 / 60, t0=0.0, limit=200_000):
    """Drive the state machine with a pose function until it finishes. Returns the number of steps taken."""
    t, steps = t0, 0
    while not state.finished and steps < limit:
        state.update(t, *poses(t, state))
        t += dt
        steps += 1
    return steps


def exact(target_fn):
    """Pose source that lands exactly on whatever the current phase commands."""
    def poses(t, state):
        p = state.phase
        return (p.target_xyz_m, p.target_yaw_deg) if p else ((0, 0, 0), 0.0)
    return poses


class SelectWaypointsTests(unittest.TestCase):
    """The decision seat names the waypoints; the mission visits exactly those, in that order."""

    def test_selection_keeps_the_requested_order(self):
        plan = plan_mission(select_waypoints(FakeRobot(), ['wp_2', 'wp_1']))
        self.assertEqual(plan.capture_waypoint_ids, ('wp_2', 'wp_1'))
        self.assertEqual(plan_mission(select_waypoints(FakeRobot(), ['wp_2'])).capture_waypoint_ids, ('wp_2',))

    def test_none_is_every_waypoint_and_unknown_is_an_error(self):
        robot = FakeRobot()
        self.assertIs(select_waypoints(robot, None), robot)
        for bad in (['wp_9'], []):
            with self.assertRaises(ValueError, msg=bad):
                select_waypoints(robot, bad)


class PlanTests(unittest.TestCase):
    def test_phase_order_for_two_waypoints(self):
        plan = plan_mission(FakeRobot())
        kinds = [p.kind for p in plan.phases]
        self.assertEqual(kinds, [
            PhaseKind.UNDOCK,
            PhaseKind.APPROACH, PhaseKind.REFINE, PhaseKind.SETTLE, PhaseKind.CAPTURE,
            PhaseKind.APPROACH, PhaseKind.REFINE, PhaseKind.SETTLE, PhaseKind.CAPTURE,
            PhaseKind.RETURN, PhaseKind.DOCK,
        ])
        self.assertEqual(plan.capture_waypoint_ids, ('wp_1', 'wp_2'))

    def test_adding_a_waypoint_extends_the_plan_without_code_change(self):
        """The configurability requirement: a third inspection point is YAML only."""
        two = plan_mission(FakeRobot())
        three = plan_mission(replace(FakeRobot(), waypoints=FakeRobot().waypoints + (
            FakeWaypoint('wp_3', (0.0, 1.05, -0.317)),)))
        self.assertEqual(len(three.phases) - len(two.phases), 4)   # approach, refine, settle, capture
        self.assertEqual(three.capture_waypoint_ids, ('wp_1', 'wp_2', 'wp_3'))

    def test_refine_disabled_drops_the_refine_phases(self):
        plan = plan_mission(replace(FakeRobot(), mission=FakeMission(refine_enabled=False)))
        self.assertNotIn(PhaseKind.REFINE, [p.kind for p in plan.phases])

    def test_no_return_to_dock_ends_after_the_last_capture(self):
        plan = plan_mission(replace(FakeRobot(), mission=FakeMission(return_to_dock=False)))
        self.assertEqual(plan.phases[-1].kind, PhaseKind.CAPTURE)

    def test_a_via_point_has_no_capture_phase(self):
        plan = plan_mission(replace(FakeRobot(), waypoints=(
            FakeWaypoint('via', (-1.5, 1.05, -0.317), capture=False),
            FakeWaypoint('wp_1', (-1.07, 1.05, -0.317)),
        )))
        self.assertEqual(plan.capture_waypoint_ids, ('wp_1',))
        self.assertEqual([p.kind for p in plan.phases if p.waypoint_id == 'via'],
                         [PhaseKind.APPROACH, PhaseKind.REFINE])

    def test_speed_scale_scales_travel_and_never_lets_refine_exceed_it(self):
        fast = plan_mission(FakeRobot(), speed_scale=2.0)
        approach = next(p for p in fast.phases if p.kind is PhaseKind.APPROACH)
        self.assertEqual(approach.speed_mps, 2.0)
        slow = plan_mission(replace(FakeRobot(), mission=FakeMission(speed_mps=0.2)), speed_scale=1.0)
        refine = next(p for p in slow.phases if p.kind is PhaseKind.REFINE)
        self.assertLessEqual(refine.speed_mps, 0.2)

    def test_non_positive_speed_scale_is_rejected(self):
        with self.assertRaises(ValueError):
            plan_mission(FakeRobot(), speed_scale=0.0)

    def test_waypoint_ptz_reaches_the_capture_phase(self):
        plan = plan_mission(FakeRobot())
        capture = next(p for p in plan.phases if p.capture)
        self.assertEqual(capture.ptz, (0.0, -10.0, 2.0))


class GroundDistanceTests(unittest.TestCase):
    """Arrival is measured in the ground plane, not in 3-D.

    A waypoint's z is the floor; a standing quadruped's body is ~0.55 m above it. Measured 2026-12-17 against a
    real gait: with 3-D distance, 0 of 600 recorded updates satisfied arrival at wp_2 and every waypoint timed
    out; with ground distance, 290 did. This is the regression that found it.
    """

    @staticmethod
    def _standing(height: float, offset_x: float = 0.0):
        """Pose source: the body `height` above whatever the phase commands, optionally offset horizontally."""
        def poses(t, state):
            p = state.phase
            if p is None:
                return (0.0, 0.0, 0.0), 0.0
            x, y, z = p.target_xyz_m
            return (x + offset_x, y, z + height), p.target_yaw_deg
        return poses

    def test_a_robot_standing_at_the_waypoint_arrives_despite_its_body_height(self):
        state = MissionState(plan_mission(FakeRobot()))
        # 0.55 m is a real standing Spot, and more than arrive_tolerance_m.
        run_mission(state, poses=self._standing(0.55))
        self.assertTrue(state.finished, 'mission did not finish with the robot standing on its waypoints')
        self.assertEqual(state.outcomes, {'wp_1': 'captured', 'wp_2': 'captured'})

    def test_height_alone_never_prevents_arrival(self):
        state = MissionState(plan_mission(FakeRobot()))
        run_mission(state, poses=self._standing(5.0))      # absurd height, still irrelevant to where it stands
        self.assertEqual(state.outcomes, {'wp_1': 'captured', 'wp_2': 'captured'})

    def test_horizontal_offset_beyond_tolerance_still_prevents_arrival(self):
        """The fix must not make arrival unconditional: ground distance is still checked."""
        plan = plan_mission(FakeRobot())
        state = MissionState(plan)
        far = plan.arrive_tolerance_m + plan.refine_within_m + 1.0
        run_mission(state, poses=self._standing(0.55, offset_x=far))
        self.assertEqual(set(state.outcomes.values()), {'timeout'})
        self.assertEqual(state.captures, [])


class ArrivalTests(unittest.TestCase):
    def test_a_mission_with_exact_poses_captures_every_waypoint(self):
        state = MissionState(plan_mission(FakeRobot()))
        run_mission(state, poses=exact(None))
        self.assertTrue(state.finished)
        self.assertEqual([c.waypoint_id for c in state.captures], ['wp_1', 'wp_2'])
        self.assertEqual(state.outcomes, {'wp_1': 'captured', 'wp_2': 'captured'})

    def test_capture_records_the_achieved_pose_not_the_commanded_one(self):
        """With a real gait the two differ; the image is only interpretable with the achieved pose."""
        plan = plan_mission(FakeRobot())
        state = MissionState(plan)
        offset = (0.2, -0.1, 0.0)

        def poses(t, s):
            p = s.phase
            if not p:
                return ((0, 0, 0), 0.0)
            xyz = tuple(a + b for a, b in zip(p.target_xyz_m, offset))
            return xyz, p.target_yaw_deg + 8.0

        run_mission(state, poses=poses)
        self.assertEqual(len(state.captures), 2)
        for c in state.captures:
            self.assertNotEqual(c.achieved_xyz_m, c.commanded_xyz_m)
            self.assertAlmostEqual(c.position_error_m, math.dist((0, 0, 0), offset), places=6)
            self.assertAlmostEqual(c.yaw_error_deg, 8.0, places=6)

    def test_a_pose_outside_the_tolerance_times_out_and_the_mission_continues(self):
        """A waypoint the gait cannot reach must not block the simulation."""
        plan = plan_mission(FakeRobot())
        state = MissionState(plan)

        def poses(t, s):
            p = s.phase
            if not p:
                return ((0, 0, 0), 0.0)
            if p.waypoint_id == 'wp_1':             # never arrives at the first waypoint
                return (10.0, 10.0, -0.317), 0.0
            return p.target_xyz_m, p.target_yaw_deg

        run_mission(state, poses=poses)
        self.assertTrue(state.finished)
        self.assertEqual(state.outcomes.get('wp_1'), 'timeout')
        self.assertEqual(state.outcomes.get('wp_2'), 'captured')
        self.assertEqual([c.waypoint_id for c in state.captures], ['wp_2'])

    def test_yaw_outside_tolerance_alone_prevents_arrival(self):
        plan = plan_mission(replace(FakeRobot(), waypoints=(FakeWaypoint('wp_1', (-1.0, 1.05, -0.317)),),
                                    mission=FakeMission(return_to_dock=False)))
        state = MissionState(plan)

        def poses(t, s):
            p = s.phase
            return (p.target_xyz_m, p.target_yaw_deg + 90.0) if p else ((0, 0, 0), 0.0)

        run_mission(state, poses=poses)
        self.assertEqual(state.outcomes.get('wp_1'), 'timeout')
        self.assertEqual(state.captures, [])

    def test_settle_holds_for_the_configured_time_before_capture(self):
        plan = plan_mission(replace(FakeRobot(), waypoints=(FakeWaypoint('wp_1', (-1.0, 1.05, -0.317)),),
                                    mission=FakeMission(settle_s=2.0, return_to_dock=False)))
        state = MissionState(plan)
        settle_steps = 0
        t, dt = 0.0, 1 / 60
        while not state.finished and t < 60:
            if state.kind is PhaseKind.SETTLE:
                settle_steps += 1
            p = state.phase
            state.update(t, p.target_xyz_m, p.target_yaw_deg)
            t += dt
        self.assertGreaterEqual(settle_steps * dt, 2.0 - dt)
        self.assertEqual(len(state.captures), 1)

    def test_capture_marks_whether_the_slow_approach_ran(self):
        state = MissionState(plan_mission(FakeRobot()))
        run_mission(state, poses=exact(None))
        self.assertTrue(all(c.refined for c in state.captures))
        no_refine = MissionState(plan_mission(replace(FakeRobot(), mission=FakeMission(refine_enabled=False))))
        run_mission(no_refine, poses=exact(None))
        self.assertTrue(all(not c.refined for c in no_refine.captures))

    def test_mission_timeout_ends_the_mission_and_marks_the_rest(self):
        plan = plan_mission(replace(FakeRobot(), mission=FakeMission(mission_timeout_s=5.0)))
        state = MissionState(plan)

        def poses(t, s):
            return (10.0, 10.0, -0.317), 0.0        # never arrives anywhere

        run_mission(state, poses=poses)
        self.assertTrue(state.finished)
        self.assertEqual(state.kind, PhaseKind.FAILED)
        self.assertEqual(state.as_dict()['failure'], 'mission_timeout')
        self.assertIn('mission_timeout', set(state.outcomes.values()))

    def test_update_after_the_mission_returns_none(self):
        state = MissionState(plan_mission(FakeRobot()))
        run_mission(state, poses=exact(None))
        self.assertIsNone(state.update(999.0, (0.0, 0.0, 0.0), 0.0))

    def test_recorded_mission_is_json_ready_and_carries_the_achieved_poses(self):
        state = MissionState(plan_mission(FakeRobot()))
        run_mission(state, poses=exact(None))
        d = state.as_dict()
        self.assertEqual(set(d), {'plan', 'captures', 'outcomes', 'finished', 'failure'})
        self.assertEqual(len(d['captures']), 2)
        first = d['captures'][0]
        self.assertEqual(set(first), {'waypoint_id', 'sim_t', 'commanded', 'achieved', 'error', 'ptz', 'refined'})
        self.assertIn('position_xyz_m', first['achieved'])
        import json
        json.dumps(d)       # must not raise


if __name__ == '__main__':
    unittest.main()
