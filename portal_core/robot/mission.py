"""Inspection mission: the phases a robot goes through, and the state machine that advances them.

Pure: no Isaac Sim, no USD, no truth. The simulator feeds measured poses in and gets a command out; the same state
machine would drive a real robot from its odometry.

Why this is a state machine and not a timed trajectory (as `sim/acquisition/plan.py` is for the cart): the cart is
kinematic, so its pose at every update is known in advance. The robot walks on a dynamically simulated RL gait that
lands within ~0.6 m / 27 deg of a commanded pose (measured on the bundled Spot example, 2026-12-17), and PhysX is
not bit-reproducible between runs. There is therefore no pose schedule to precompute: the mission advances on
*arrival*, which is observed, and gives up on a timeout, which is bounded. Every capture records the pose actually
reached, never the commanded one.

Phase order for N capture waypoints:

    undock -> (approach -> [refine] -> settle -> capture) x N -> return -> dock       (return_to_dock)
    undock -> (approach -> [refine] -> settle -> capture) x N                         (otherwise)

A waypoint that times out is abandoned (recorded with the reason) and the mission continues with the next one, so a
robot that cannot reach one inspection point never blocks the simulation.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from enum import Enum
from typing import Literal


class PhaseKind(str, Enum):
    """What the robot is doing. Values are stable: they are written into mission.json."""

    UNDOCK = 'undock'
    # A corner of a planned route, inserted between the commanded positions by
    # portal_core/robot/navigation.py (2026-12-18). It has no waypoint_id and nothing is captured
    # there: it exists only so the robot walks around the track bed instead of into it. Arrival needs
    # position alone, not heading -- the robot is passing through, and holding a heading at a corner it
    # is about to leave would cost a turn for nothing.
    TRANSIT = 'transit'
    APPROACH = 'approach'
    REFINE = 'refine'
    SETTLE = 'settle'
    CAPTURE = 'capture'
    RETURN = 'return'
    DOCK = 'dock'
    DONE = 'done'
    FAILED = 'failed'


# Why a waypoint ended the way it did; written into mission.json per waypoint.
WaypointOutcome = Literal['captured', 'timeout', 'skipped', 'mission_timeout']


@dataclass(frozen=True)
class Phase:
    """One step of the mission. `target` is a commanded pose, not a promise about where the robot will stand."""

    kind: PhaseKind
    target_xyz_m: tuple[float, float, float]
    target_yaw_deg: float
    waypoint_id: str | None = None          # None for undock / return / dock
    speed_mps: float = 1.0
    hold_s: float = 0.0                     # settle only
    capture: bool = False
    ptz: tuple[float, float, float] = (0.0, 0.0, 1.0)    # pan, tilt, zoom commanded at this waypoint


@dataclass(frozen=True)
class CaptureRecord:
    """One PTZ capture: what was asked for and what was actually achieved.

    The achieved pose is the point of this record. With a dynamic gait the commanded pose is an intention, so an
    image is only interpretable together with where the robot really stood when it was taken.
    """

    waypoint_id: str
    sim_t: float
    commanded_xyz_m: tuple[float, float, float]
    commanded_yaw_deg: float
    achieved_xyz_m: tuple[float, float, float]
    achieved_yaw_deg: float
    position_error_m: float
    yaw_error_deg: float
    ptz: tuple[float, float, float]         # pan, tilt, zoom as commanded
    refined: bool = False                   # the slow final approach ran

    def as_dict(self) -> dict:
        return {
            'waypoint_id': self.waypoint_id,
            'sim_t': round(self.sim_t, 9),
            'commanded': {'position_xyz_m': list(self.commanded_xyz_m), 'yaw_deg': self.commanded_yaw_deg},
            'achieved': {'position_xyz_m': [round(v, 6) for v in self.achieved_xyz_m],
                         'yaw_deg': round(self.achieved_yaw_deg, 3)},
            'error': {'position_m': round(self.position_error_m, 6), 'yaw_deg': round(self.yaw_error_deg, 3)},
            'ptz': {'pan_deg': self.ptz[0], 'tilt_deg': self.ptz[1], 'zoom': self.ptz[2]},
            'refined': self.refined,
        }


@dataclass(frozen=True)
class MissionPlan:
    """The phases of one mission, derived from configuration. Adding a waypoint extends it; nothing is hardcoded."""

    phases: tuple[Phase, ...]
    arrive_tolerance_m: float
    arrive_yaw_tolerance_deg: float
    arrive_timeout_s: float
    mission_timeout_s: float
    refine_within_m: float
    trigger: str

    @property
    def capture_waypoint_ids(self) -> tuple[str, ...]:
        return tuple(p.waypoint_id for p in self.phases if p.capture and p.waypoint_id)

    def as_dict(self) -> dict:
        return {
            'phases': [{'kind': p.kind.value, 'waypoint_id': p.waypoint_id,
                        'target_xyz_m': list(p.target_xyz_m), 'target_yaw_deg': p.target_yaw_deg,
                        'speed_mps': p.speed_mps, 'hold_s': p.hold_s, 'capture': p.capture}
                       for p in self.phases],
            'arrive_tolerance_m': self.arrive_tolerance_m,
            'arrive_yaw_tolerance_deg': self.arrive_yaw_tolerance_deg,
            'arrive_timeout_s': self.arrive_timeout_s,
            'mission_timeout_s': self.mission_timeout_s,
            'trigger': self.trigger,
        }


def select_waypoints(robot_cfg, ids: Sequence[str] | None):
    """`robot_cfg` with only the waypoints `ids` names, in the order it names them; all of them when None.

    The decision seat asks for particular waypoints (orchestration/); a name the configuration does not have
    is an error here rather than a silently shorter mission.
    """
    if ids is None:
        return robot_cfg
    by_id = {w.id: w for w in robot_cfg.waypoints}
    unknown = [i for i in ids if i not in by_id]
    if unknown or not ids:
        raise ValueError(f'mission waypoints: unknown {unknown}; configured {sorted(by_id)}' if unknown else
                         'mission waypoints: an empty selection')
    return replace(robot_cfg, waypoints=tuple(by_id[i] for i in ids))


def plan_mission(robot_cfg, *, speed_scale: float | None = None, grid=None) -> MissionPlan:
    """Build the phase sequence from `config/platforms/robot.yaml`.

    `speed_scale` overrides `scenario.speed_scale`, so one scenario sweep can vary speed without editing waypoints.

    `grid` is an inflated `portal_core.robot.navigation.OccupancyGrid`. Given one, the straight line
    between consecutive commanded positions is replaced by a planned route and its corners become
    TRANSIT phases, so the robot walks around the track bed rather than into it. Without one the mission
    is the straight-line sequence it was before 2026-12-18 -- which is what the synthetic tests drive,
    and what a caller gets when no map has been built for the scene.
    """
    m = robot_cfg.mission
    scale = robot_cfg.scenario.speed_scale if speed_scale is None else speed_scale
    if scale <= 0:
        raise ValueError('robot.scenario.speed_scale: must be positive')
    travel = m.speed_mps * scale
    refine = min(m.refine_speed_mps * scale, travel)
    dock_xyz, dock_yaw = tuple(robot_cfg.dock.position_xyz_m), robot_cfg.dock.yaw_deg

    def transit_to(frm: tuple[float, float, float], to: tuple[float, float, float]) -> list[Phase]:
        """TRANSIT phases for the corners between two commanded positions, endpoints excluded."""
        if grid is None:
            return []
        from portal_core.robot.navigation import plan as plan_route
        route = plan_route(grid, (frm[0], frm[1]), (to[0], to[1]),
                           snap_radius_m=m.route_snap_radius_m)
        return [Phase(PhaseKind.TRANSIT, (x, y, to[2]), 0.0, speed_mps=travel)
                for x, y in route[1:-1]]

    phases: list[Phase] = [Phase(PhaseKind.UNDOCK, dock_xyz, dock_yaw, speed_mps=refine)]
    previous = dock_xyz
    for w in robot_cfg.waypoints:
        xyz, yaw = tuple(w.position_xyz_m), w.yaw_deg
        ptz = (w.ptz.pan_deg, w.ptz.tilt_deg, w.ptz.zoom)
        phases.extend(transit_to(previous, xyz))
        previous = xyz
        phases.append(Phase(PhaseKind.APPROACH, xyz, yaw, waypoint_id=w.id, speed_mps=travel, ptz=ptz))
        if m.refine_enabled:
            phases.append(Phase(PhaseKind.REFINE, xyz, yaw, waypoint_id=w.id, speed_mps=refine, ptz=ptz))
        if w.capture:
            phases.append(Phase(PhaseKind.SETTLE, xyz, yaw, waypoint_id=w.id, hold_s=m.settle_s, ptz=ptz))
            phases.append(Phase(PhaseKind.CAPTURE, xyz, yaw, waypoint_id=w.id, capture=True,
                                speed_mps=0.0, ptz=ptz))
    if m.return_to_dock:
        phases.extend(transit_to(previous, dock_xyz))
        phases.append(Phase(PhaseKind.RETURN, dock_xyz, dock_yaw, speed_mps=travel))
        phases.append(Phase(PhaseKind.DOCK, dock_xyz, dock_yaw, speed_mps=refine))
    return MissionPlan(
        phases=tuple(phases),
        arrive_tolerance_m=m.arrive_tolerance_m,
        arrive_yaw_tolerance_deg=m.arrive_yaw_tolerance_deg,
        arrive_timeout_s=m.arrive_timeout_s,
        mission_timeout_s=m.mission_timeout_s,
        refine_within_m=m.refine_within_m,
        trigger=m.trigger,
    )


def _yaw_error(a: float, b: float) -> float:
    """Smallest absolute angle between two yaw values, in degrees."""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _ground_distance(position: Sequence[float], target: Sequence[float]) -> float:
    """Distance in the ground plane, ignoring height.

    Arrival is a question about where the robot stands, not how tall it is. A waypoint's z is the floor, while the
    body of a standing quadruped is about 0.55 m above it, so including z adds a constant offset larger than the
    arrival tolerance and no waypoint can ever be reached. Measured 2026-12-17: with 3-D distance, 0 of 600
    recorded updates satisfied arrival at wp_2; with ground distance, 290 did.
    """
    return math.hypot(target[0] - position[0], target[1] - position[1])


@dataclass
class MissionState:
    """Advances the plan from observed poses. Mutable by design: one instance per mission.

    Call `update(sim_t, position, yaw)` once per simulation step. It returns the command to apply, and records a
    capture when one is due. Nothing here reads truth: the pose comes from the robot's own articulation, which a
    real robot would report from its odometry.
    """

    plan: MissionPlan
    index: int = 0
    phase_started_s: float | None = None
    mission_started_s: float | None = None
    captures: list[CaptureRecord] = field(default_factory=list)
    outcomes: dict[str, WaypointOutcome] = field(default_factory=dict)
    _refined: set[str] = field(default_factory=set)
    _finished: bool = False
    _failure: str | None = None

    @property
    def phase(self) -> Phase | None:
        return self.plan.phases[self.index] if self.index < len(self.plan.phases) else None

    @property
    def kind(self) -> PhaseKind:
        if self._failure:
            return PhaseKind.FAILED
        p = self.phase
        return p.kind if p else PhaseKind.DONE

    @property
    def finished(self) -> bool:
        return self._finished or self.index >= len(self.plan.phases)

    def update(self, sim_t: float, position: Sequence[float], yaw_deg: float) -> Phase | None:
        """Advance the mission and return the phase to command now, or None when the mission is over."""
        if self.finished:
            return None
        if self.mission_started_s is None:
            self.mission_started_s = sim_t
        if sim_t - self.mission_started_s > self.plan.mission_timeout_s:
            self._abandon_remaining('mission_timeout')
            self._failure = 'mission_timeout'
            self._finished = True
            return None
        if self.phase_started_s is None:
            self.phase_started_s = sim_t

        p = self.phase
        assert p is not None
        elapsed = sim_t - self.phase_started_s
        dist = _ground_distance(position, p.target_xyz_m)
        yaw_err = _yaw_error(yaw_deg, p.target_yaw_deg)

        if p.kind is PhaseKind.CAPTURE:
            self._record_capture(sim_t, position, yaw_deg, p, dist, yaw_err)
            self._advance(sim_t)
            return self.phase

        if p.kind is PhaseKind.SETTLE:
            if elapsed >= p.hold_s:
                self._advance(sim_t)
            return self.phase

        if p.kind is PhaseKind.UNDOCK:
            # Leaving the dock is complete as soon as the robot stands and has cleared it.
            if elapsed >= 0.0 and dist >= 0.0:
                self._advance(sim_t)
            return self.phase

        if p.kind is PhaseKind.TRANSIT:
            # A route corner: position alone ends it. Requiring the heading too would make the robot
            # turn to face a direction it is about to leave, and the corner carries no heading worth
            # holding -- navigation chose it for where it is, not for where it points.
            if dist <= self.plan.arrive_tolerance_m:
                self._advance(sim_t)
            elif elapsed >= self.plan.arrive_timeout_s:
                # Blocked or overshot: press on to the next phase rather than stall the mission at a
                # corner that exists only to shape the path.
                self._advance(sim_t)
            return self.phase

        arrived = dist <= self.plan.arrive_tolerance_m and yaw_err <= self.plan.arrive_yaw_tolerance_deg
        if p.kind is PhaseKind.REFINE:
            if p.waypoint_id:
                self._refined.add(p.waypoint_id)
            if arrived:
                self._advance(sim_t)
            elif elapsed >= self.plan.arrive_timeout_s:
                # Still not on target (position or heading): abandon this waypoint rather than capture from a
                # pose that does not look at the cart. A wrongly aimed image is worse than a missing one.
                if p.waypoint_id:
                    self.outcomes[p.waypoint_id] = 'timeout'
                    self._skip_waypoint(p.waypoint_id, sim_t)
                else:
                    self._advance(sim_t)
            return self.phase

        # The approach hands over to the slow refining phase once the robot is near, even if the heading is still
        # off: correcting heading is exactly what refining is for. Without a refining phase, only a full arrival
        # (position and heading) ends the approach.
        if arrived or (p.kind is PhaseKind.APPROACH and dist <= self.plan.refine_within_m
                       and self._next_kind() is PhaseKind.REFINE):
            self._advance(sim_t)
            return self.phase

        if elapsed >= self.plan.arrive_timeout_s:
            # Give up on this waypoint, record why, and skip straight to the next one.
            if p.waypoint_id:
                self.outcomes[p.waypoint_id] = 'timeout'
                self._skip_waypoint(p.waypoint_id, sim_t)
            else:
                self._advance(sim_t)
            return self.phase
        return p

    def _next_kind(self) -> PhaseKind | None:
        nxt = self.index + 1
        return self.plan.phases[nxt].kind if nxt < len(self.plan.phases) else None

    def _advance(self, sim_t: float) -> None:
        self.index += 1
        self.phase_started_s = sim_t
        if self.index >= len(self.plan.phases):
            self._finished = True

    def _skip_waypoint(self, waypoint_id: str, sim_t: float) -> None:
        """Drop every remaining phase of this waypoint, including its capture."""
        while self.index < len(self.plan.phases) and self.plan.phases[self.index].waypoint_id == waypoint_id:
            self.index += 1
        self.phase_started_s = sim_t
        if self.index >= len(self.plan.phases):
            self._finished = True

    def _abandon_remaining(self, outcome: WaypointOutcome) -> None:
        for p in self.plan.phases[self.index:]:
            if p.capture and p.waypoint_id:
                self.outcomes.setdefault(p.waypoint_id, outcome)

    def _record_capture(self, sim_t: float, position: Sequence[float], yaw_deg: float, p: Phase,
                        dist: float, yaw_err: float) -> None:
        wp = p.waypoint_id or ''
        self.captures.append(CaptureRecord(
            waypoint_id=wp,
            sim_t=sim_t,
            commanded_xyz_m=p.target_xyz_m,
            commanded_yaw_deg=p.target_yaw_deg,
            achieved_xyz_m=tuple(float(v) for v in tuple(position)[:3]),
            achieved_yaw_deg=float(yaw_deg),
            position_error_m=dist,
            yaw_error_deg=yaw_err,
            ptz=p.ptz,
            refined=wp in self._refined,
        ))
        self.outcomes[wp] = 'captured'

    def as_dict(self) -> dict:
        """The mission record written to runs/<pass>/robot/mission.json."""
        return {
            'plan': self.plan.as_dict(),
            'captures': [c.as_dict() for c in self.captures],
            'outcomes': dict(self.outcomes),
            'finished': self.finished,
            'failure': self._failure,
        }
