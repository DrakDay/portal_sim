"""Turn a mission phase and an observed pose into a base-frame velocity command.

Pure: no Isaac Sim, no USD. The policy consumes `[vx, vy, wz]` in the robot's own frame (forward, left, yaw rate),
so this module is the bridge between the mission's world-frame targets and what the gait can be told.

Why a proportional controller and not a trajectory: the gait decides where the feet go, and lands within ~0.6 m of
a commanded pose. Anything finer than "walk towards the target, face the target heading, slow down when close"
would be precision the actuator cannot deliver. The mission state machine handles arrival, timeouts and capture;
this module only answers "which way, how fast, right now".
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from portal_core.robot.mission import Phase, PhaseKind

# Phases in which the robot must not move: it is holding still to be photographed, or the mission is over.
STATIONARY_PHASES = frozenset({PhaseKind.SETTLE, PhaseKind.CAPTURE, PhaseKind.DONE, PhaseKind.FAILED})


def _wrap_deg(angle: float) -> float:
    """Signed angle in (-180, 180]."""
    return (angle + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class CommandLimits:
    """Bounds the gait is asked to respect. Defaults are the policy's own training command ranges.

    The policy was trained with a command range, and a command outside it is extrapolation: the gait may do
    anything. These are not tuning knobs for speed -- `mission.speed_mps` is -- they are the envelope.
    """

    max_linear_mps: float = 1.5
    max_yaw_rate_dps: float = 90.0
    # Below this heading error the robot walks forward while turning; above it, it turns on the spot first, so it
    # does not arc wide around an inspection point in a room where clearance is 0.1 m.
    walk_while_turning_deg: float = 45.0
    # Proportional gain on heading error, in yaw rate per degree of error.
    yaw_gain_dps_per_deg: float = 2.0
    # Within this distance the commanded speed scales down linearly, so the robot does not overshoot the target.
    slow_within_m: float = 0.5
    # A legged gait has a minimum effective speed: below it the policy shifts weight without taking a step, so
    # the robot creeps or stalls while the arrival timeout runs out. Measured 2026-12-17: 304 of 600 recorded
    # updates commanded 0 < vx < 0.15 m/s and together produced 0.61 m, and wp_1 timed out with the robot parked
    # 0.15 m short of it. Commands below this are raised to it; nearer than that, the mission is already within
    # its arrival tolerance and the phase ends on position rather than on creeping closer.
    min_effective_mps: float = 0.25


@dataclass(frozen=True)
class BaseCommand:
    """A base-frame planar velocity command, as the policy expects it."""

    vx_mps: float = 0.0
    vy_mps: float = 0.0
    yaw_rate_dps: float = 0.0

    def as_policy_command(self) -> tuple[float, float, float]:
        """`[vx, vy, wz]` with the yaw rate in rad/s, which is what the policy observes."""
        return (self.vx_mps, self.vy_mps, math.radians(self.yaw_rate_dps))

    def as_dict(self) -> dict:
        return {'vx_mps': round(self.vx_mps, 6), 'vy_mps': round(self.vy_mps, 6),
                'yaw_rate_dps': round(self.yaw_rate_dps, 4)}


STOP = BaseCommand()


def command_for(phase: Phase | None, position: Sequence[float], yaw_deg: float,
                limits: CommandLimits = CommandLimits()) -> BaseCommand:
    """The velocity to command now, given the phase and where the robot actually is.

    `position` is the robot body in the portal frame and `yaw_deg` its heading there. Returns STOP when there is
    nothing to drive, so a caller can pass the result straight to the policy every tick.
    """
    if phase is None or phase.kind in STATIONARY_PHASES or phase.speed_mps <= 0.0:
        return STOP

    dx = phase.target_xyz_m[0] - position[0]
    dy = phase.target_xyz_m[1] - position[1]
    distance = math.hypot(dx, dy)

    # Close enough that heading is all that is left: turn in place to the target heading. Without this the robot
    # would keep nudging its position while the mission waits for the heading tolerance.
    if distance <= limits.slow_within_m * 0.2:
        yaw_error = _wrap_deg(phase.target_yaw_deg - yaw_deg)
        return BaseCommand(yaw_rate_dps=_clamp(yaw_error * limits.yaw_gain_dps_per_deg, limits.max_yaw_rate_dps))

    # Heading error towards the target position, in the robot's own frame.
    bearing = math.degrees(math.atan2(dy, dx))
    heading_error = _wrap_deg(bearing - yaw_deg)
    yaw_rate = _clamp(heading_error * limits.yaw_gain_dps_per_deg, limits.max_yaw_rate_dps)

    speed = min(phase.speed_mps, limits.max_linear_mps)
    if distance < limits.slow_within_m:
        speed *= distance / limits.slow_within_m
    # Keep the command above the gait's minimum effective speed, but never above what the phase asked for: a
    # creeping command neither moves the robot nor ends the phase, it only spends the arrival timeout.
    speed = min(max(speed, min(limits.min_effective_mps, phase.speed_mps)), phase.speed_mps)
    # Facing far from the target: turn first. Walking while badly misaligned sweeps a wide arc, and the clearance
    # beside the track bed is 0.1 m (measured 2026-12-17).
    if abs(heading_error) > limits.walk_while_turning_deg:
        return BaseCommand(yaw_rate_dps=yaw_rate)
    # Project the speed onto the robot's forward axis; the sideways remainder is left to the turn rather than
    # commanded as a strafe, which the gait handles less well than walking forward.
    return BaseCommand(vx_mps=speed * math.cos(math.radians(heading_error)), yaw_rate_dps=yaw_rate)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))
