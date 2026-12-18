"""Run one inspection mission: step physics, read the robot's pose, drive the gait, record what happened.

Needs Isaac Sim. This is the only place the pure mission state machine (`portal_core/robot/mission.py`) and the
pure velocity controller (`portal_core/robot/command.py`) meet the simulator; both are testable without it, and
this module is the thin, untestable-offline layer between them and PhysX.

How the two clocks meet. The policy must be advanced once per *physics* tick, from a physics callback: its
controller clock counts ticks and applies the command every `decimation`-th one, so driving it from the timeline
loop instead desynchronises it from PhysX and the robot stands still (measured 2026-12-17 -- even on the vendor's
own flat grid at the trained 500 Hz, a manually stepped runner walked 1.6 m and then froze). The mission, by
contrast, is advanced once per timeline update, where the rest of the acquisition already lives:

    physics callback (every physics tick, 480 Hz):
        runner.step(dt, self.command)         # the runner applies decimation internally
    timeline update (60 Hz):
        pose    = articulation pose, in the portal frame
        phase   = mission.update(sim_t, pose) # advances on arrival, gives up on timeout
        command = command_for(phase, pose)    # what the callback will send from now on

The pose fed to the mission is the robot's own articulation pose, which a real robot would report from odometry --
not truth. `evaluation/` is the only consumer of truth in this project and nothing here reads it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from portal_core.robot.command import STOP, BaseCommand, CommandLimits, command_for
from portal_core.robot.mission import MissionPlan, MissionState, PhaseKind


def yaw_deg_from_quat(w: float, x: float, y: float, z: float) -> float:
    """Yaw about +Z in degrees from a WXYZ quaternion.

    Pure, and separate from the articulation so it can be checked without Isaac: an error here would silently
    rotate every recorded capture pose.
    """
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny, cosy))


def _row(values) -> list[float]:
    """First row of an articulation pose result, as plain floats.

    The articulation returns a (1, N) batch whose type depends on the active backend: numpy, torch, or -- on the
    GPU pipeline -- a warp array that refuses item indexing. `numpy()` / `tolist()` / `list()` cover all three.
    """
    # torch tensors on the GPU refuse .numpy(); .cpu() first when it exists. warp arrays offer .numpy().
    for convert in ('cpu', 'numpy', 'tolist'):
        method = getattr(values, convert, None)
        if callable(method):
            try:
                values = method()
            except Exception:  # noqa: BLE001 - try the next conversion rather than guess the backend
                continue
    row = values[0] if len(values) and hasattr(values[0], '__len__') else values
    return [float(v) for v in row]


@dataclass
class MissionDriver:
    """Drives one mission on a spawned policy runner.

    `runner` is an isaacsim RobotPolicyRunner (spawned, with its articulation initialised). `physics_dt` and
    `substeps` come from configuration via the physics scene, so the rate the gait runs at is the configured one
    and not a second opinion.
    """

    runner: object
    plan: MissionPlan
    physics_dt: float
    substeps: int
    limits: CommandLimits = field(default_factory=CommandLimits)
    state: MissionState = field(init=False)
    command: BaseCommand = field(default=STOP)
    started: bool = False
    steps: int = 0
    failure: str | None = None
    # A capture the state machine recorded that the caller has not rendered yet (R4, see observe()).
    pending_capture: object | None = None

    def __post_init__(self) -> None:
        self.state = MissionState(plan=self.plan)

    @property
    def finished(self) -> bool:
        return self.state.finished

    def pose(self) -> tuple[tuple[float, float, float], float]:
        """The robot body pose in the portal frame: (x, y, z) and yaw in degrees.

        On the GPU pipeline the articulation returns warp arrays, which do not support item indexing, so the
        values are pulled to host as a flat list first. Works the same for numpy and torch backends.
        """
        positions, orientations = self.runner.articulation.get_world_poses()
        p = _row(positions)
        q = _row(orientations)
        return (p[0], p[1], p[2]), yaw_deg_from_quat(q[0], q[1], q[2], q[3])

    def start(self) -> None:
        """Put the policy in its default state and establish the first command, before the first physics step."""
        self.runner.restart_from_default_state(STOP.as_policy_command())
        self.started = True

    def on_physics_step(self, step_dt: float, context: object = None) -> None:
        """Advance the policy by one physics tick. Register this on the physics step event.

        A physics callback must not raise: an exception here would be swallowed or would tear down the run
        mid-step, so a policy failure is recorded and the gait is left to settle instead.
        """
        if not self.started or self.failure is not None:
            return
        try:
            self.runner.step(step_dt or self.physics_dt, self.command.as_policy_command())
        except Exception as error:  # noqa: BLE001 - a physics callback must not raise
            self.failure = f'{type(error).__name__}: {error}'
            return
        self.steps += 1

    def observe(self, sim_t: float) -> BaseCommand:
        """Advance the mission from the observed pose and recompute the command. Returns the new command.

        A capture that just happened is left in `pending_capture` rather than rendered here: rendering
        drives Replicator, which steps the renderer, and `observe` is called from the timeline loop next
        to the physics callback. The caller takes the capture at its own point in the loop (R4).
        """
        position, yaw = self.pose()
        before = len(self.state.captures)
        phase = self.state.update(sim_t, position, yaw)
        if len(self.state.captures) > before:
            self.pending_capture = self.state.captures[-1]
        self.command = command_for(phase, position, yaw, self.limits)
        return self.command

    def take_capture(self):
        """The capture recorded since the last call, or None. Clearing it is the caller's signal it ran."""
        capture, self.pending_capture = self.pending_capture, None
        return capture

    def as_dict(self) -> dict:
        """The mission record, with the driver's own counters."""
        record = self.state.as_dict()
        record['physics'] = {'dt_s': self.physics_dt, 'substeps_per_update': self.substeps,
                             'rate_hz': round(1.0 / self.physics_dt, 3), 'steps': self.steps}
        if self.failure is not None:
            record['policy_failure'] = self.failure
        return record
