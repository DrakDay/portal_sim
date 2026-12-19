"""The inspection robot's mission as a phase of the live session. Needs Isaac Sim.

R5's remaining item, done 2026-12-18. Until now the mission could only be driven by
`wip/explore/run_mission.py`, a separate process whose images went straight to disk: the viewer never saw
the robot, and nothing could dispatch it from the interface.

Why a phase of the live session rather than an acquisition epoch of its own. A pass is nine instruments
recording continuously against a plan window; a mission is a gait walking a route and taking two
photographs, with no plan, no window and no instruments. Bending the pass abstraction around it would
have bought nothing. Sharing the session instead keeps the one thing that matters -- one timeline, one
stage, one physics scene -- so the robot walks through the same room the cart was just photographed in.

Dispatch is manual, from the interface, and that is the design rather than a shortcut: the simulator
sends its alerts out to the operator's AI agent, and the agent decides whether to send the robot (the
user's architecture, 2026-12-18). A simulator that dispatched on its own alert would be deciding
something that is not its to decide.
"""
from __future__ import annotations

import logging
import math
import time
from pathlib import Path

import numpy as np

logger = logging.getLogger(__name__)


def world_from_body(x, y, z, yaw_rad) -> np.ndarray:
    """(N, 4, 4) world-from-body transforms for a body standing upright and turning about Z.

    Row-vector convention, as USD writes transforms and as raycast.rays_into_body expects:
    p_world = p_body @ M, with the translation in row 3. Derived from USD's own output
    (translate(1,2,0) + rotateZ(90) sends body +X to world +Y), so do not transpose it.
    """
    x, y, z, yaw_rad = (np.atleast_1d(np.asarray(v, float)) for v in (x, y, z, yaw_rad))
    out = np.tile(np.eye(4), (len(x), 1, 1))
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    out[:, 0, 0], out[:, 0, 1] = c, s
    out[:, 1, 0], out[:, 1, 1] = -s, c
    out[:, 3, 0], out[:, 3, 1], out[:, 3, 2] = x, y, z
    return out

# What the viewer is told about the robot, published inside the session's status.
STATUS_KEYS = ('active', 'phase', 'waypoint', 'position_xyz_m', 'yaw_deg', 'outcomes', 'captures',
               'finished', 'failure', 'dispatched_reason')


class MissionPhase:
    """One dispatch of the robot: build the route, drive the gait, photograph, report.

    Created per dispatch and discarded when it ends, so a second dispatch starts from a clean state
    machine rather than inheriting the last one's outcomes.
    """

    def __init__(self, session, *, save: bool):
        self.session = session
        self.save = save
        self.driver = None
        self.runner = None
        self.payload_info: dict = {}
        self.capture = None
        self.synthesizer = None
        self.captures: dict[str, dict] = {}
        self.failure: str | None = None
        # (t, x, y, z, yaw_deg) sampled every update, so the LiDAR can intersect the robot where it was
        # at each ray's own time. A scan's rays are emitted across a scan period and the robot keeps
        # walking through it, so one pose per scan would smear its returns along the path it walked.
        self.pose_track: list[tuple[float, float, float, float, float]] = []
        # The pose the LiDAR collected the robot's triangles in: what body_pose_at answers before the
        # first sample, so an early scan puts the body at its dock rather than at the world origin.
        self.collection_pose = np.eye(4)
        self.started_wall = time.time()
        self.updates = 0

    # ---------------------------------------------------------------- setup
    def start(self) -> dict:
        """Spawn the robot, plan the route and begin. Returns what the ack reports."""
        s = self.session
        cfg = s.config
        d = cfg.as_dict()
        robot = d['robot']
        if not robot['enabled']:
            raise RuntimeError('robot.enabled is false: nothing to dispatch (config/env/robot.yaml turns it on)')

        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.simulation_manager.impl.isaac_events import IsaacEvents
        from isaacsim.robot.policy.examples import RobotPolicyRunner, get_spot_spec

        from portal_core.robot.mission import plan_mission
        from sim.scene_builder.robot import capture as robot_capture
        from sim.scene_builder.robot import payload
        from sim.scene_builder.robot.mission_driver import MissionDriver

        # Build the physics here, not when the scene was built. A PhysicsScene on the stage makes PhysX
        # step 8 substeps inside every app.update(), which shifted the render-latency probe off the
        # integer-update grid and failed every live pass (measured 2026-12-18). The robot's model has
        # been on the stage all along so the instruments could see it; only the physics waits for this.
        from sim.scene_builder.environment import room_unified
        from sim.scene_builder.robot import physics_stage

        ctx = s.ctx_for_robot()
        physics_dt = physics_stage.build_physics_scene(s.stage, ctx)
        collider_faces = room_unified.add_collision_apis(s.stage, ctx)
        rp = robot['physics']
        substeps = rp['substeps_per_update']
        logger.info('[live] mission: physics %.0f Hz (%d substeps), room colliders %d meshes / %d faces',
                    1 / physics_dt, substeps, len(collider_faces), sum(collider_faces.values()))

        # The route, from the same occupancy map the physics collides with. Without it the robot walks
        # straight at each waypoint and into the track bed (measured 2026-12-18).
        grid = None
        if robot['mission']['route_planning']:
            from pxr import Usd

            from sim.scene_builder.robot import occupancy
            room = Usd.Stage.Open(str(cfg.resources.repo / d['lab_room']['room_unified']['source']))
            grid = occupancy.planning_grid(room, ctx)
        plan = plan_mission(cfg.robot, grid=grid)

        # The policy runner authors the robot itself; the dock pose must go to its CONSTRUCTOR, because
        # restart_from_default_state() restores the spawn-time default and discards a later set_world_poses
        # (measured 2026-12-17). Spawn above the floor with the legs hanging, as its own env config does.
        dock = robot['dock']
        half_yaw = math.radians(dock['yaw_deg']) / 2.0
        dx, dy, dz = dock['position_xyz_m']
        self.runner = RobotPolicyRunner(get_spot_spec(), prim_path=s.cap.paths.robot,
                                        position=[dx, dy, dz + dock['spawn_height_m']],
                                        orientation=[math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)])
        self.runner.spawn()
        SimulationManager.set_physics_dt(physics_dt)

        self.payload_info = payload.add_payload(s.stage, ctx)
        if self.payload_info:
            self.capture = robot_capture.PayloadCapture(ctx)
            if d['sensors']['thermal'] and robot['ptz']['thermal']:
                from synth.thermal import ThermalSynthesizer
                self.synthesizer = ThermalSynthesizer(
                    temperatures=d['temperatures'], scene_paths=d['scene']['paths'],
                    thermal=d['sensors']['thermal'], seed=d['runtime']['seed'], stream='ptz_thermal',
                    defects=d['capture']['pass']['defects'])

        self.driver = MissionDriver(runner=self.runner, plan=plan, physics_dt=physics_dt, substeps=substeps)
        # The policy must advance once per physics tick, from the physics callback: driving it from the
        # session loop desynchronises its controller clock from PhysX and the robot does not walk
        # (measured 2026-12-17).
        self.callback_id = SimulationManager.register_callback(self.driver.on_physics_step,
                                                               IsaacEvents.POST_PHYSICS_STEP)
        self.driver.start()
        transits = sum(1 for p in plan.phases if p.kind.value == 'transit')
        logger.info('[live] mission dispatched: %d phases, %d route corners, save=%s',
                    len(plan.phases), transits, self.save)
        return dict(phases=len(plan.phases), route_corners=transits, save=self.save,
                    waypoints=[w.id for w in cfg.robot.waypoints],
                    physics_hz=round(1 / physics_dt), room_collider_faces=sum(collider_faces.values()))

    # ---------------------------------------------------------------- per update
    def step(self) -> bool:
        """One timeline update of the mission. Returns False when it is over.

        Physics runs inside the session's own app.update(); this reads the pose out of it afterwards,
        advances the state machine and takes a photograph when one is due.
        """
        if self.driver is None:
            return False
        self.updates += 1
        if self.driver.failure is not None:
            self.failure = self.driver.failure
            logger.error('[live] mission: policy failed: %s', self.failure)
            return False

        sim_t = self.updates / self.session.plan.updates_hz
        self.driver.observe(sim_t)
        position, yaw = self.driver.pose()
        # Read from the robot's own articulation, as a real one would report from odometry -- never truth.
        # Stamped on the acquisition clock (timeline minus the capture's epoch origin), NOT on sim_t: the
        # LiDAR's ray times are rebased to that origin, and the two zeros differ by up to a scan period.
        self.pose_track.append((self._acq_t(), float(position[0]), float(position[1]), float(position[2]),
                                float(yaw)))

        # The payload follows the robot every update, not only at a capture: a camera that snaps into
        # place only when photographing gives correct stills and a useless sequence, and in the viewer it
        # looks detached from the robot. Aiming writes three Xform ops; only the render is expensive.
        if self.payload_info:
            from sim.scene_builder.robot import payload
            phase = self.driver.state.phase
            ptz = phase.ptz if (phase is not None and phase.waypoint_id) else (0.0, 0.0, 1.0)
            payload.aim(self.session.stage, self.session.ctx_for_robot(), body_xyz=position,
                        body_yaw_deg=yaw, pan_deg=ptz[0], tilt_deg=ptz[1], zoom=ptz[2])

        taken = self.driver.take_capture()
        if taken is not None and self.capture is not None:
            self._photograph(taken, position, yaw)

        if self.driver.finished:
            return False
        if time.time() - self.started_wall > self.session.config.robot.mission.mission_timeout_s:
            self.failure = 'mission timeout'
            logger.warning('[live] mission: timed out after %.0f s wall', time.time() - self.started_wall)
            return False
        return True

    def _photograph(self, taken, position, yaw) -> None:
        from portal_core.robot.aiming import compensated_pan
        from sim.scene_builder.robot import payload

        s = self.session
        # Turn the gimbal by the heading the gait failed to hold. Measured over nine runs the yaw error
        # ran 12.4 to 26.8 degrees against a 17.2 degree half-field at 2x zoom, so without this both
        # frames miss the cart entirely.
        pan, note = compensated_pan(configured_pan_deg=taken.ptz[0],
                                    commanded_yaw_deg=taken.commanded_yaw_deg, achieved_yaw_deg=yaw,
                                    limit_deg=s.config.robot.mission.arrive_yaw_tolerance_deg)
        aimed = payload.aim(s.stage, s.ctx_for_robot(), body_xyz=position, body_yaw_deg=yaw,
                            pan_deg=pan, tilt_deg=taken.ptz[1], zoom=taken.ptz[2])
        aimed['aim'] = note
        self.capture.settle(s.app)
        out_dir = self._capture_dir(taken.waypoint_id)
        try:
            shots = self.capture.read(out_dir=out_dir, waypoint_id=taken.waypoint_id, pose=aimed,
                                      synthesizer=self.synthesizer, seq=len(self.captures),
                                      write=self.save)
        except Exception as exc:  # noqa: BLE001 - a failed photograph must not end the session
            logger.exception('[live] mission: capturing %s failed', taken.waypoint_id)
            self.captures[taken.waypoint_id] = dict(error=f'{type(exc).__name__}: {exc}')
            return
        self.captures[taken.waypoint_id] = shots
        self._publish_frames(taken.waypoint_id, shots)
        logger.info('[live] mission: %s photographed (yaw error %+.1f deg, gimbal pan %+.1f)',
                    taken.waypoint_id, note['yaw_error_deg'], pan)

    def _capture_dir(self, waypoint_id: str) -> Path:
        """Where full-resolution frames go. Only written when the dispatch asked to be saved."""
        s = self.session
        root = s.config.resources.output / (s.pass_id or 'mission') / 'robot'
        return s.config.resources.writable(root / waypoint_id)

    def _publish_frames(self, waypoint_id: str, shots: dict) -> None:
        """Send each frame to the viewer as a reduced JPEG; the full-resolution PNG stays on disk.

        4K per frame is far more than a browser panel needs, and the user asked for the thumbnail/disk
        split explicitly (2026-12-18).
        """
        publisher = self.session.publisher
        if publisher is None:
            return
        from sim.liveview.frame_encoder import encode_jpeg_preview

        for key in ('rgb', 'thermal'):
            shot = shots.get(key) or {}
            image = shot.pop('_image', None)
            if image is None:
                continue
            try:
                jpeg, width, height = encode_jpeg_preview(image, self.session.jpeg_quality,
                                                          self.session.robot_preview_width)
            except Exception:  # noqa: BLE001 - a preview is display only
                logger.exception('[live] mission: encoding the %s preview of %s failed', key, waypoint_id)
                continue
            publisher.publish_frame(dict(stream=f'ptz_{key}', instrument=False, robot=True,
                                         waypoint_id=waypoint_id, pass_id=self.session.pass_id,
                                         epoch=self.session.epoch, generation=self.session.generation,
                                         width=width, height=height, saved=self.save,
                                         resolution=shot.get('resolution'),
                                         hfov_deg=shot.get('hfov_deg'),
                                         rendered_wall=time.time()), jpeg)

    def _acq_t(self) -> float:
        """Now on the acquisition clock: timeline seconds minus the capture epoch's origin, the same base
        the LiDAR's per-return times carry after rebase_scan."""
        return float(self.session.timeline.get_current_time()) - self.session.cap.origin_ns * 1e-9

    def body_pose_now(self) -> np.ndarray:
        """World-from-body as the robot stands right now, (4, 4). The frame the LiDAR collects its
        triangles in: the pose at collection time is divided out, so a cast only has to say where the
        body is since. Read from the driver, so it holds whether the robot is docked or mid-stride."""
        if self.driver is None:
            return self.collection_pose
        position, yaw = self.driver.pose()
        self.collection_pose = world_from_body(position[0], position[1], position[2],
                                                np.radians(float(yaw)))[0]
        return self.collection_pose

    def body_pose_at(self, times: np.ndarray) -> np.ndarray:
        """World-from-body transforms at the given ray times, (N, 4, 4), for the LiDAR re-cast.

        Linear in position and angle between the per-update samples: an update is 1/60 s and the gait
        moves centimetres in that time, so interpolating is closer to the truth than holding the last
        sample. Before the first sample, or after the last, the nearest one is held -- the robot was
        standing at its dock, or has stopped.

        Row-vector convention, as USD writes transforms and as `rays_into_body` expects.
        """
        n = len(times)
        if not self.pose_track:
            # Nothing sampled yet: the robot is standing where the LiDAR collected its triangles, so the
            # pose is that one. Identity would be a claim that it stands at the world origin.
            return np.tile(self.collection_pose, (n, 1, 1))
        track = np.asarray(self.pose_track, float)
        ts = track[:, 0]
        # Unwrap the heading before interpolating: 179 deg to -179 deg is a 2 degree turn, not 358.
        return world_from_body(np.interp(times, ts, track[:, 1]), np.interp(times, ts, track[:, 2]),
                                np.interp(times, ts, track[:, 3]),
                                np.interp(times, ts, np.unwrap(np.radians(track[:, 4]))))

    # ---------------------------------------------------------------- reporting and teardown
    def status(self) -> dict:
        """The `mission` section of the session status, for the viewer's robot page."""
        if self.driver is None:
            return dict(active=False)
        state = self.driver.state
        phase = state.phase
        try:
            position, yaw = self.driver.pose()
        except Exception:  # noqa: BLE001 - status must never break the loop
            position, yaw = (0.0, 0.0, 0.0), 0.0
        return dict(active=True, phase=state.kind.value,
                    waypoint=phase.waypoint_id if phase is not None else None,
                    position_xyz_m=[round(float(v), 4) for v in position], yaw_deg=round(float(yaw), 2),
                    outcomes=dict(state.outcomes), finished=bool(state.finished), failure=self.failure,
                    captures={k: {kk: vv for kk, vv in v.items() if kk != 'pose'}
                              for k, v in self.captures.items()},
                    saved=self.save)

    def close(self) -> dict:
        """Stop the robot and release what the dispatch created. Returns a summary for the ack."""
        from isaacsim.core.simulation_manager import SimulationManager

        summary = self.status()
        if getattr(self, 'callback_id', None) is not None:
            try:
                SimulationManager.deregister_callback(self.callback_id)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: deregistering the physics callback failed')
            self.callback_id = None
        if self.capture is not None:
            try:
                self.capture.close()
            except Exception:  # noqa: BLE001
                logger.exception('[live] mission: closing the payload capture failed')
            self.capture = None
        if self.runner is not None:
            try:
                self.runner.close()
            except Exception:  # noqa: BLE001
                logger.exception('[live] mission: closing the policy runner failed')
            self.runner = None
        self.driver = None
        return summary
