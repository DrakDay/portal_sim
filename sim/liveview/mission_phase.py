"""The inspection robot's mission as a phase of the live session. Needs Isaac Sim.

R5's remaining item, done 2026-12-18. Until now the mission could only be driven by
`wip/explore/run_mission.py`, a separate process whose images went straight to disk: the viewer never saw
the robot, and nothing could dispatch it from the interface.

Why a phase of the live session rather than an acquisition epoch of its own. A pass is nine instruments
recording continuously against a plan window; a mission is a gait walking a route and taking two
photographs, with no plan, no window and no instruments. Bending the pass abstraction around it would
have bought nothing. Sharing the session instead keeps the one thing that matters -- one timeline, one
stage, one physics scene -- so the robot walks through the same room the cart was just photographed in.

The simulator never dispatches on its own alert, and that is the design rather than a shortcut: it sends
its alerts out, and whoever acts on them decides whether to send the robot (the user's architecture,
2026-12-18). A simulator that dispatched on its own alert would be deciding something that is not its to
decide. The decision is taken in the gateway, which is where fusion runs and where an operator's AI agent
would sit: `backend/app.py` `_maybe_dispatch_robot` issues this command on an alerting pass when
`robot.mission.trigger` is `on_alert`, and the interface's button issues exactly the same command by hand.
"""
from __future__ import annotations

import logging
import math
import time
from pathlib import Path

import numpy as np

from portal_core.config.video import resolve_video_mapping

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
               'finished', 'failure', 'physics', 'saved')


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
        # What start() authored on the stage, so a failed dispatch can take it back off. A PhysicsScene
        # left behind fails every later pass of this process (measured 2026-12-18); see close().
        self.physics_built = False
        self.room_colliders_built = False
        self.callback_id = None
        self.configured_substeps = 0
        self.video_every = 1            # updates between payload video frames; set by _start_payload_video

    # ---------------------------------------------------------------- setup
    def start(self) -> dict:
        """Spawn the robot, plan the route and begin. Returns what the ack reports.

        Rolls back on failure. Everything this authors -- the PhysicsScene above all -- has to come back
        off the stage if the dispatch does not complete, because the session goes on serving passes after
        it (measured 2026-12-18: one dispatch that failed after the physics existed cost that process
        every pass it ran afterwards).
        """
        try:
            return self._start()
        except Exception:
            logger.exception('[live] mission: dispatch failed; rolling back what it built')
            self.close()
            raise

    def _start(self) -> dict:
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
        self.physics_built = True
        collider_faces = room_unified.add_collision_apis(s.stage, ctx)
        self.room_colliders_built = True
        # Re-enable the original articulated asset only after its floor exists, before PhysX parses it.
        s.docked_robot.release()
        rp = robot['physics']
        substeps = rp['substeps_per_update']

        # Hand the new PhysicsScene to the physics engine and build the simulation view the
        # articulation needs. This is the crux of the whole dispatch path, measured 2026-12-18:
        #
        #  * `SimulationManager.set_physics_dt` is refused outright, because PhysX counts a PAUSED
        #    timeline as running/playing ("The physics dt cannot be set while the simulation is
        #    running/playing") and a dispatch happens after or during a pass, never from a stopped
        #    timeline. `setup_simulation(dt=...)` sets the dt on each physics scene OBJECT instead,
        #    which the running timeline does not refuse.
        #  * Playing the timeline is NOT what creates the physics tensor views: `initialize_physics`
        #    is, and the timeline only calls it while `_warmup_needed` is set. This session played at
        #    the pass's start, when no PhysicsScene existed, so the warm-up was spent on nothing and
        #    the articulation came up with "Instance's physics tensor entity is not valid" however many
        #    passes had run. `invalidate_physics()` re-arms the warm-up and `initialize_physics()` then
        #    loads physics from USD and creates the views -- the manual initialisation both methods'
        #    own documentation describes ("not intended to be called directly unless a manual
        #    initialization is desired/required"). This is what the working wip/explore/run_mission.py
        #    got for free by building its physics before the first play().
        SimulationManager.setup_simulation(dt=physics_dt, device=self.session.config.runtime.gpu_device)
        SimulationManager.invalidate_physics()     # re-arm the warm-up: the scene below is new
        SimulationManager.initialize_physics()     # load it from USD and create the simulation views
        logger.info('[live] mission: physics initialised, simulation view %s',
                    'created' if SimulationManager.get_physics_simulation_view() is not None else 'MISSING')
        self.configured_substeps = substeps
        logger.info('[live] mission: physics %.0f Hz (%d substeps per update, from USD '
                    'PhysxSceneAPI.timeStepsPerSecond), room colliders %d meshes / %d faces',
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

        self.payload_info = payload.add_payload(s.stage, ctx)
        if self.payload_info:
            # The payload renders at the video's sampling rate (RTX multi-tick), not every update: a 4K
            # head polled off the render grid returned empty buffers for most of a mission (2026-12-19,
            # 83 % of frames lost). Only when the video will actually record; a dispatch that saves
            # nothing keeps the every_update product, whose `read()` at a standstill is unaffected.
            ptz = d['sensors']['ptz']
            # The sampling grid is shared by both heads, so the faster configured channel sets the tick.
            rates = [float(ptz[ch]['video'].get('rate_hz') or 0.0) for ch in ('rgb', 'thermal')
                     if ptz[ch]['video']['enabled']]
            rate = max(rates) if rates else 0.0
            self.capture = robot_capture.PayloadCapture(ctx, video_rate_hz=rate if self.save else 0.0)
            if ptz['thermal']:
                from synth.thermal import ThermalSynthesizer
                # The payload's OWN thermal block: its NETD, its PSF, its kelvin_per_lsb and its 640x512
                # frame. It used to be given the portal FLIR heads' block (2026-12-19).
                # fps explicitly: the payload has no acquisition rate of its own -- it is sampled on the
                # mission's video grid, and that rate is what the bolometer time constant integrates over.
                self.synthesizer = ThermalSynthesizer(
                    temperatures=d['temperatures'], scene_paths=d['scene']['paths'],
                    thermal=ptz['thermal'], seed=d['runtime']['seed'], stream='ptz_thermal',
                    defects=d['capture']['pass']['defects'],
                    fps=rate or self.session.plan.updates_hz)
            self._start_payload_video(d)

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

    def _start_payload_video(self, d: dict) -> None:
        """Record the robot's own two cameras continuously for this dispatch (user's request, 2026-12-18).

        What the robot saw on the way, not only at the two waypoints: the same rule the portal cameras
        follow -- video is the main storage stream, and the 4K stills at a waypoint stay lossless because
        they are the trigger evidence. Only when the dispatch is being saved; an unsaved one has no
        directory to write into.
        """
        from sim.scene_builder.robot import payload

        if not self.save or self.capture is None:
            return
        ptz = d['sensors']['ptz']
        encoding = d['sensors']['video_encoding']
        # One resolved block per camera, each from ITS OWN configuration: the RGB head records 1920x1080
        # and the thermal head 640x512. Until 2026-12-19 both were handed `sensors.rgb.video`, so both
        # came out at the portal Baslers' 2x2 binned 1224x1024 and turning the portal RGB video off
        # turned the robot's off with it.
        channel_cfg = {
            payload.RGB: resolve_video_mapping(ptz['rgb']['video'], encoding,
                                               native_resolution=ptz['rgb']['resolution'],
                                               native_rate_hz=self.session.plan.updates_hz),
            payload.THERMAL: resolve_video_mapping(ptz['thermal']['video'], encoding,
                                                   native_resolution=ptz['thermal']['resolution'],
                                                   native_rate_hz=self.session.plan.updates_hz),
        }
        if not any(c['enabled'] for c in channel_cfg.values()):
            return
        thermal_cfg = None
        if self.synthesizer is not None:
            # The payload's own preview palette and range, not the portal heads': this is a different
            # camera looking at the cart from the side, and its range is set in config/sensors/ptz.yaml.
            pv = ptz['thermal']['preview']
            thermal_cfg = dict(range_c=list(pv['range_c']),
                               palette_stops=ptz['thermal']['palettes'][pv['palette']],
                               palette=pv['palette'])
            self.capture.video_synth = self.synthesizer
        # Sample at the configured rate, not every update: reading the RGB head's annotator 60 times a
        # second costs more than the encode does. Both channels are configured at the same rate, and the
        # sampling grid is one loop, so the faster of the two sets it.
        rate = max(float(c['rate_hz']) for c in channel_cfg.values() if c['enabled'])
        self.video_every = max(1, round(self.session.plan.updates_hz / rate))
        try:
            started = self.capture.start_video(self._capture_dir('video'), channel_cfg, thermal_cfg)
        except Exception:  # noqa: BLE001 - a dispatch must not fail because a video could not open
            logger.exception('[live] mission: starting the payload video failed; stills are unaffected')
            return
        # Printed, not logged: this module's logger does not reach the simulator's log file, which is
        # what made the missing thermal video undiagnosable on 2026-12-18.
        print(f'[live] mission: payload video {sorted(started) or "nothing"} '
              f'at {self.session.plan.updates_hz / self.video_every:.1f} Hz '
              f'(cameras {sorted(self.capture.channels)}, '
              f'thermal {"on" if thermal_cfg else "off"})', flush=True)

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
            # The payload's own video follows the robot, so it records where the cameras are now --
            # after the aim above, before the renderer moves on.
            if self.capture is not None and self.updates % self.video_every == 0:
                self.capture.record_video_frame(dict(seq=self.capture.video_frames, sim_t=self._acq_t(),
                                                     rendered_wall=time.time()))

        taken = self.driver.take_capture()
        if taken is not None and self.capture is not None:
            self._photograph(taken, position, yaw)

        if self.driver.finished:
            return False
        # WALL-clock ceiling, so a stuck robot cannot hold the session; the state machine enforces
        # mission_timeout_s on the SIMULATION clock. Two clocks, two budgets: a live pass renders nine
        # instruments while the gait runs, so one simulated second costs several wall seconds, and
        # applying the simulated budget to wall time ended a mission mid-route (measured 2026-12-18:
        # wp_1 captured, wp_2 still ahead, 'mission timeout' at 300 s wall).
        wall = time.time() - self.started_wall
        if wall > self.session.config.robot.mission.mission_wall_timeout_s:
            self.failure = 'mission wall-clock timeout'
            logger.warning('[live] mission: timed out after %.0f s wall (budget %.0f s)', wall,
                           self.session.config.robot.mission.mission_wall_timeout_s)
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

    def _capture_dir(self, name: str) -> Path:
        """A directory under this dispatch's robot/ folder: a waypoint's stills, or 'video'.

        Everything a dispatch writes lands under runs/<pass_id>/robot/, beside mission.json, so one
        demonstration is one directory. Only written when the dispatch asked to be saved.
        """
        s = self.session
        root = s.config.resources.output / (s.pass_id or 'mission') / 'robot'
        return s.config.resources.writable(root / name)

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
                # The payload's own preview settings (config/sensors/ptz.yaml), not the presentation
                # camera's: this is a camera on the robot, and how wide its preview is sent is a property
                # of that camera. Bridged through presentation.live.robot_preview_width until 2026-12-19.
                preview = self.session.cfg['sensors']['ptz']['preview']
                jpeg, width, height = encode_jpeg_preview(image, int(preview['jpeg_quality']),
                                                          int(preview['width']))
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
                    physics=self.physics_rate(),
                    captures={k: {kk: vv for kk, vv in v.items() if kk != 'pose'}
                              for k, v in self.captures.items()},
                    saved=self.save)

    def physics_rate(self) -> dict:
        """PhysX steps actually taken per timeline update, against the configured substeps.

        The evidence that the rate reached PhysX. The dt is NOT set through SimulationManager (a paused
        timeline refuses it); it comes from USD, so whether PhysX honoured it has to be measured rather
        than assumed. steps_per_update well below the configured substeps means it did not.
        """
        steps = getattr(self.driver, 'steps', 0) if self.driver is not None else 0
        return dict(substeps_configured=self.configured_substeps, physics_steps=int(steps),
                    updates=self.updates,
                    steps_per_update=round(steps / self.updates, 3) if self.updates else None)

    def _write_mission_record(self) -> Path | None:
        """Write runs/<pass_id>/robot/mission.json. Returns the path, or None when there is nothing to write.

        [USER 2026-12-20] `portal_core.robot.trigger.write_mission` existed, was tested and was promised by
        the comments here and in session.py, but nothing ever called it: pass_20261219_182725 finished with
        waypoint stills, a PTZ video and no record of the mission that took them. The record is what ties
        the images to the plan, the commanded-versus-achieved poses and the outcomes, so a saved dispatch
        that does not write it has lost its only machine-readable account of itself.

        `trigger.dispatched` is True because reaching close() means the robot went out. `configured` is the
        configured policy, and `alert` is None: a live dispatch arrives as the `mission` command, which
        carries no alert -- the gateway holds the alert that pressed the button (backend/app.py
        _maybe_dispatch_robot). Claiming an alert here would invent evidence the simulator never saw.

        Never raises: a missing record must not cost the session its teardown.
        """
        if not self.save or self.driver is None:
            return None                  # an unsaved dispatch has no directory to write into
        try:
            from portal_core.robot.trigger import mission_record, write_mission

            state = self.driver.state
            mission = dict(state.as_dict(), physics=self.physics_rate())
            record = mission_record(mission, pass_id=self.session.pass_id or 'mission', alert=None,
                                    trigger=str(state.plan.trigger), dispatched=True,
                                    reason='dispatched by the mission command')
            run_dir = self.session.config.resources.output / (self.session.pass_id or 'mission')
            path = write_mission(self.session.config.resources.writable(run_dir), record)
            print(f'[live] mission: record written to {path}', flush=True)
            return path
        except Exception:  # noqa: BLE001 - teardown must not end the session
            logger.exception('[live] mission: writing the mission record failed')
            return None

    def close(self) -> dict:
        """Stop the robot and release what the dispatch created. Returns a summary for the ack.

        Takes the PhysicsScene and the room colliders back off the stage as well. Leaving the scene on
        makes PhysX step substeps inside every app.update(), which shifts the render-latency probe off
        the integer-update grid and fails every pass the process runs afterwards (measured 2026-12-18:
        four probe failures and zero scans kept, in the one process whose dispatch got as far as
        building the physics). Safe to call on a half-built dispatch: each step is guarded by the flag
        start() set when it authored that piece.
        """
        summary = self.status()
        if getattr(self, 'callback_id', None) is not None:
            try:
                from isaacsim.core.simulation_manager import SimulationManager
                SimulationManager.deregister_callback(self.callback_id)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: deregistering the physics callback failed')
            self.callback_id = None
        if self.capture is not None:
            try:
                # Finish the videos first and keep what they recorded: close() destroys the render
                # products, after which there is nothing left to report.
                videos = self.capture.close_video()
                drops = self.capture.video_diagnostics()
                if videos:
                    summary['payload_video'] = videos
                    summary['payload_video_delivery'] = drops
                    logger.info('[live] mission: payload video %s', ', '.join(
                        f'{k} {v.get("frames", 0)} frames' for k, v in sorted(videos.items())))
                    # Printed, not only logged: this module's logger does not reach the simulator's log
                    # file, which is what kept the 2026-12-19 frame loss invisible. A video shorter than
                    # its mission must say so where the operator is already looking.
                    for which, c in sorted(drops.items()):
                        lost = c['attempted'] - c['recorded']
                        print(f'[live] mission: {which} video {c["recorded"]}/{c["attempted"]} frames'
                              f' (tick {c["tick_rate_hz"]:g} Hz)'
                              + (f' -- LOST {lost}: empty_buffer {c["empty_buffer"]}, '
                                 f'not_renderable {c["not_renderable"]}, rejected {c["rejected"]}'
                                 if lost else ''), flush=True)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: closing the payload video failed')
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
        written = self._write_mission_record()
        if written is not None:
            summary['mission_record'] = str(written)
        self.driver = None
        # Last, and after the runner is gone: the articulation's views reference the scene.
        if self.room_colliders_built:
            try:
                from sim.scene_builder.environment import room_unified
                stripped = room_unified.remove_collision_apis(self.session.stage,
                                                              self.session.ctx_for_robot())
                logger.info('[live] mission: room colliders stripped from %d meshes', stripped)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: stripping the room colliders failed')
            self.room_colliders_built = False
        if self.physics_built:
            try:
                from sim.scene_builder.robot import physics_stage
                removed = physics_stage.remove_physics_scene(self.session.stage,
                                                             self.session.ctx_for_robot())
                logger.info('[live] mission: PhysicsScene removed from the stage (%s)',
                            'was there' if removed else 'was not there')
                summary['physics_scene_removed'] = bool(removed)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: removing the PhysicsScene failed; '
                                 'later passes in this process will fail their render-latency probe')
                summary['physics_scene_removed'] = False
            self.physics_built = False
        self.session.docked_robot.hold()
        return summary
