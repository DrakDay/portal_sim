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
would sit: the inspection orchestrator (backend/inspection_host.py) issues this command, with the waypoints
the decision seat chose, once the gantry window is sealed; the interface's button is the operator's answer.
"""
from __future__ import annotations

import json
import logging
import time
from pathlib import Path

import numpy as np

from portal_core.config.video import resolve_video_mapping
from portal_core.inspection import inspection_id_for
from sim import runtime as sim_runtime
from sim.liveview.payload_view import PayloadLiveView
from sim.liveview.physics_lifecycle import MissionPhysicsScope
from sim.liveview.pose_track import PoseTrack, world_from_body
from sim.liveview.robot_runners import spawn_runner

logger = logging.getLogger(__name__)

__all__ = ['MissionPhase', 'STATUS_KEYS', 'world_from_body']

# What the viewer is told about the robot, published inside the session's status.
STATUS_KEYS = ('active', 'phase', 'waypoint', 'position_xyz_m', 'yaw_deg', 'outcomes', 'captures',
               'finished', 'failure', 'physics', 'saved')


class MissionPhase:
    """One dispatch of the robot: build the route, drive the gait, photograph, report.

    Created per dispatch and discarded when it ends, so a second dispatch starts from a clean state
    machine rather than inheriting the last one's outcomes.
    """

    def __init__(self, session, *, save: bool, waypoints: list[str] | None = None):
        self.session = session
        self.save = save
        self.waypoints = waypoints          # the decision seat's selection, in order; None = every waypoint
        self.driver = None
        self.runner = None
        self.payload_info: dict = {}
        self.capture = None
        self.synthesizer = None
        self.captures: dict[str, dict] = {}
        self.failure: str | None = None
        # Where the robot was at each ray's own time (sim/liveview/pose_track.py). A scan's rays are
        # emitted across a scan period and the robot keeps walking through it, so one pose per scan would
        # smear its returns along the path it walked.
        self.pose_track = PoseTrack()
        self.started_wall = time.time()
        self.updates = 0
        # What start() changed in the session's physics (colliders, the robot's release), so close() --
        # also on a failed dispatch -- can take exactly that back.
        self.physics = MissionPhysicsScope(session)
        self.callback_id = None
        self.configured_substeps = 0
        self.live_view = None           # what the payload sees on the way, for the viewer
        self.video_every = 1            # updates between payload video frames; set by _start_payload_video

    # ---------------------------------------------------------------- setup
    def start(self) -> dict:
        """Spawn the robot, plan the route and begin. Returns what the ack reports.

        Rolls back on failure. Everything this authors -- the room colliders, the robot's release, the
        payload cameras -- has to come back off the stage if the dispatch does not complete, because the
        session goes on serving passes after it.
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
        from portal_core.robot.mission import select_waypoints
        # Checked before anything is authored: an unknown waypoint is refused, not walked as a shorter route.
        robot_cfg = select_waypoints(cfg.robot, self.waypoints)

        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.simulation_manager.impl.isaac_events import IsaacEvents
        from portal_core.robot.mission import plan_mission
        from sim.scene_builder.robot import capture as robot_capture
        from sim.scene_builder.robot import payload
        from sim.scene_builder.robot.mission_driver import MissionDriver

        # The room colliders and the robot's release, on the session's one PhysicsScene, as one scope
        # that knows how to undo itself (sim/liveview/physics_lifecycle.py). The scene itself, and with it
        # the physics rate, was authored before the first play() and is not touched here.
        ctx = s.ctx_for_robot()
        substeps = robot['physics']['substeps_per_update']
        self.physics.enter()
        physics_dt = s.physics_dt
        self.configured_substeps = substeps

        # The route, from the same occupancy map the physics collides with. Without it the robot walks
        # straight at each waypoint and into the track bed (measured 2026-12-18).
        grid = None
        if robot['mission']['route_planning']:
            from pxr import Usd

            from sim.scene_builder.robot import occupancy
            room = Usd.Stage.Open(str(cfg.resources.repo / d['lab_room']['room_unified']['source']))
            grid = occupancy.planning_grid(room, ctx)
        plan = plan_mission(robot_cfg, grid=grid)

        # The policy runner authors the robot itself. Which runner, and the spawn-pose rule it has to
        # obey, live in sim/liveview/robot_runners.py -- this phase does not name a vendor.
        self.runner = spawn_runner(robot['asset'], prim_path=s.cap.paths.robot, dock=robot['dock'])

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
            self.capture = robot_capture.PayloadCapture(ctx, updates_hz=s.plan.updates_hz,
                                                        video_rate_hz=rate if self.save else 0.0)
            view_synthesizer = None
            if ptz['thermal']:
                from synth.thermal import ThermalSynthesizer
                # The payload's OWN thermal block: its NETD, its PSF, its kelvin_per_lsb and its 640x512
                # frame. It used to be given the portal FLIR heads' block (2026-12-19).
                # fps explicitly: the payload has no acquisition rate of its own -- it is sampled on the
                # mission's video grid, and that rate is what the bolometer time constant integrates over.
                model = dict(
                    temperatures=d['temperatures'], scene_paths=d['scene']['paths'],
                    thermal=ptz['thermal'], seed=d['runtime']['seed'], stream='ptz_thermal',
                    defects=d['capture']['pass']['defects'],
                    fps=rate or self.session.plan.updates_hz)
                self.synthesizer, view_synthesizer = ThermalSynthesizer(**model), ThermalSynthesizer(**model)
            self._start_payload_video(d)
            self.live_view = PayloadLiveView(s, self.capture, view_synthesizer, ptz['preview'])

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
                    physics_hz=round(1 / physics_dt),
                    room_collider_faces=sum(self.physics.collider_faces.values()))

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
        # Stamped on the acquisition clock (simulation time minus the capture's epoch origin), NOT on sim_t:
        # the LiDAR's ray times are rebased to that origin, and the two zeros differ by up to a scan period.
        self.pose_track.append(self._acq_t(), position, yaw)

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
            if self.live_view is not None:
                self.live_view.step()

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
        out_dir, root = self._stills_dir(taken.waypoint_id)
        try:
            shots = self.capture.read(out_dir=out_dir, waypoint_id=taken.waypoint_id, pose=aimed,
                                      synthesizer=self.synthesizer, seq=len(self.captures))
            self._describe_stills(out_dir, root, taken.waypoint_id, shots)
        except Exception as exc:  # noqa: BLE001 - a failed photograph must not end the session
            logger.exception('[live] mission: capturing %s failed', taken.waypoint_id)
            self.captures[taken.waypoint_id] = dict(error=f'{type(exc).__name__}: {exc}')
            return
        self.captures[taken.waypoint_id] = shots
        self._publish_frames(taken.waypoint_id, shots)
        logger.info('[live] mission: %s photographed (yaw error %+.1f deg, gimbal pan %+.1f)',
                    taken.waypoint_id, note['yaw_error_deg'], pan)

    def _stills_dir(self, waypoint_id: str) -> tuple[Path, Path]:
        """(directory for a waypoint's photographs, the root their recorded paths are relative to).

        [USER 2026-12-22] The photographs are always kept, a few MB against 3 GB for a pass: without them a
        dispatch nobody saved leaves nothing to look at. Saved, they go with the pass; otherwise beside the
        inspection's report.
        """
        s, res = self.session, self.session.config.resources
        if self.save:
            return self._capture_dir(waypoint_id), res.output
        folder = res.runs / s.config.inspection.output_dir / inspection_id_for(s.pass_id or 'mission') / 'images'
        return res.writable(folder), res.runs

    @staticmethod
    def _describe_stills(out_dir: Path, root: Path, waypoint_id: str, shots: dict) -> None:
        """Record where each photograph is, and beside them what they show: the pose, the optics, the scale.

        The radiometric thermal PNG looks black in an ordinary viewer, so an 8-bit rendering goes with it.
        """
        from PIL import Image

        if not shots:
            return
        for shot in shots.values():
            if 'file' in shot:
                shot['path'] = (out_dir / shot['file']).relative_to(root).as_posix()
        if 'file' in shots.get('thermal', {}):
            Image.fromarray(shots['thermal']['_image']).save(out_dir / f'{waypoint_id}_thermal_view.png')
        described = {k: {kk: vv for kk, vv in v.items() if kk != '_image'} for k, v in shots.items()}
        (out_dir / f'{waypoint_id}.json').write_text(json.dumps(
            described, indent=1, default=lambda v: v.tolist() if hasattr(v, 'tolist') else str(v)), encoding='utf-8')

    def _capture_dir(self, name: str) -> Path:
        """A directory under this dispatch's robot/ folder: a waypoint's stills, or 'video'.

        Everything a dispatch writes lands under runs/<pass_id>/robot/, beside mission.json, so one
        demonstration is one directory. Only written when the dispatch asked to be saved; see _stills_dir.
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
                                         width=width, height=height, saved='file' in shot,
                                         resolution=shot.get('resolution'),
                                         hfov_deg=shot.get('hfov_deg'),
                                         rendered_wall=time.time()), jpeg)

    def _acq_t(self) -> float:
        """Now on the acquisition clock: simulation seconds minus the capture epoch's origin, the same base
        the LiDAR's per-return times carry after rebase_scan."""
        return sim_runtime.sim_now() - self.session.cap.origin_ns * 1e-9

    def body_pose_now(self) -> np.ndarray:
        """World-from-body as the robot stands right now, (4, 4). The frame the LiDAR collects its
        triangles in: the pose at collection time is divided out, so a cast only has to say where the
        body is since. Read from the driver, so it holds whether the robot is docked or mid-stride."""
        if self.driver is None:
            return self.pose_track.collection_pose
        position, yaw = self.driver.pose()
        return self.pose_track.set_collection_pose(position, yaw)

    def body_pose_at(self, times: np.ndarray) -> np.ndarray:
        """World-from-body transforms at the given ray times, (N, 4, 4), for the LiDAR re-cast."""
        return self.pose_track.pose_at(times)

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
        carries no alert -- the gateway's inspection report holds the findings behind it
        (runs/inspections/<id>/). Claiming an alert here would invent evidence the simulator never saw.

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

    def _remove_payload(self) -> None:
        """Take the payload cameras back off the stage, so the next dispatch starts from nothing.

        close() used to leave them. A dispatch that threw after add_payload therefore left
        /World/RobotPayload/ptz_rgb carrying the translate/rotateZ/rotateY ops payload.aim() writes, and
        the next add_camera reused the first of them -- a translate -- to store a matrix:

            Type mismatch for </World/RobotPayload/ptz_rgb.xformOp:translate>: expected 'GfVec3d'

        Every later dispatch of that process was then rejected, with an error naming a prim rather than
        the fault that started it (measured 2026-12-20, pass_20261220_131008: the robot never left the
        dock). add_camera no longer reuses an op it cannot write, and this removes the prims as well, so
        neither half of that failure can come back.
        """
        if not self.payload_info:
            return
        try:
            from sim.scene_builder.robot.payload import payload_root
            root = payload_root(self.session.ctx_for_robot())
            if self.session.stage.GetPrimAtPath(root):
                self.session.stage.RemovePrim(root)
        except Exception:  # noqa: BLE001 - teardown must not end the session
            logger.exception('[live] mission: removing the payload cameras failed')
        self.payload_info = {}

    def close(self) -> dict:
        """Stop the robot and release what the dispatch created. Returns a summary for the ack.

        Strips the room colliders and holds the robot at the dock again as well (MissionPhysicsScope.exit),
        which leaves the session's physics exactly as a pass needs it. Safe to call on a half-built
        dispatch: each step is guarded by the flag start() set when it did that piece.
        """
        summary = self.status()
        if getattr(self, 'callback_id', None) is not None:
            try:
                from isaacsim.core.simulation_manager import SimulationManager
                SimulationManager.deregister_callback(self.callback_id)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: deregistering the physics callback failed')
            self.callback_id = None
        if self.live_view is not None:
            self.live_view.close()
            self.live_view = None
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
        self._remove_payload()
        # Last, and after the runner is gone: the re-parse takes the articulation's views with it.
        self.physics.exit()
        return summary
