"""Live simulation session (V1 live viewer): one Isaac Sim process, one stage, browser-controlled passes.

Needs a running SimulationApp: import only after sim.runtime.start_app() (sim/live.py does).

Everything a standalone capture does still happens per pass (same CaptureSession stage setup, sensors, return
processing and runs/<pass_id>/ output); in addition the session
  * renders the presentation camera (config/ui/presentation.yaml; never an instrument) every k timeline updates,
    JPEG-encodes it in a worker thread (bounded queue, oldest dropped) and publishes it on the live channel,
  * publishes status (state, epoch, sim time, measured real-time factor) at viewer.status_hz,
  * takes control commands (portal_core.live.control) between updates and acknowledges each one only after the state
    changed: start, pause, resume, reset, speed (requested sim rate cap), view (presentation preset), shutdown.

Passes are acquisition epochs on one continuous timeline (sim/acquisition/plan.py epoch_origin_ns): the timeline is paused,
never stopped or rewound, between passes. Reset ends the current pass (the data acquired so far is written, marked
end_reason=reset) and starts a new epoch with clean queues. Nothing is saved back to the scene file.
"""
from __future__ import annotations

import json
import logging
import time
import uuid
from dataclasses import replace
from pathlib import Path

import numpy as np
import omni.replicator.core as rep
import omni.timeline
from pxr import Gf, Usd, UsdGeom

from portal_core import LivePublisher, RunWriter, profiling
from portal_core.runs.writer import new_pass_id
from portal_core.calibration.presentation import (FREE_VIEW, all_presentation_presets_calibration,
                                                  free_presentation_camera_calibration, presentation_camera_calibration)
from portal_core.config import Config, display_path
from portal_core.live.control import (COMMANDS, CommandRejected, ControlServer, IDLE, MISSION, MISSION_COMPLETE,
                                      PASS_COMPLETE, PAUSED, Pacer,
                                      RUNNING, STOPPED, ack, frame_every_updates, free_camera_limits, next_state,
                                      parse_command)
from portal_core.live.metrics import RtfMeter
from portal_core.profiling import live_stats
from portal_core.robot.trigger import MISSION_DIR, MISSION_FILE
from portal_core.sensors.thermal import preview_streams
from sim import runtime as sim_runtime
from sim.acquisition.lidar.returns import ReturnProcessor
from sim.acquisition.plan import FLUSH_UPDATES, epoch_origin_ns, epoch_updates, rebase_scan
from sim.acquisition.session import CaptureSession, _hide, matrix_col
from sim.liveview.frame_encoder import FrameEncoder
from sim.liveview.recording import LiveRecordingController
from sim.scene_builder import presentation_camera
from sim.scene_builder.visibility import exclude_from_light_shadows


GENERATOR = 'sim/live.py'


logger = logging.getLogger(__name__)


class _LiveCapture(CaptureSession):
    """CaptureSession whose writer callbacks rebase device times to the current epoch and drop scans outside a pass."""

    origin_ns = 0
    capturing = False
    outside_pass = 0
    # A mission has no plan window: the robot walks until its state machine is done, and how long that
    # takes is not known when it starts. The pass window exists to drop scans that straddle the ends of a
    # planned pass; during a mission every scan while `capturing` belongs to it (2026-12-18).
    mission_mode = False
    # [USER 2026-12-20] The gantry's recording is SEALED when the cart's pass window ends or a mission is
    # dispatched: from then on the five portal cameras stop writing video and the two gantry LiDAR stop
    # writing scans, because the cart is parked and everything after it is the robot's to record. Before
    # this, pass_20261219_182725 dragged tens of seconds of still fast-forward onto the end of every
    # gantry video and wrote 1274 standing scans a side -- enough that offline fusion replay concluded no
    # cart had passed at all (v_est_final -0.002 m/s, defects []).
    #
    # Disk only. The LiDAR returns go on being computed and published, so the browser's 3-D point cloud
    # still shows the robot walking through the portal (the user's explicit requirement).
    sealed = False
    sealed_scans = 0                   # scans published but deliberately not written, per sealed recording

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.published: dict = {}          # scans published per side in the current pass (reset at each pass start)

    def keeps_scan(self, sc: dict) -> bool:
        """A mission's scans belong to the recording too, though they fall outside the cart's window.

        The window exists to drop scans that straddle the ends of a planned pass. A dispatched robot has
        no window: it walks until its state machine ends, and how long that takes is not known when it
        starts, so while `mission_mode` every scan the session is capturing is kept.

        The claim is STAMPED on the scan rather than re-derived, because the two callers ask at
        different times: on_scan asks while the robot is out, and _write_scans asks at the end of the
        pass, by which time the mission is over and `mission_mode` is back to False. Re-deriving it
        there would drop every scan the mission recorded -- which is exactly what happened in
        pass_20261218_191159 (33 scans a side kept, all of them the cart's).
        """
        # Sealed first, and it overrides `mission_mode`: sealing happens AT the dispatch, so no scan is
        # stamped `mission` before it, and a sealed recording writes nothing whatever the mode says.
        # Stamped for the same reason the mission claim is: `_write_scans` asks again at the end of the
        # pass, when `sealed` may have been reset by the next pass's start.
        if self.sealed:
            sc['sealed'] = True
        if sc.get('sealed'):
            return False
        if sc.get('mission') or self.mission_mode:
            sc['mission'] = True
            return True
        return super().keeps_scan(sc)

    def processes_scan(self, sc: dict) -> bool:
        """A sealed scan is still turned into points: the live 3-D view is fed from them, and only the
        disk write stops (the user's requirement, 2026-12-20). Everything else follows `keeps_scan`."""
        return bool(sc.get('sealed')) or self.keeps_scan(sc)

    def on_scan(self, side: str, sc: dict, stable_ids: dict) -> None:
        rebase_scan(sc, self.origin_ns)
        if not self.capturing or self.returns is None:
            self.outside_pass += 1
            return
        super().on_scan(side, sc, stable_ids)
        if self.keeps_scan(sc):
            self.published[side] = self.published.get(side, 0) + 1
        elif sc.get('sealed'):
            self.sealed_scans += 1


class _RobotCtx:
    """What the robot modules expect of a scene-build context, filled from a live session.

    They were written for sim/scene_builder, which hands them a context object; the live session holds
    the same values under different names, so this adapts rather than duplicating them. Built by
    `robot_context` so the attribute names can be checked without Isaac: every one of them is read only
    when a robot is actually dispatched, and a wrong name there surfaces as a failed dispatch in Isaac
    rather than as a test failure (which is how `config.root` survived until 2026-12-18).
    """

    def __init__(self, *, root, cfg, paths):
        self.root, self.cfg, self.paths = root, cfg, paths
        self.robot, self.lab = cfg['robot'], cfg['lab_room']
        self.portal, self.sensors = cfg['portal'], cfg['sensors']

    def rel(self, target):
        """The live session references assets by absolute path: it authors no scene layer to be relative to."""
        return str(Path(target).resolve())


def robot_context(config: Config, cfg: dict, paths) -> _RobotCtx:
    """The scene-build context the robot modules read, from a live session's configuration."""
    return _RobotCtx(root=config.resources.repo, cfg=cfg, paths=paths)


class LiveSession:
    def __init__(self, app, config: Config, root: Path, scene: Path):
        self.app, self.config, self.root, self.scene = app, config, Path(root), Path(scene)
        self.cfg = config.as_dict()
        self.viewer = config.viewer
        self.pc = self.cfg['presentation']
        self.cap = _LiveCapture(app, config, root)
        self.cap.scene_cfg['output'] = str(self.scene)       # manifest records the stage actually opened
        # Sealing the gantry's recording, and what that stops (sim/liveview/recording.py).
        _seal = self.cfg['capture']['seal']
        self.recording = LiveRecordingController(
            self.cap, enabled=_seal['enabled'],
            pause_camera_rendering=_seal['pause_camera_rendering'])
        self.plan = self.cap.plan
        self.state, self.epoch, self.pass_id = IDLE, 0, None
        self.saving = False               # set per pass by _start_pass(save=...)
        self.mission = None               # MissionPhase while the robot is out
        self.mission_writer = None        # set while a saved mission records in a writer of its own
        self.last_mission_summary = None  # the dispatch this pass carried, folded into its manifest
        # True while a mission is recording INSIDE a still-running pass: one pass, one manifest, one
        # acquisition clock for the whole demonstration (user's decision, 2026-12-18). False for a
        # mission dispatched after a pass was written, which records into a writer of its own.
        self.continuous_mission = False
        self._preset_before_mission = None    # the operator's view, restored when the robot comes home
        # Has timeline.play() ever been called in this process. A dispatch needs it: the robot's
        # articulation gets its physics tensor views from play(), and spawning against a timeline that
        # never ran raises "Instance's physics tensor entity is not valid" (measured 2026-12-18).
        self.timeline_has_played = False
        self._robot_ctx = None
        self.generation = uuid.uuid4().hex[:12]              # this simulator session (acquisition identity)
        self.preset = self.pc['default_preset']
        self.free_cam = None                                 # dict(eye, target, focal_mm) while a free view is active
        self.free_limits = free_camera_limits(self.pc['free_camera'])
        self.pacer = Pacer(None)
        self.rtf = RtfMeter(self.viewer.rtf_window_s)
        self.frame_seq = 0
        self.frames_rendered = 0
        self.pass_ = None                                    # per-pass bookkeeping while a pass exists
        self.last_status_wall = 0.0
        # 性能 page (viewer.profile_panel): rolling statistics of this process's profiler, only while profiling
        self.profile_session = profiling.current_session()
        live = live_stats.attach(self.profile_session, self.viewer.profile_panel)
        self.profile_snapshots = (live_stats.ThrottledSnapshot(live, self.viewer.profile_panel.publish_hz)
                                  if live is not None else None)

    # ---- setup ---------------------------------------------------------------------------------------------------
    def setup(self) -> None:
        cap, scene_cfg = self.cap, self.cap.scene_cfg
        self.stage = stage = sim_runtime.open_stage(self.app, self.scene, warmup_updates=scene_cfg['stage_load']['warmup_updates'],
                                                    timeout_s=scene_cfg['stage_load']['timeout_s'])
        self.session_layer = sl = stage.GetSessionLayer()
        from sim.scene_builder.robot.hold import DockedRobotHold
        self.docked_robot = DockedRobotHold(stage, cap.paths.robot)
        self.docked_robot.hold()
        cap.tcps = stage.GetTimeCodesPerSecond()
        with Usd.EditContext(stage, sl):
            cart = stage.GetPrimAtPath(cap.paths.cart)
            self.cart_prim = cart
            self.cart_tr = cart.GetAttribute('xformOp:translate')
            self.cart_tr.Set(Gf.Vec3d(self.plan.cart_x(0.0), 0, 0))
            if not self.plan.cart_present:
                UsdGeom.Imageable(cart).MakeInvisible()
            exclude_from_light_shadows(stage, cap.paths.lights, scene_cfg['shadow_excluded_paths'])
        cap.lidar.bind_stage(stage)
        self.hidden = cap.lidar.hide_sensor_bodies(sl)
        self.sensors = cap.lidar.create(cap, sl)
        self.devices, self.calibration = cap._describe_devices()
        cap.period_ns = self.period_ns = next(iter(self.devices.values()))['scan_period_ns']
        if cap.rgb_wanted():
            from sim.acquisition.rgb import RgbCapture
            cap.rgb_capture = RgbCapture(stage, self.cfg, cap.paths, self.plan, matrix_col, profile_name='live')
            cap.rgb_capture.metadata(self.devices, self.calibration)
        if cap.thermal_wanted():
            from sim.acquisition.thermal import ThermalCapture
            cap.thermal_capture = ThermalCapture(stage, self.cfg, cap.paths, self.plan, matrix_col)
            cap.thermal_capture.metadata(self.devices, self.calibration)
        self.raycast = cap._raycast_context(stage, self.calibration)
        self.bodies = cap._body_context(stage, self.calibration)
        # Presentation camera: separate render product, never part of the nine instruments.
        self.camera = UsdGeom.Camera(stage.GetPrimAtPath(self.pc['camera_path']))
        if not self.camera.GetPrim().IsValid():
            raise RuntimeError(f"presentation camera {self.pc['camera_path']} not in {self.scene}")
        self.render_product = rep.create.render_product(self.pc['camera_path'], tuple(self.pc['resolution']))
        self.rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        self.rgb.attach(self.render_product)
        self.frame_every = frame_every_updates(self.plan.updates_hz, self.pc['live']['rate_hz'])
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.set_looping(False)
        lv = self.config.runtime.live
        self.publisher = LivePublisher(lv.host, lv.port, lv.queue_scans, settings=lv)
        cap.publisher = self.publisher
        self.encoder = FrameEncoder(self.publisher, self.pc['jpeg_quality'], self.pc['live']['encode_queue'])
        self.control = ControlServer(lv.host, lv.control_port, poll_s=lv.subscriber_poll_s)
        self._set_pose(self.plan.cart_x(0.0))
        self._publish_meta()
        print(f"[live] ready: live {lv.host}:{lv.port}, control {lv.host}:{lv.control_port}; presentation "
              f"{self.pc['resolution'][0]}x{self.pc['resolution'][1]} every {self.frame_every} updates "
              f"({self.plan.updates_hz / self.frame_every:g} frames per sim s), JPEG q{self.pc['jpeg_quality']}", flush=True)
        self._render_still()

    def ctx_for_robot(self):
        """The scene-build context the robot modules read (occupancy, payload, physics)."""
        if self._robot_ctx is None:
            self._robot_ctx = robot_context(self.config, self.cfg, self.cap.paths)
        return self._robot_ctx

    # robot_preview_width lived here until 2026-12-19, reading presentation.live. The payload previews
    # are now sized by sensors.ptz.preview, which is where that camera's own settings belong.

    @property
    def jpeg_quality(self) -> int:
        return int(self.pc['jpeg_quality'])

    def _time_base(self, origin_ns: int) -> dict:
        return dict(unit='s', dtype='float64', origin='acquisition epoch start (first LiDAR scan boundary after the start command)',
                    lidar_clock='GMO timestampNs + timeOffsetNs minus lidar_clock_origin_ns', lidar_clock_origin_ns=origin_ns,
                    timeline_origin_s=origin_ns * 1e-9, timeline_update_s=self.plan.dt,
                    timecodes_per_second=self.cap.tcps, render_latency=self._render_latency_meta())

    def _render_latency_meta(self) -> dict | None:
        """Meta goes out before the warm-up probe ran (a second meta would start a new fusion epoch), so it states where
        the value is; the pass manifest and the status messages carry the value measured for this pass."""
        cap = self.cap
        if cap.render_latency is not None and cap.probe is None:
            return cap.render_latency                    # measured for this pass (manifest)
        return dict(status='measured during warm-up of this pass; value in status.render_latency and the pass manifest',
                    previous=getattr(self, 'last_render_latency', None))

    def _view_name(self) -> str:
        return FREE_VIEW if self.free_cam is not None else self.preset

    def _presentation_camera(self) -> dict:
        if self.free_cam is not None:
            f = self.free_cam
            return free_presentation_camera_calibration(self.pc, f['eye'], f['target'], f['focal_mm'])
        return presentation_camera_calibration(self.pc, self.preset, offset_x=getattr(self, 'cart_x', 0.0),
                                               robot_xyz=self._robot_xyz())

    def _publish_meta(self) -> None:
        p = self.pass_
        streams = preview_streams(self.devices)          # thermal: preview_hz actually delivered (review M3 r1)
        streams['presentation'] = dict(kind='presentation', instrument=False, resolution=list(self.pc['resolution']),
                                       frames_per_sim_s=self.plan.updates_hz / self.frame_every,
                                       jpeg_quality=self.pc['jpeg_quality'], presets=list(self.pc['presets']),
                                       camera=self._presentation_camera(),
                                       preset_cameras=all_presentation_presets_calibration(self.pc))
        self.publisher.set_meta(dict(pass_id=self.pass_id, time_base=self._time_base(p['origin_ns']) if p else None,
                                     calibration=self.calibration, devices=self.devices, streams=streams,
                                     software=dict(generator=GENERATOR)), epoch=self.epoch, generation=self.generation)

    # ---- helpers -------------------------------------------------------------------------------------------------
    def _set_pose(self, x: float) -> None:
        with Usd.EditContext(self.stage, self.session_layer):
            self.cart_tr.Set(Gf.Vec3d(x, 0, 0))
            if self.free_cam is not None:                    # free view stays fixed in the portal frame
                presentation_camera.set_look_at(self.camera, self.free_cam['eye'], self.free_cam['target'], self.free_cam['focal_mm'])
            else:
                presentation_camera.set_pose(self.camera, self.pc, self.preset, x, self._robot_xyz())
        self.cart_x = x

    def _robot_xyz(self):
        """Where the inspection robot stands, for a follow_robot presentation preset; None if nowhere.

        Read from the mission's driver while it is out (the robot's own articulation, as everything else
        about its pose is), and from the configured dock otherwise -- a docked robot IS at its dock, and
        a preset that follows it should frame the dock rather than the world origin.
        """
        if not self.config.robot.enabled:
            return None
        mission = self.mission
        if mission is not None and mission.driver is not None:
            try:
                position, _ = mission.driver.pose()
                return (float(position[0]), float(position[1]), float(position[2]))
            except Exception:  # noqa: BLE001 - a camera must never break the loop
                logger.debug('[live] follow_robot: reading the robot pose failed', exc_info=True)
        return tuple(float(v) for v in self.config.robot.dock.position_xyz_m)

    def _sim_t(self) -> float | None:
        if self.pass_ is None:
            return None
        return float(self.timeline.get_current_time()) - self.pass_['origin_ns'] * 1e-9

    def _grab_frame(self, playing: bool = False) -> None:
        """playing: the frame follows a timeline update, so it shows the state of render_latency get_data updates
        earlier (render-state time); still renders (timeline not advancing) show the current state."""
        with profiling.get().span('presentation.grab', cat='sim'):
            data = np.asarray(self.rgb.get_data())
            if data.ndim != 3 or not data.size:
                return                                     # renderer not ready yet: missing, never substituted
            self.frame_seq += 1
            self.frames_rendered += 1
            self.encoder.submit(data.copy(), dict(epoch=self.epoch, generation=self.generation, pass_id=self.pass_id,
                                                  seq=self.frame_seq, sim_t=self._presentation_t(playing),
                                                  preset=self._view_name(), state=self.state,
                                                  width=int(data.shape[1]), height=int(data.shape[0]),
                                                  camera=self._presentation_camera(),
                                                  rendered_wall=time.time()))

    def _presentation_t(self, playing: bool) -> float | None:
        t = self._sim_t()
        rl = self.cap.render_latency
        if (t is None or not playing or not rl or not rl.get('enabled') or self.cap.probe is not None
                or rl.get('get_data_s') is None):              # get_data latency not measurable this pass: raw time
            return t
        return t - rl['get_data_s']

    def _render_still(self, updates: int | None = None) -> None:
        """Timeline not advancing (idle, paused, completed): render the presentation view without moving time.
        updates: renderer updates (default presentation.live.still_updates; fewer while the viewer drags the view).

        Never while the robot is out. Pausing the timeline stops PhysX, and the gait does not recover:
        measured 2026-12-18, a view dragged during a mission froze the robot mid-transit for the rest of
        the run, with the loop still updating and physics_steps never moving again. Callers are expected
        to check the state, but a mission is too expensive to lose to one that forgets.
        """
        if self.mission is not None:
            return
        if self.timeline.is_playing():
            self.timeline.pause()
        n = updates or self.pc['live']['still_updates']
        with profiling.get().span('still_render', cat='sim', updates=n):
            sim_runtime.update(self.app, n)
            self._grab_frame()

    def status(self) -> dict:
        st = self._status()
        if self.profile_snapshots is not None:
            snap = self.profile_snapshots.maybe()            # refreshed at profile_panel.publish_hz; the gateway keeps the latest
            if snap is not None:
                st['profile'] = dict(snap, process='sim', session=self.profile_session.session, pass_id=self.pass_id)
        return st

    def _status(self) -> dict:
        p = self.pass_
        mission = self.mission.status() if self.mission is not None else dict(active=False)
        return dict(mission=mission,
                    state=self.state, epoch=self.epoch, generation=self.generation, pass_id=self.pass_id, sim_t=self._sim_t(),
                    rtf_measured=self.rtf.value(), rtf_window_s=self.rtf.span_s(), requested_rate=self.pacer.rate,
                    preset=self._view_name(), camera=self._presentation_camera(), render_latency=self.cap.render_latency,
                    progress=None if p is None else min(1.0, p['updates'] / p['n_updates']),
                    pass_sim_s=self.plan.t_total, frames_rendered=self.frames_rendered, frames_encoded=self.encoder.encoded,
                    frames_dropped_encode=self.encoder.dropped,
                    encode_ms_mean=round(float(np.mean(self.encoder.encode_ms)), 2) if self.encoder.encode_ms else None,
                    live_dropped=dict(self.publisher.dropped_by_kind), subscribers=self.publisher.subscribers(),
                    scans_published=dict(self.cap.published),
                    scans_outside_pass=self.cap.outside_pass,
                    # The viewer disables the dispatch button until this is true: a dispatch needs the
                    # articulation's physics views, which timeline.play() creates (2026-12-18).
                    mission_ready=bool(self.timeline_has_played),
                    # Whether the running pass is writing to disk. Saving is off unless asked for, so
                    # the viewer shows what this pass decided rather than what the box happens to say.
                    saving=bool(self.saving),
                    wall=time.time())

    def _publish_status(self, force: bool = False) -> None:
        now = time.perf_counter()
        if force or now - self.last_status_wall >= 1.0 / self.viewer.status_hz:
            self.last_status_wall = now
            with profiling.get().span('status.publish', cat='sim'):
                self.publisher.publish_status(self.status())

    # ---- passes --------------------------------------------------------------------------------------------------
    def _start_pass(self, *, save: bool = False) -> None:
        """Begin a pass. `save` writes runs/<pass_id>/; without it nothing reaches disk.

        Saving is a choice rather than the default (the user's decision, 2026-12-18). A pass writes
        incrementally -- a .npy per LiDAR scan, a PNG per frame -- so the decision has to be made before
        it starts. An unsaved pass is still fused, still published and still carries a pass_id, so the
        viewer and the live channel behave identically; only the disk writes are skipped, which is where
        the cost is.
        """
        cap = self.cap
        timeline_s = float(self.timeline.get_current_time())
        origin = epoch_origin_ns(timeline_s, self.period_ns)
        for s in self.sensors.values():
            s['writer'].scans.clear()
            s['writer'].empty = 0
        cap.returns = ReturnProcessor.from_config(cap.cap['lidar']['return_processing'], cap.cap['lidar'], cap.lidar_cfg,
                                                  seed=self.config.runtime.seed, raycast=self.raycast, bodies=self.bodies)
        # The id is issued whether or not the pass is saved: it travels on the live channel and through
        # the gateway, and an unsaved pass must not need a second format.
        pass_id = new_pass_id()
        writer = RunWriter(self.config.resources.output, reserved_root=self.config.resources.runs,
                           pass_id=pass_id) if save else None
        self.epoch += 1
        self.pass_id = writer.pass_id if writer is not None else pass_id
        self.saving = save
        self.pass_ = dict(origin_ns=origin, writer=writer, traj=[], updates=0, flush=0, wall_active=0.0, wall_step=0.0,
                          n_updates=epoch_updates(self.plan, timeline_s, origin),
                          started_wall=time.time(), frames0=self.frames_rendered, encode_dropped0=self.encoder.dropped,
                          live_dropped0=dict(self.publisher.dropped_by_kind))
        cap.origin_ns, cap.published = origin, {}
        self._unseal_recording()           # a new pass records again, whatever the last one sealed
        cap.reset_step_time()
        if cap.render_latency is not None and cap.render_latency.get('enabled'):
            self.last_render_latency = cap.render_latency
        cap.render_latency, cap.render_latency_s = None, 0.0      # re-measured in this pass's warm-up
        if cap.rgb_capture is not None:
            cap.rgb_capture.set_render_latency(0.0)
        if cap.thermal_capture is not None:
            cap.thermal_capture.set_render_latency(0.0)
        # Write each scan as it arrives rather than holding every one to the end of the pass. A pass that
        # carries a robot dispatch runs for minutes and keeps over a thousand scans a side; written in a
        # block at the end that cost over five minutes with the session unresponsive (measured
        # 2026-12-18, pass_20261218_192540: 1270 scans a side). Nothing to stream when the pass is not
        # being saved -- there is no writer and no directory.
        cap.start_streaming(writer, self.devices)
        cap.start_render_latency_probe(self.stage, cap.paths, self.plan)
        if cap.probe is not None and not self.plan.cart_present:
            # empty passes: the warm-up probe needs the cart; hidden again as soon as the latency is measured
            with Usd.EditContext(self.stage, self.session_layer):
                UsdGeom.Imageable(self.cart_prim).MakeVisible()
            cap._hide_cart = lambda: _hide(self.stage, self.session_layer, self.cart_prim)
        if cap.rgb_capture is not None:
            cap.rgb_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation, epoch=self.epoch,
                                  publisher=self.publisher, pass_id=self.pass_id)
        if cap.thermal_capture is not None:
            cap.thermal_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation, epoch=self.epoch,
                                      publisher=self.publisher, defects=cap.cap['pass']['defects'],
                                      pass_id=self.pass_id)
        self._set_pose(self.plan.cart_x(self._sim_t() + self.plan.dt))
        self._publish_meta()
        cap.capturing = True
        self.rtf.reset()
        self.pacer.reanchor()
        self.timeline.play()
        self.timeline_has_played = True
        profiling.get().mark('pass_start', cat='sim', pass_id=self.pass_id, epoch=self.epoch, mode='live')
        print(f'[live] epoch {self.epoch}: {self.pass_id} started, origin {origin * 1e-9:.3f} s timeline', flush=True)

    def _start_mission(self, *, save: bool) -> dict:
        """Dispatch the inspection robot on this session's timeline (R5's remaining item, 2026-12-18).

        The simulator never dispatches on its own alert: it sends its alerts out and whoever acts on
        them decides (the user's architecture). The decision is taken in the gateway, where fusion runs
        (backend/app.py _maybe_dispatch_robot, automatic when robot.mission.trigger is on_alert); the
        interface's button issues the same command by hand. Either way it arrives here.
        """
        from portal_core.runs.writer import new_pass_id
        from sim.liveview.mission_phase import MissionPhase

        if self.mission is not None:
            raise CommandRejected('a mission is already running')
        # The robot's articulation gets its physics tensor views from timeline.play(); dispatched before
        # the timeline has ever run, the spawn fails with "Instance's physics tensor entity is not
        # valid" (measured 2026-12-18, straight from idle). Refused here rather than played behind the
        # operator's back: a pass is what establishes the epoch a mission records into, and starting one
        # is the operator's decision. The viewer disables the button on the same signal
        # (status.mission_ready), so this is the backstop, not the message the operator normally sees.
        if not self.timeline_has_played:
            raise CommandRejected('dispatch needs the timeline to have run: start a pass first '
                                  "(the robot's articulation gets its physics views from timeline.play)")
        # A mission's recordings belong to the pass that raised the alert: its images and mission.json
        # already go to runs/<pass_id>/robot/, and the user asked for the instrument data to land in the
        # same pass directory. Dispatched without a pass (straight from idle) it gets an id of its own,
        # so nothing is ever written without one.
        if self.pass_id is None:
            self.pass_id = new_pass_id()
        phase = MissionPhase(self, save=save)
        started = phase.start()                 # rolls its own stage edits back if it raises
        self.mission = phase
        self._switch_to_robot_view()
        try:
            self._start_mission_capture(save=save)
        except Exception:                       # noqa: BLE001 - the physics must not outlive a failed dispatch
            logger.exception('[live] mission: starting the acquisition failed; closing the dispatch')
            self.mission = None
            self.continuous_mission = False
            self.cap.mission_mode = False
            # `capturing` is only cleared when the pass is NOT recording: a dispatch that failed during
            # a running pass must not stop the pass -- it recorded before the robot was asked for and
            # goes on recording after.
            if self.pass_ is None:
                self.cap.capturing = False
            phase.close()
            self._restore_view_after_mission()
            raise
        return dict(mission=started, pass_id=self.pass_id)

    def _switch_to_robot_view(self) -> None:
        """Point the demonstration camera at the robot for the mission (the user's request, 2026-12-18).

        The configured views all frame the track; the dock is 3.9 m off to +Y and outside every one of
        them, which is why the robot could not be seen. A preset marked follow_robot travels with it.
        The operator's own view is remembered and restored when the robot comes home -- and if the
        operator changes the view during the mission, that choice stands: this only switches once.
        """
        if self.free_cam is not None:
            return                                  # a free view is the operator's own; never overridden
        preset = next((n for n, p in self.pc['presets'].items() if p.get('follow_robot')), None)
        if preset is None or preset == self.preset:
            return
        self._preset_before_mission = self.preset
        self.preset = preset
        self._set_pose(self.cart_x)
        print(f'[live] presentation view -> {preset} (following the robot)', flush=True)

    def _restore_view_after_mission(self) -> None:
        """Put the demonstration camera back where the operator had it, if it is still on the robot."""
        before = self._preset_before_mission
        self._preset_before_mission = None
        if before is None or self.free_cam is not None:
            return
        if not self.pc['presets'].get(self.preset, {}).get('follow_robot'):
            return                                  # the operator moved on during the mission; leave it
        self.preset = before
        self._set_pose(self.cart_x)
        print(f'[live] presentation view -> {before} (robot home)', flush=True)

    def _start_mission_capture(self, *, save: bool) -> None:
        """Begin acquisition for the mission: the nine instruments record while the robot walks.

        Two cases, and the difference is whether a pass is still recording.

        **Dispatched during a pass** (the demonstration): nothing is restarted. The pass's writer, its
        captures and its acquisition origin carry straight on through the mission, so the whole
        demonstration -- cart passing, alert, robot walking, photographs, return to dock -- lands in ONE
        pass with ONE manifest and one continuous acquisition clock (user's decision, 2026-12-18). Only
        the LiDAR's return processing is rebuilt, because the robot now has to be intersected as a posed
        body rather than as static geometry.

        **Dispatched after a pass** (from the interface, the cart already parked): that pass has written
        its manifest and cannot be reopened, so the mission records into a writer of its own under the
        pass's directory, beside mission.json and the PTZ frames.
        """
        cap = self.cap
        if self.pass_ is not None and cap.capturing:
            # The pass is still recording. Keep its writer, its origin and its captures exactly as they
            # are: restarting them here would cut the recording in two, which is what the user asked not
            # to happen. The cart also keeps moving to the end of its window -- _step still runs.
            self.mission_writer = None
            self.continuous_mission = True
            cap.returns = ReturnProcessor.from_config(cap.cap['lidar']['return_processing'], cap.cap['lidar'],
                                                      cap.lidar_cfg, seed=self.config.runtime.seed,
                                                      raycast=self._mission_raycast(), bodies=self.bodies)
            cap.mission_mode = True        # scans after the cart's window still belong to this recording
            # [USER 2026-12-20] Dispatching ends the gantry's recording even if the cart is still inside
            # its window: the alert has been raised, the robot is on its way, and what the five gantry
            # cameras record from here is a cart rolling to a stop. The frames already written stay.
            self._seal_recording('the robot was dispatched')
            print(f'[live] mission acquisition continues inside {self.pass_id} '
                  f'(one pass, one manifest; saving={self.saving})', flush=True)
            return
        self.continuous_mission = False
        origin = epoch_origin_ns(float(self.timeline.get_current_time()), self.period_ns)
        writer = None
        if save:
            root = self.config.resources.writable(self.config.resources.output / self.pass_id / 'robot')
            root.mkdir(parents=True, exist_ok=True)
            writer = RunWriter(root, prefix='mission_')
        self.mission_writer = writer
        for s in self.sensors.values():
            s['writer'].scans.clear()
            s['writer'].empty = 0
        cap.returns = ReturnProcessor.from_config(cap.cap['lidar']['return_processing'], cap.cap['lidar'],
                                                  cap.lidar_cfg, seed=self.config.runtime.seed,
                                                  raycast=self._mission_raycast(), bodies=self.bodies)
        cap.origin_ns, cap.published = origin, {}
        # A mission dispatched after a pass opens a recording of its OWN under the pass directory, so the
        # seal the finished pass left behind must not silence it: this writer has not recorded anything yet.
        self._unseal_recording()
        cap.reset_step_time()
        cap.mission_mode = True            # no plan window: the mission runs until its state machine ends
        mission_id = writer.pass_id if writer is not None else f'mission_{self.pass_id}'
        if cap.rgb_capture is not None:
            cap.rgb_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation,
                                  epoch=self.epoch, publisher=self.publisher, pass_id=mission_id)
        if cap.thermal_capture is not None:
            cap.thermal_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation,
                                      epoch=self.epoch, publisher=self.publisher,
                                      defects=cap.cap['pass']['defects'], pass_id=mission_id)
        cap.capturing = True
        print(f'[live] mission acquisition started ({"saving to " + str(writer.dir) if writer else "not saved"})',
              flush=True)

    def _mission_raycast(self):
        """The raycast context for a mission: the robot as a posed body, not static geometry.

        The session's standing context bakes the robot in where it stands at its dock, which is right
        for a pass and wrong the moment it walks -- its returns would pile up at the dock. Here the same
        meshes are collected in the robot's own frame and placed per ray from the pose the mission
        records each update. Everything else (the room, the cart) is unchanged.

        Returns the standing context unchanged if the robot is not raycast at all (no re-cast configured,
        or no robot), so a mission still records on a scene without one.
        """
        base = self.raycast
        if base is None or not self.config.robot.enabled:
            return base
        mission = self.mission
        if mission is None:
            return base
        try:
            from sim.acquisition.lidar.raycast import SceneRaycaster
            from sim.scene_builder.robot.robot_assets import robot_visual_paths
            cap, stage = self.cap, self.stage
            root = cap.paths.robot_body()
            body_paths = [root + sub for sub in
                          robot_visual_paths(self.config.resources.repo / self.config.robot.asset)]
            cart_on = self.plan.cart_present
            rc = SceneRaycaster(stage, cap.cap['lidar']['replace_static_roots'],
                                cap.paths.cart_component if cart_on else None, self.plan.cart_x(0.0),
                                device=self.config.runtime.gpu_device,
                                body_paths=body_paths,
                                body_to_world_now=mission.body_pose_now())
            ctx = replace(base, raycaster=rc, body_pose=mission.body_pose_at)
            print(f'[live] mission: LiDAR re-cast with the robot as a posed body '
                  f'({rc.body.n} triangles over {len(rc.body_paths)} prims)', flush=True)
            return ctx
        except Exception:  # noqa: BLE001 - a mission must still record if this cannot be built
            logger.exception('[live] mission: building the posed-body raycast failed; '
                             'the robot stays static for the LiDAR')
            return base

    def _step_mission(self) -> None:
        """One timeline update while the robot is out: physics and acquisition run, then the mission advances.

        `cap.timed_update` rather than a bare `app.update()`: the user requires every sensor to keep
        working while the robot walks, and acquisition hangs off that call -- the RGB and thermal writer
        callbacks fire inside it and the LiDAR scans arrive through it. Driving the app directly left all
        nine instruments idle through a mission, the five cameras included (2026-12-18).

        While the dispatch happened mid-pass the CART also keeps moving: the alert that sent the robot
        out was raised while the cart was still passing, and stopping it there would end the pass the
        recording belongs to. So the pose is advanced and the pass's counters are kept exactly as _step
        keeps them, and the cart reaches the end of its window while the robot walks.
        """
        with profiling.get().span('mission_step', cat='sim'):
            p = self.pass_ if self.continuous_mission else None
            if p is not None and p['updates'] < p['n_updates']:
                with profiling.get().span('pose', cat='sim'):
                    x = self.plan.cart_x(self._sim_t() + self.plan.dt)
                    if self.cap.probe is not None:
                        # The warm-up probe still owns the cart's pose. A dispatch cannot normally land
                        # this early (fusion needs scans before it can raise an alert), but if one does,
                        # the probe's offset must still be applied or its pose changes never happen and
                        # the pass fails its latency measurement.
                        x += self.cap.probe.offset(p['updates'])
                        self.cap._probe_step = (p['updates'],
                                                float(self.timeline.get_current_time()) + self.plan.dt)
                    self._set_pose(x)
            self.cap.timed_update(self.app.update)
            if p is not None:
                if p['updates'] < p['n_updates']:
                    p['traj'].append((self._sim_t(), self.cart_x))
                    p['updates'] += 1
                else:
                    p['flush'] += 1
                    self._seal_recording('the cart finished its window')
            if self.mission is not None and not self.mission.step():
                continuous = self.continuous_mission
                summary = self.mission.close()
                self.mission = None
                summary['acquisition'] = self._finish_mission_capture()
                # Kept for the manifest: this pass is written further down (or back in the RUNNING
                # branch), by which time the mission object is gone. [USER 2026-12-20] Without it the
                # manifest of a pass that carried a whole dispatch said nothing about the robot at all.
                self.last_mission_summary = summary
                self._restore_view_after_mission()
                self.state = next_state(self.state, MISSION_COMPLETE)
                print(f'[live] mission over: {summary.get("outcomes")}'
                      f'{"; " + summary["failure"] if summary.get("failure") else ""}', flush=True)
                # The demonstration's one pass is written HERE: the loop's RUNNING branch, which
                # normally writes it, is not reached from MISSION. Only once the CART is also done --
                # the robot walking for minutes outlasts the cart's ~75 s window, so this is what
                # happens; but a robot that came home first must not cut the cart's pass short, so the
                # pass goes back to RUNNING and the loop finishes it the ordinary way.
                if continuous and self.pass_ is not None:
                    p = self.pass_
                    if p['updates'] >= p['n_updates'] and p['flush'] >= FLUSH_UPDATES:
                        _, error = self._finish_pass('completed')
                        if error:
                            print(f'[live] {self.pass_id}: pass written with errors: {error}', flush=True)
                    else:
                        self.state = RUNNING
                        self.pacer.reanchor()
                        print(f'[live] {self.pass_id}: robot home; the cart finishes its window '
                              f'({p["updates"]}/{p["n_updates"]} updates)', flush=True)
                self._publish_status(force=True)

    def _finish_mission_capture(self) -> dict:
        """Stop the mission's acquisition and write what it recorded. Never raises: the session survives.

        An unsaved dispatch still stops the captures so their threads drain and their counters close; it
        simply has no writer to hand them.
        """
        cap = self.cap
        if self.continuous_mission:
            # The recording is the pass's and the pass is still open: the robot coming home does not end
            # it. Leave `capturing`, the writer and the captures alone; the pass writes its one manifest
            # when the cart's window is done, covering the whole demonstration. Only the posed-body
            # return processing goes, because the robot is parked again.
            self.continuous_mission = False
            cap.mission_mode = False
            cap.returns = ReturnProcessor.from_config(cap.cap['lidar']['return_processing'], cap.cap['lidar'],
                                                      cap.lidar_cfg, seed=self.config.runtime.seed,
                                                      raycast=self.raycast, bodies=self.bodies)
            print(f'[live] mission over inside {self.pass_id}; the pass keeps recording', flush=True)
            return dict(continuous=True, pass_id=self.pass_id, written=None)
        cap.capturing = False
        cap.mission_mode = False
        cap.returns = None            # the posed-body context belongs to this mission only
        out: dict = {}
        try:
            streams, diagnostics = {}, {}
            for name, capture in (('rgb', cap.rgb_capture), ('thermal', cap.thermal_capture)):
                if capture is None:
                    continue
                try:
                    errors = capture.finish(streams, diagnostics)
                    if errors:
                        out.setdefault('errors', []).extend(errors)
                except Exception as exc:  # noqa: BLE001 - one capture must not lose the other's data
                    logger.exception('[live] mission: finishing the %s capture failed', name)
                    out.setdefault('errors', []).append(f'{name}: {type(exc).__name__}: {exc}')
            writer = getattr(self, 'mission_writer', None)
            if writer is not None:
                scan_streams, scan_diag = cap._write_scans(writer, self.sensors, self.devices)
                streams.update(scan_streams)
                diagnostics.update(scan_diag)
                path = writer.finish(dict(streams=streams, devices=self.devices,
                                          capture_diagnostics=diagnostics,
                                          pass_id=writer.pass_id, of_pass=self.pass_id, kind='mission',
                                          calibration=self.calibration))
                out['written'] = str(path)
                print(f'[live] mission acquisition written: {display_path(path, self.root)}', flush=True)
            else:
                out['saved'] = False
        except Exception as exc:  # noqa: BLE001 - the loop and the control channel must survive
            logger.exception('[live] mission: writing the acquisition failed')
            out['error'] = f'{type(exc).__name__}: {exc}'
        finally:
            self.mission_writer = None
        return out

    def _step(self) -> None:
        """One timeline update of the running pass."""
        with profiling.get().span('step', cat='sim') as span:
            self._step_body(span)

    def _step_body(self, span) -> None:
        p, plan, prof = self.pass_, self.plan, profiling.get()
        if p['updates'] < p['n_updates']:
            with prof.span('pose', cat='sim'):
                t_next = self._sim_t() + plan.dt
                x = plan.cart_x(t_next)
                if self.cap.probe is not None:
                    x += self.cap.probe.offset(p['updates'])
                    self.cap._probe_step = (p['updates'], float(self.timeline.get_current_time()) + plan.dt)
                self._set_pose(x)
        t0 = time.perf_counter()
        self.cap.timed_update(self.app.update)
        p['wall_active'] += time.perf_counter() - t0
        sim_t = self._sim_t()
        span.set(sim_t=sim_t)
        if p['updates'] < p['n_updates']:
            p['traj'].append((sim_t, self.cart_x))
            p['updates'] += 1
        else:
            p['flush'] += 1
            self._seal_recording('the cart finished its window')
        self.rtf.add(sim_t, time.perf_counter())
        if (p['updates'] + p['flush']) % self.frame_every == 0:
            t1 = time.perf_counter()
            self._grab_frame(playing=True)
            self.cap.step_time['presentation_s'] += time.perf_counter() - t1

    def _seal_recording(self, why: str) -> None:
        """Stop the gantry's recording (sim/liveview/recording.py); the LiDAR keeps streaming."""
        if not self.recording.seal(why):
            return
        paused = self.recording.paused_cameras
        print(f'[live] {self.pass_id}: gantry recording sealed ({why}); '
              f'the LiDAR keeps streaming to the viewer'
              + (f'; {len(paused)} cameras stopped rendering' if paused else ''), flush=True)

    def _unseal_recording(self) -> None:
        """Let the gantry record again: a new recording is opening."""
        self.recording.unseal()

    def _finish_pass(self, end_reason: str) -> tuple[Path, str | None]:
        """End the pass and leave the timeline paused. Returns (path, error); path is None when the pass
        was not being saved.

        Never raises: on a failure the pass directory gets an INCOMPLETE.json marker (or a manifest with
        completed=false) and the error is returned."""
        prof = profiling.get()
        prof.mark('pass_end', cat='sim', pass_id=self.pass_id, epoch=self.epoch, end_reason=end_reason)
        if not self.saving:
            # The operator did not ask for this pass to be kept. Stop the captures so their threads drain
            # and their counters close, but write nothing: there is no directory and no manifest.
            for capture in (self.cap.rgb_capture, self.cap.thermal_capture):
                if capture is not None:
                    try:
                        capture.stop()
                    except Exception:  # noqa: BLE001 - the loop and the control channel must survive
                        logger.exception('[live] %s: stopping a capture of an unsaved pass', self.pass_id)
            if self.timeline.is_playing():
                self.timeline.pause()
            self.cap.capturing = False
            self.cap.start_streaming(None)
            logger.info('[live] %s: not saved (start was not given save: true)', self.pass_id)
            return None, None
        try:
            with prof.span('pass.write', cat='sim', pass_id=self.pass_id):
                return self._write_pass(end_reason)
        except Exception as exc:  # noqa: BLE001 - the simulator loop and the control channel must survive
            error = f'{type(exc).__name__}: {exc}'
            logger.exception('[live] %s: writing the pass failed', self.pass_id)
            for name, capture in (('RGB', self.cap.rgb_capture), ('thermal', self.cap.thermal_capture)):
                if capture is not None:
                    try:
                        capture.stop()
                    except Exception:  # noqa: BLE001
                        logger.exception('[live] %s: %s stop after a failed pass', self.pass_id, name)
            marker = self.pass_['writer'].mark_incomplete(error, epoch=self.epoch, end_reason=end_reason)
            return marker, error
        finally:
            session = profiling.current_session()
            if session is not None:
                session.flush()                      # the pass's trace is on disk as soon as the pass is written

    def _write_pass(self, end_reason: str) -> tuple[Path, str | None]:
        cap, p = self.cap, self.pass_
        if self.timeline.is_playing():
            self.timeline.pause()
        cap.capturing = False
        if cap.probe is not None:                  # pass ended inside warm-up: latency not measured
            cap.probe.close()
            cap.probe = None
        if cap._hide_cart is not None:
            cap._hide_cart()
            cap._hide_cart = None
        writer = p['writer']
        rgb_errors = []
        if cap.scan_worker is not None:
            cap.scan_worker.drain()                # every queued scan processed (and published) before writing
        if cap.rgb_capture is not None:
            cap.rgb_capture.stop()                 # drain PNG and flush live JPEG before the index is written
        if cap.thermal_capture is not None:
            cap.thermal_capture.stop()
        streams, diagnostics = cap._write_scans(writer, self.sensors, self.devices)
        if cap.rgb_capture is not None:
            rgb_errors = cap.rgb_capture.finish(streams, diagnostics)
        if cap.thermal_capture is not None:
            rgb_errors += cap.thermal_capture.finish(streams, diagnostics)
        traj = np.asarray(p['traj']) if p['traj'] else np.zeros((1, 2))
        writer.write_cart_trajectory('t,cart_x\n' + '\n'.join(f'{t:.6f},{x:.6f}' for t, x in traj) + '\n')
        wall = max(p['wall_active'], 1e-9)
        live_dropped = {k: v - p['live_dropped0'][k] for k, v in self.publisher.dropped_by_kind.items()}   # this pass
        manifest = cap._manifest(writer, self._time_base(p['origin_ns']), streams, self.calibration, self.devices,
                                 diagnostics, self.hidden, traj, wall, p['updates'], live_dropped['scan'])
        manifest['software']['generator'] = GENERATOR
        manifest['capture_diagnostics'].update(
            live_published=True, end_reason=end_reason, completed=end_reason == 'completed', epoch=self.epoch, generation=self.generation,
            wall_time_s_note='wall time of timeline updates while running (pauses and still renders excluded)',
            live_dropped_by_kind=live_dropped, presentation_frames_rendered=self.frames_rendered - p['frames0'],
            presentation_frames_dropped_encode=self.encoder.dropped - p['encode_dropped0'],
            presentation_note='live only, not recorded (V1); rendered frames include still frames while paused',
            gantry_sealed=bool(cap.sealed), gantry_sealed_scans_published_not_written=int(cap.sealed_scans),
            gantry_sealed_note='[USER 2026-12-20] the gantry stops writing video and scans once the cart leaves '
                               'its window or the robot is dispatched; the scans counted here were still '
                               'processed and published to the live viewer, only not written',
            # Recorded so an A/B of capture.seal.pause_camera_rendering can be read off two manifests
            # rather than inferred from a log.
            gantry_seal=self.recording.status())
        if rgb_errors:
            manifest['capture_diagnostics'].update(completed=False, rgb_errors=rgb_errors)
        step_wall = max(p['wall_step'], 1e-9)
        manifest['capture_diagnostics'].update(
            loop_timing=cap.loop_timing(step_wall), step_wall_time_s=round(step_wall, 2),
            realtime_factor_step_wall=round(traj[-1, 0] / step_wall, 3),
            step_wall_note='wall time of whole loop steps (pose, update, RGB check, presentation grab); excludes pacing, '
                           'control and status between steps')
        if self.last_mission_summary is not None:
            # [USER 2026-12-20] The pass that carried a dispatch now says so. The full account is
            # robot/mission.json (written by MissionPhase.close); this is the pointer and the summary, so
            # a reader of the manifest alone knows the robot went out and where to look.
            robot = dict(self.last_mission_summary,
                         record=f'{MISSION_DIR}/{MISSION_FILE}' if (writer.dir / MISSION_DIR
                                                                    / MISSION_FILE).exists() else None)
            self.last_mission_summary = None
            try:
                json.dumps(robot)           # the manifest is written without a fallback encoder
            except TypeError:
                # A reporting field must never cost the pass its manifest. Reduced to what is certainly
                # serialisable rather than dropped, so the dispatch is still recorded.
                logger.exception('[live] the mission summary is not JSON-serialisable; reporting a reduced form')
                robot = dict(record=robot.get('record'), outcomes=str(robot.get('outcomes')),
                             note='the full summary could not be serialised; see robot/mission.json')
            manifest['robot'] = robot
        path = writer.finish(manifest)
        cap.start_streaming(None)                  # this pass is written; the next one arms its own
        kept = {s: d['scans_kept'] for s, d in diagnostics.items() if 'scans_kept' in d}
        print(f'[live] epoch {self.epoch}: {self.pass_id} {end_reason}; wrote {display_path(path, self.root)}; scans kept {kept}; '
              f'sim {traj[-1, 0]:.2f} s in {wall:.1f} s active wall', flush=True)
        if rgb_errors:
            return path, f'{len(rgb_errors)} image error(s), pass written with completed=false; first: {rgb_errors[0]}'
        return path, None

    # ---- commands ------------------------------------------------------------------------------------------------
    def _apply(self, cmd) -> dict:
        new = next_state(self.state, cmd.cmd)               # raises CommandRejected before anything changes
        applied = {}
        if cmd.cmd == 'start':
            self._start_pass(save=bool(cmd.args.get('save', False)))
        elif cmd.cmd == 'pause':
            self.timeline.pause()
            self.rtf.reset()
        elif cmd.cmd == 'resume':
            self.pacer.reanchor()
            self.timeline.play()
        elif cmd.cmd == 'mission':
            applied.update(self._start_mission(save=bool(cmd.args.get('save', False))))
        elif cmd.cmd in ('reset', 'shutdown'):
            if self.state in (RUNNING, PAUSED):
                path, error = self._finish_pass(cmd.cmd)
                applied['saved'] = path is not None
                if path is not None:
                    applied['written'] = str(path)
                if error:
                    applied['error'] = error
            if self.mission is not None:
                applied['mission'] = self.mission.close()
                self.mission = None
                self.continuous_mission = False
                self._restore_view_after_mission()
            if cmd.cmd == 'reset':
                self.epoch += 1                             # new epoch: clean queues, no pass until start
                self.pass_id, self.pass_ = None, None
                self.rtf.reset()
                self._set_pose(self.plan.cart_x(0.0))
                self._publish_meta()
        elif cmd.cmd == 'speed':
            self.pacer.set_rate(cmd.args['rate'])
            applied['rate'] = cmd.args['rate']
        elif cmd.cmd == 'view':
            self.preset, self.free_cam = cmd.args['preset'], None
            self._set_pose(self.cart_x)
            applied['preset'] = self.preset
        elif cmd.cmd == 'camera':
            self.free_cam = {k: cmd.args[k] for k in ('eye', 'target', 'focal_mm')}
            self._set_pose(self.cart_x)
            applied['camera'] = dict(self.free_cam)
        self.state = new
        # A still render PAUSES the timeline, which is right when time is not advancing and fatal while
        # the robot is out: PhysX stops stepping and the gait freezes where it stood, permanently --
        # measured 2026-12-18, the robot stopped mid-transit after capturing both waypoints because the
        # view was being dragged, and physics_steps never moved again. MISSION is a state where time
        # advances, exactly like RUNNING, so it gets a moving frame rather than a still one.
        if new not in (RUNNING, MISSION, STOPPED) and cmd.cmd in ('reset', 'view', 'pause', 'camera'):
            drag = cmd.cmd == 'camera' and not cmd.args['settle']
            self._render_still(self.pc['free_camera']['drag_still_updates'] if drag else None)
        return applied

    def _handle(self, requests) -> None:
        if not requests:
            return
        with profiling.get().span('control', cat='sim', requests=len(requests)):
            self._handle_requests(requests)

    def _handle_requests(self, requests) -> None:
        sp = self.viewer.speed
        for req in requests:
            try:
                cmd = parse_command(req.msg, presets=self.pc['presets'], speed_choices=sp.choices,
                                    allow_unthrottled=sp.allow_unthrottled, allowed=COMMANDS,
                                    free_camera=self.free_limits)
            except CommandRejected as exc:
                rid = req.msg.get('id') if isinstance(req.msg, dict) else None
                req.reply(ack(None, ok=False, state=self.state, epoch=self.epoch, pass_id=self.pass_id, error=str(exc),
                              request_id=rid))
                continue
            try:
                applied = self._apply(cmd)
                error = applied.get('error')        # state changed, but writing the pass reported a failure
                req.reply(ack(cmd, ok=error is None, state=self.state, epoch=self.epoch, pass_id=self.pass_id,
                              applied=applied, error=error))
                if cmd.cmd != 'camera' or cmd.args['settle'] or error:     # drags send many; log only where they end
                    print(f'[live] {cmd.cmd} {cmd.args or ""} -> {self.state} (epoch {self.epoch}, {self.pass_id})'
                          f'{"; ERROR " + error if error else ""}', flush=True)
            except CommandRejected as exc:
                req.reply(ack(cmd, ok=False, state=self.state, epoch=self.epoch, pass_id=self.pass_id, error=str(exc)))
            except Exception as exc:  # noqa: BLE001 - report to the client; the simulator loop keeps running
                logger.exception('[live] command %s failed', cmd.cmd)
                req.reply(ack(cmd, ok=False, state=self.state, epoch=self.epoch, pass_id=self.pass_id,
                              error=f'{type(exc).__name__}: {exc}'))
            self._publish_status(force=True)

    def run(self) -> None:
        self.setup()
        try:
            while self.state != STOPPED:
                if self.state == MISSION:
                    self._handle(self.control.poll())
                    if self.state != MISSION:
                        continue
                    try:
                        self._step_mission()
                    except Exception as exc:  # noqa: BLE001 - end the mission, keep serving
                        logger.exception('[live] mission failed')
                        if self.mission is not None:
                            self.mission.close()
                            self.mission = None
                        self.continuous_mission = False
                        self._restore_view_after_mission()
                        self.state = next_state(self.state, MISSION_COMPLETE)
                        print(f'[live] mission ended by error: {exc}', flush=True)
                        self._publish_status(force=True)
                    self._publish_status()
                    continue
                if self.state == RUNNING:
                    self._handle(self.control.poll())
                    if self.state != RUNNING:
                        continue
                    try:
                        t_step = time.perf_counter()
                        self._step()
                        self.pass_['wall_step'] += time.perf_counter() - t_step
                    except Exception as exc:  # noqa: BLE001 - e.g. RGB capture failure: end this pass, keep serving
                        logger.exception('[live] %s: acquisition failed', self.pass_id)
                        _, error = self._finish_pass('error')
                        print(f'[live] {self.pass_id}: ended by error ({exc}); written incomplete'
                              f'{": " + error if error else ""}', flush=True)
                        self.state = next_state(self.state, PASS_COMPLETE)
                        self._publish_status(force=True)
                        continue
                    p = self.pass_
                    if p['updates'] >= p['n_updates'] and p['flush'] >= FLUSH_UPDATES:
                        _, error = self._finish_pass('completed')
                        if error:
                            print(f'[live] {self.pass_id}: pass written with errors: {error}', flush=True)
                        self.state = next_state(self.state, PASS_COMPLETE)
                        self._publish_status(force=True)
                        continue
                    delay = self.pacer.delay(self._sim_t(), time.perf_counter())
                    if delay > 0:
                        with profiling.get().span('pace_wait', cat='sim'):
                            requests = self.control.wait(delay)
                        self._handle(requests)
                    self._publish_status()
                else:
                    self._handle(self.control.wait(1.0 / self.viewer.status_hz))
                    self._publish_status()
        finally:
            self.close()

    def close(self) -> None:
        """Tear the session down. Safe to call with a pass still running, and never raises.

        The order matters and is not obvious. **Stop accepting work before stopping the workers**: a
        writer callback that fires while the scan worker is already closed submits into a dead queue, and
        a PNG sink drained while its producer still accepts frames waits for a frame that will never
        come. Measured 2026-12-20 while first running `tools/sim_probe.py --mode mission-short`: the
        probe raised mid-dispatch, this `close()` ran with a pass still open, and the process then hung
        in `app.close()` for EIGHT MINUTES -- the probe's own report had already been written 19 s in.

        Each step is also guarded on its own. A teardown that raises half-way leaves Kit with live
        callbacks into dead Python, which is the same hang by another route; and the thing worth
        preserving here is the result of the run, which has already been computed by the time anything
        in here runs.
        """
        cap = self.cap

        def _try(what: str, fn) -> None:
            try:
                fn()
            except Exception:  # noqa: BLE001 - a failed teardown step must not strand the rest
                logger.exception('[live] closing: %s failed; continuing teardown', what)

        # 1. Stop accepting: no more scans processed, written or published, and no more frames gated.
        cap.capturing = False
        cap.mission_mode = False
        for capture in (cap.rgb_capture, cap.thermal_capture):
            if capture is not None:
                capture.accepting = False
        _try('stopping the stream writer', lambda: cap.start_streaming(None))
        # 2. Stop the clock, so nothing new is rendered or delivered.
        _try('pausing the timeline', lambda: self.timeline.pause() if self.timeline.is_playing() else None)
        # 3. Drain the captures BEFORE the scan worker: stop() flushes their sinks, and a frame still in
        #    flight needs the rest of the machinery alive to land.
        for name, capture in (('RGB', cap.rgb_capture), ('thermal', cap.thermal_capture)):
            if capture is not None:
                _try(f'closing the {name} capture', capture.close)
        # 4. Now the worker, which has nothing left to be handed.
        if cap.scan_worker is not None:
            _try('closing the scan worker', cap.scan_worker.close)
        # 5. Channels last: the browser keeps its connection until there is nothing more to send.
        _try('closing the frame encoder', self.encoder.close)
        _try('closing the control channel', self.control.close)
        _try('closing the live publisher', self.publisher.close)
