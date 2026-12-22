"""Live simulation session (V1 live viewer): one Isaac Sim process, one stage, browser-controlled passes.

Needs a running SimulationApp: import only after sim.runtime.start_app() (sim/live.py does).

Everything a standalone capture does still happens per pass (same CaptureSession stage setup, sensors, return
processing and runs/<pass_id>/ output); in addition the session
  * renders the presentation camera (config/ui/presentation.yaml; never an instrument) every k timeline updates,
    JPEG-encodes it in a worker thread (bounded queue, oldest dropped) and publishes it on the live channel,
  * publishes status (state, epoch, sim time, measured real-time factor) at viewer.status_hz,
  * takes control commands (portal_core.live.control) between updates and acknowledges each one only after the state
    changed: start, pause, resume, reset, speed (requested sim rate cap), view (presentation preset), shutdown.

Passes are acquisition epochs on one continuous simulation clock (sim/acquisition/plan.py epoch_origin_ns; the clock
is sim/runtime.py sim_now): the timeline is paused, never stopped or rewound, between passes. Reset ends the current
pass (the data acquired so far is written, marked end_reason=reset) and starts a new epoch with clean queues. Nothing
is saved back to the scene file.
"""
from __future__ import annotations

import logging
import time
import uuid
from pathlib import Path

import numpy as np
import omni.replicator.core as rep
import omni.timeline
from pxr import Gf, Usd, UsdGeom

from portal_core import LivePublisher, RunWriter, profiling
from portal_core.runs.writer import new_pass_id
from portal_core.config import Config, display_path
from portal_core.live.control import (COMMANDS, ControlServer, IDLE, MISSION, MISSION_COMPLETE,
                                      PASS_COMPLETE, Pacer, RUNNING, STOPPED, frame_every_updates,
                                      free_camera_limits, next_state)
from portal_core.live.metrics import RtfMeter
from portal_core.profiling import live_stats
from portal_core.robot.trigger import MISSION_DIR, MISSION_FILE
from portal_core.sensors.thermal import preview_streams
from sim import runtime as sim_runtime
from sim.acquisition.lidar.returns import ReturnProcessor
from sim.acquisition.plan import FLUSH_UPDATES, epoch_origin_ns, epoch_updates, rebase_scan
from sim.acquisition.session import CaptureSession, matrix_col
from sim.liveview import manifest as live_manifest
from sim.liveview.commands import CommandDispatcher
from sim.liveview.frame_encoder import FrameEncoder
from sim.liveview.mission_coordinator import MissionCoordinator
from sim.liveview.presentation import PresentationController
from sim.liveview.recording import LiveRecordingController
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
        # A dispatch asked for while the cart was still inside its window: {'save': bool}, or None.
        # See _mission (sim/liveview/commands.py) for why it waits, and _dispatch_pending_mission for
        # where it is honoured [USER 2026-12-20, plan A].
        self.pending_mission: dict | None = None
        # What the orchestrator needs to know about the current pass, published in every status as a level
        # (not an edge), so a status lost on the way changes nothing: the pass, when the cart parked, when
        # the window closed and what it covered, and how many missions have come home (with the last one's
        # summary). The orchestrator lives in the backend (orchestration/); the simulator only reports.
        self.lifecycle: dict | None = None
        self._preset_before_mission = None    # the operator's view, restored when the robot comes home
        # Has timeline.play() ever been called in this process. A dispatch needs it: the robot's
        # articulation gets its physics tensor views from play(), and spawning against a timeline that
        # never ran raises "Instance's physics tensor entity is not valid" (measured 2026-12-18).
        self.timeline_has_played = False
        self.physics_dt: float | None = None  # the step of the session's one PhysicsScene, authored by setup()
        self._robot_ctx = None
        self.generation = uuid.uuid4().hex[:12]              # this simulator session (acquisition identity)
        self.preset = self.pc['default_preset']
        self.free_cam = None                                 # dict(eye, target, focal_mm) while a free view is active
        self.free_limits = free_camera_limits(self.pc['free_camera'])
        self.pacer = Pacer(None)
        self.rtf = RtfMeter(self.viewer.rtf_window_s)
        # The operator's camera, which is not one of the nine instruments
        # (sim/liveview/presentation.py).
        self.presentation = PresentationController(self)
        # Dispatching the robot and folding what it recorded back into this pass
        # (sim/liveview/mission_coordinator.py).
        self.missions = MissionCoordinator(self)
        # Operator commands: the table of what each one does, and the parse/apply/ack/log sequence
        # around it (sim/liveview/commands.py). Holds no state -- this session remains the one place
        # state, epoch and pass_id live.
        self.commands = CommandDispatcher(self, commands=COMMANDS, presets=self.pc['presets'],
                                          free_limits=self.free_limits)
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
        from sim.scene_builder.robot.physics_stage import build_physics_scene
        self.docked_robot = DockedRobotHold(stage, cap.paths.robot)
        self.docked_robot.hold()
        # The session's one PhysicsScene, before the first play() and never touched again -- not by a robot
        # dispatch either (sim/liveview/physics_lifecycle.py). It sets the rate of the physics clock every
        # event time is read on (sim/runtime.py sim_now).
        self.physics_dt = build_physics_scene(stage, self.cfg, cap.paths)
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
        if cap.acoustic_wanted():
            cap.acoustic_capture = cap.make_acoustic(stage)
            cap.acoustic_capture.metadata(self.devices, self.calibration)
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
        return dict(unit='s', dtype='float64', clock='physics', physics_dt_s=self.physics_dt,
                    origin='acquisition epoch start (first LiDAR scan boundary after the start command)',
                    lidar_clock='GMO timestampNs + timeOffsetNs minus lidar_clock_origin_ns', lidar_clock_origin_ns=origin_ns,
                    clock_origin_s=origin_ns * 1e-9, timeline_update_s=self.plan.dt,
                    timecodes_per_second=self.cap.tcps)

    def _view_name(self) -> str:
        return self.presentation.view_name()

    def _presentation_camera(self) -> dict:
        return self.presentation.camera()

    def _publish_meta(self) -> None:
        p = self.pass_
        streams = preview_streams(self.devices)          # thermal: preview_hz actually delivered (review M3 r1)
        streams['presentation'] = dict(kind='presentation', instrument=False, resolution=list(self.pc['resolution']),
                                       frames_per_sim_s=self.plan.updates_hz / self.frame_every,
                                       jpeg_quality=self.pc['jpeg_quality'], presets=list(self.pc['presets']),
                                       camera=self._presentation_camera(),
                                       preset_cameras=self.presentation.preset_cameras())
        self.publisher.set_meta(dict(pass_id=self.pass_id, time_base=self._time_base(p['origin_ns']) if p else None,
                                     calibration=self.calibration, devices=self.devices, streams=streams,
                                     software=dict(generator=GENERATOR)), epoch=self.epoch, generation=self.generation)

    # ---- helpers -------------------------------------------------------------------------------------------------
    def _set_pose(self, x: float) -> None:
        """Move the cart to x and place the presentation camera for it, in one session-layer edit."""
        with Usd.EditContext(self.stage, self.session_layer):
            self.cart_tr.Set(Gf.Vec3d(x, 0, 0))
            self.presentation.set_pose(x)
        self.cart_x = x

    def _robot_xyz(self):
        return self.presentation.robot_xyz()

    def _sim_t(self) -> float | None:
        if self.pass_ is None:
            return None
        return sim_runtime.sim_now() - self.pass_['origin_ns'] * 1e-9

    def _grab_frame(self, playing: bool = False) -> None:
        self.presentation.grab_frame(playing)

    def _presentation_t(self, playing: bool) -> float | None:
        return self.presentation.frame_time(playing)

    def _render_still(self, updates: int | None = None) -> None:
        """Render the presentation view without moving time (sim/liveview/presentation.py).

        Never while the robot is out: pausing the timeline stops PhysX and the gait does not recover.
        The controller refuses on its own as well.
        """
        self.presentation.render_still(updates)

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
        return dict(mission=mission, lifecycle=self.lifecycle,
                    state=self.state, epoch=self.epoch, generation=self.generation, pass_id=self.pass_id, sim_t=self._sim_t(),
                    rtf_measured=self.rtf.value(), rtf_window_s=self.rtf.span_s(), requested_rate=self.pacer.rate,
                    preset=self._view_name(), camera=self._presentation_camera(),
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
        now_s = sim_runtime.sim_now()
        origin = epoch_origin_ns(now_s, self.period_ns)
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
        self.pending_mission = None        # a queue belongs to the pass it was asked for, never the next
        self.lifecycle = dict(pass_id=self.pass_id, epoch=self.epoch, cart_stopped_t=None, window_closed_t=None,
                              coverage=None, missions_finished=0, last_mission=None)
        self.pass_ = dict(origin_ns=origin, writer=writer, traj=[], updates=0, flush=0, wall_active=0.0, wall_step=0.0,
                          n_updates=epoch_updates(self.plan, now_s, origin),
                          started_wall=time.time(), frames0=self.frames_rendered, encode_dropped0=self.encoder.dropped,
                          live_dropped0=dict(self.publisher.dropped_by_kind))
        cap.origin_ns, cap.published = origin, {}
        self._unseal_recording()           # a new pass records again, whatever the last one sealed
        cap.reset_step_time()
        # Write each scan as it arrives rather than holding every one to the end of the pass. A pass that
        # carries a robot dispatch runs for minutes and keeps over a thousand scans a side; written in a
        # block at the end that cost over five minutes with the session unresponsive (measured
        # 2026-12-18, pass_20261218_192540: 1270 scans a side). Nothing to stream when the pass is not
        # being saved -- there is no writer and no directory.
        cap.start_streaming(writer, self.devices)
        if cap.rgb_capture is not None:
            cap.rgb_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation, epoch=self.epoch,
                                  publisher=self.publisher, pass_id=self.pass_id)
        if cap.thermal_capture is not None:
            cap.thermal_capture.start(writer, origin_s=origin * 1e-9, generation=self.generation, epoch=self.epoch,
                                      publisher=self.publisher, defects=cap.cap['pass']['defects'],
                                      pass_id=self.pass_id)
        if cap.acoustic_capture is not None:
            cap.acoustic_capture.start(writer, generation=self.generation, epoch=self.epoch, publisher=self.publisher,
                                       sound_defects=cap.cap['pass']['sound_defects'], pass_id=self.pass_id)
        self._set_pose(self.plan.cart_x(self._sim_t() + self.plan.dt))
        self._publish_meta()
        cap.capturing = True
        self.rtf.reset()
        self.pacer.reanchor()
        self.timeline.play()
        self.timeline_has_played = True
        profiling.get().mark('pass_start', cat='sim', pass_id=self.pass_id, epoch=self.epoch, mode='live')
        print(f'[live] epoch {self.epoch}: {self.pass_id} started, origin {origin * 1e-9:.3f} s simulation clock', flush=True)

    def cart_window_open(self) -> bool:
        """Is a pass running with the cart still inside its planned window.

        The test a dispatch is queued on [USER 2026-12-20, plan A]. False once the window has closed --
        during the flush updates, and for a mission dispatched after the pass -- so those dispatch at
        once, exactly as they did before.
        """
        p = self.pass_
        return (self.state == RUNNING and p is not None
                and not self.mission_running() and p['updates'] < p['n_updates'])

    def mission_running(self) -> bool:
        return self.mission is not None

    def queue_mission(self, *, save: bool, waypoints: list[str] | None = None) -> dict:
        """Hold a dispatch until the cart's window closes. Asking twice changes nothing but `save`.

        Idempotent rather than rejected: the orchestrator only dispatches after the window closes, but an
        operator or a test may still ask mid-window, twice. A second ack saying `queued` is the honest
        answer to a second request that will produce exactly one robot.
        """
        already = self.pending_mission is not None
        self.pending_mission = dict(save=save, waypoints=waypoints)
        p = self.pass_
        remaining = max(0, p['n_updates'] - p['updates']) if p is not None else 0
        print(f'[live] mission queued: the cart has {remaining} updates left in its window; '
              f'the robot goes out when it closes (saving={save})', flush=True)
        return dict(queued=True, already_queued=already, pass_id=self.pass_id,
                    updates_remaining=remaining)

    def _dispatch_pending_mission(self) -> None:
        """The cart's window has closed: seal the gantry and send the robot, inside this same pass.

        Called from the loop the update the window closes, before the pass can be finished. Seals here
        rather than in start_capture: the seal must happen whether or not the dispatch then succeeds,
        and a dispatch that raises must not leave the session recording a parked cart.
        """
        pending, self.pending_mission = self.pending_mission, None
        self._close_window()
        try:
            self._start_mission(save=bool(pending.get('save')), waypoints=pending.get('waypoints'))
        except Exception as exc:  # noqa: BLE001 - the pass is intact; finish it the ordinary way
            logger.exception('[live] the queued dispatch failed')
            print(f'[live] {self.pass_id}: queued dispatch failed ({exc}); the pass finishes without it',
                  flush=True)
            return
        self.state = next_state(self.state, 'mission')
        print(f'[live] {self.pass_id}: cart window closed; the queued robot is on its way', flush=True)

    def _start_mission(self, *, save: bool, waypoints: list[str] | None = None) -> dict:
        """Dispatch the inspection robot (sim/liveview/mission_coordinator.py holds the whole sequence)."""
        return self.missions.start(save=save, waypoints=waypoints)

    def _switch_to_robot_view(self) -> None:
        self.missions.switch_to_robot_view()

    def _restore_view_after_mission(self) -> None:
        self.missions.restore_view_after_mission()

    def _start_mission_capture(self, *, save: bool) -> None:
        self.missions.start_capture(save=save)

    def _mission_raycast(self):
        return self.missions.mission_raycast()

    def _step_mission(self) -> None:
        self.missions.step()

    def _finish_mission_capture(self) -> dict:
        return self.missions.finish_capture()

    def _step(self) -> None:
        """One timeline update of the running pass."""
        with profiling.get().span('step', cat='sim') as span:
            self._step_body(span)

    def _step_body(self, span) -> None:
        p, plan, prof = self.pass_, self.plan, profiling.get()
        if p['updates'] < p['n_updates']:
            with prof.span('pose', cat='sim'):
                t_next = self._sim_t() + plan.dt
                self._set_pose(plan.cart_x(t_next))
        t0 = time.perf_counter()
        self.cap.timed_update(self.app.update)
        p['wall_active'] += time.perf_counter() - t0
        sim_t = self._sim_t()
        span.set(sim_t=sim_t)
        self._note_cart(sim_t)
        if p['updates'] < p['n_updates']:
            p['traj'].append((sim_t, self.cart_x))
            p['updates'] += 1
        else:
            p['flush'] += 1
            self._close_window()
        self.rtf.add(sim_t, time.perf_counter())
        if (p['updates'] + p['flush']) % self.frame_every == 0:
            t1 = time.perf_counter()
            self._grab_frame(playing=True)
            self.cap.step_time['presentation_s'] += time.perf_counter() - t1

    def _note_cart(self, sim_t: float | None) -> None:
        """Record when the cart reached its parking position (the plan's end, x_end) on the pass clock."""
        lc = self.lifecycle
        if lc is not None and lc['cart_stopped_t'] is None and sim_t is not None and sim_t >= self.plan.t_move1:
            lc['cart_stopped_t'] = float(sim_t)

    def _close_window(self) -> None:
        """The cart's window is over: seal the gantry and record the moment and what the window covered.

        Recorded whether or not sealing is configured (capture.seal.enabled): the orchestrator waits on the
        window, not on the seal. Idempotent, like the seal it wraps.
        """
        lc = self.lifecycle
        if lc is not None and lc['window_closed_t'] is None:
            lc['window_closed_t'] = self._sim_t()
            lc['coverage'] = dict(scans_published=dict(self.cap.published))
        self._seal_recording('the cart finished its window')

    def _note_mission(self, summary: dict) -> None:
        """A mission came home (or ended by error). The count is the level the orchestrator compares."""
        lc = self.lifecycle
        if lc is None:
            return
        lc['missions_finished'] += 1
        lc['last_mission'] = {k: summary.get(k) for k in ('finished', 'failure', 'outcomes', 'captures', 'saved')}
        acq = summary.get('acquisition') or {}
        lc['last_mission']['acquisition_errors'] = list(acq.get('errors') or []) + ([acq['error']] if acq.get('error') else [])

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
            for capture in (self.cap.rgb_capture, self.cap.thermal_capture, self.cap.acoustic_capture):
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
            for name, capture in (('RGB', self.cap.rgb_capture), ('thermal', self.cap.thermal_capture),
                                  ('acoustic', self.cap.acoustic_capture)):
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
        writer = p['writer']
        rgb_errors = []
        if cap.scan_worker is not None:
            cap.scan_worker.drain()                # every queued scan processed (and published) before writing
        if cap.rgb_capture is not None:
            cap.rgb_capture.stop()                 # drain PNG and flush live JPEG before the index is written
        if cap.thermal_capture is not None:
            cap.thermal_capture.stop()
        if cap.acoustic_capture is not None:
            cap.acoustic_capture.stop()
        streams, diagnostics = cap._write_scans(writer, self.sensors, self.devices)
        if cap.rgb_capture is not None:
            rgb_errors = cap.rgb_capture.finish(streams, diagnostics)
        if cap.thermal_capture is not None:
            rgb_errors += cap.thermal_capture.finish(streams, diagnostics)
        if cap.acoustic_capture is not None:
            rgb_errors += cap.acoustic_capture.finish(streams, diagnostics)
        traj = np.asarray(p['traj']) if p['traj'] else np.zeros((1, 2))
        writer.write_cart_trajectory(live_manifest.trajectory_csv(traj))
        wall = max(p['wall_active'], 1e-9)
        live_dropped = {k: v - p['live_dropped0'][k] for k, v in self.publisher.dropped_by_kind.items()}   # this pass
        manifest = cap._manifest(writer, self._time_base(p['origin_ns']), streams, self.calibration, self.devices,
                                 diagnostics, self.hidden, traj, wall, p['updates'], live_dropped['scan'])
        manifest['software']['generator'] = GENERATOR
        # What only a live session knows, on top of what every pass records (sim/liveview/manifest.py).
        manifest['capture_diagnostics'].update(live_manifest.live_diagnostics(
            end_reason=end_reason, epoch=self.epoch, generation=self.generation, live_dropped=live_dropped,
            presentation_frames=self.frames_rendered - p['frames0'],
            presentation_dropped=self.encoder.dropped - p['encode_dropped0'],
            sealed=cap.sealed, sealed_scans=cap.sealed_scans, seal_status=self.recording.status()))
        if rgb_errors:
            manifest['capture_diagnostics'].update(completed=False, rgb_errors=rgb_errors)
        step_wall = max(p['wall_step'], 1e-9)
        manifest['capture_diagnostics'].update(live_manifest.step_timing(
            loop_timing=cap.loop_timing(step_wall), step_wall_s=step_wall, sim_s=traj[-1, 0]))
        if self.last_mission_summary is not None:
            manifest['robot'] = live_manifest.robot_block(
                self.last_mission_summary,
                record_exists=(writer.dir / MISSION_DIR / MISSION_FILE).exists())
            self.last_mission_summary = None
        path = writer.finish(manifest)
        cap.start_streaming(None)                  # this pass is written; the next one arms its own
        kept = {s: d['scans_kept'] for s, d in diagnostics.items() if 'scans_kept' in d}
        print(f'[live] epoch {self.epoch}: {self.pass_id} {end_reason}; wrote {display_path(path, self.root)}; scans kept {kept}; '
              f'sim {traj[-1, 0]:.2f} s in {wall:.1f} s active wall', flush=True)
        if rgb_errors:
            return path, f'{len(rgb_errors)} instrument error(s), pass written with completed=false; first: {rgb_errors[0]}'
        return path, None

    # ---- commands ------------------------------------------------------------------------------------------------
    def _apply(self, cmd) -> dict:
        """Apply one parsed command (sim/liveview/commands.py holds the table and the still-render rule)."""
        return self.commands.apply(cmd)

    def _handle(self, requests) -> None:
        if not requests:
            return
        with profiling.get().span('control', cat='sim', requests=len(requests)):
            self.commands.handle(requests)

    def run(self) -> None:
        self.setup()
        try:
            while self.state != STOPPED:
                if self.state == MISSION:
                    self._handle(self.control.poll())
                    if self.state != MISSION:
                        continue
                    try:
                        # Timed exactly like a RUNNING step: `cap.step_time` accumulates on every
                        # `cap.timed_update`, and the mission does one per step (mission_coordinator.step).
                        # Leaving this out made `step_wall_time_s` cover only the cart's window while the
                        # per-update averages covered the whole dispatch, so `other_ms_per_update` came out
                        # at -742 ms on pass_20261220_132624 [USER 2026-12-20].
                        t_step = time.perf_counter()
                        self._step_mission()
                        if self.pass_ is not None:
                            self.pass_['wall_step'] += time.perf_counter() - t_step
                    except Exception as exc:  # noqa: BLE001 - end the mission, keep serving
                        logger.exception('[live] mission failed')
                        if self.mission is not None:
                            self.mission.close()
                            self.mission = None
                        self._note_mission(dict(finished=False, failure=f'mission ended by error: {exc}'))
                        self.continuous_mission = False
                        self._restore_view_after_mission()
                        self.missions.release_timeline()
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
                    # The window has just closed and a dispatch was queued while it was open: seal and
                    # send the robot now, before the pass can be finished, so the whole demonstration
                    # still lands in one pass [USER 2026-12-20, plan A].
                    if self.pending_mission is not None and p['updates'] >= p['n_updates']:
                        self._dispatch_pending_mission()
                        self._publish_status(force=True)
                        continue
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
        for capture in (cap.rgb_capture, cap.thermal_capture, cap.acoustic_capture):
            if capture is not None:
                capture.accepting = False
        _try('stopping the stream writer', lambda: cap.start_streaming(None))
        # 2. Stop the clock, so nothing new is rendered or delivered.
        _try('pausing the timeline', lambda: self.timeline.pause() if self.timeline.is_playing() else None)
        # 3. Drain the captures BEFORE the scan worker: stop() flushes their sinks, and a frame still in
        #    flight needs the rest of the machinery alive to land.
        for name, capture in (('RGB', cap.rgb_capture), ('thermal', cap.thermal_capture),
                              ('acoustic', cap.acoustic_capture)):
            if capture is not None:
                _try(f'closing the {name} capture', capture.close)
        # 4. Now the worker, which has nothing left to be handed.
        if cap.scan_worker is not None:
            _try('closing the scan worker', cap.scan_worker.close)
        # 5. Channels last: the browser keeps its connection until there is nothing more to send.
        _try('closing the frame encoder', self.encoder.close)
        _try('closing the control channel', self.control.close)
        _try('closing the live publisher', self.publisher.close)
