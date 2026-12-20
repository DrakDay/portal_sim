"""Single Pass capture session (audit A4): one CaptureSession per pass, no module-level state.

Needs a running SimulationApp: import this module only after sim.runtime.start_app() (sim/capture.py does).
The session owns everything the replicator writer callbacks and the post-processing share: the pass plan, the
return processor (3DGS re-cast, range noise; sim/acquisition/lidar/returns.py) and the optional live publisher. Each ScanWriter
gets its session as an init argument.
"""
from __future__ import annotations

import logging
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import omni.timeline
from pxr import Gf, Usd, UsdGeom

from portal_core import LIDAR_DTYPE, LivePublisher, RunWriter, profiling
from portal_core.provenance import SHORT, file_sha256
from portal_core.config import Config, display_path
from sim import runtime as sim_runtime
from portal_core.sensors.thermal import preview_streams
from sim.acquisition.plan import PassPlan, drive_pass, rgb_acquisition_enabled, thermal_acquisition_enabled
from sim.acquisition.lidar import scan_writing
from sim.acquisition.lidar.capture import LidarCapture
from sim.acquisition.lidar.returns import BodyContext, RaycastContext, ReturnProcessor, body_occluder_ids
from sim.acquisition.lidar.rtx_attributes import rtx_range_attributes
from sim.scene_builder.authoring.prim_paths import ScenePaths

logger = logging.getLogger(__name__)

GENERATOR = 'sim/capture.py'


def _hide(stage, layer, prim) -> None:
    with Usd.EditContext(stage, layer):
        UsdGeom.Imageable(prim).MakeInvisible()


def matrix_col(prim) -> list:
    """Sensor -> portal (world) 4x4 in column-vector convention."""
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.asarray(m, float).T.round(9).tolist()


class CaptureSession:
    """One pass: stage setup, sensors, timeline loop, return processing, runs/<pass_id>/ output."""

    def __init__(self, app, config: Config, root: Path, *, live: bool = False):
        self.app, self.config, self.root, self.live = app, config, Path(root), live
        self.cfg = cfg = config.as_dict()
        self.cap, self.lidar_cfg, self.scene_cfg = cfg['capture'], cfg['sensors']['lidar'], cfg['scene']
        # Resolved RTX attributes are part of the recorded configuration (manifest resolved_config).
        self.lidar_cfg['sim_attribute_overrides'] = rtx_range_attributes(self.lidar_cfg['sim_min_range_m'])
        self.paths = ScenePaths.from_config(self.scene_cfg['paths'])
        # LiDAR instrument per capture side (sensors.yaml instances): prim id and frame_id.
        self.lidar_ids = {i['side']: i for i in cfg['sensors']['instances'] if i['type'] == 'lidar'}
        # The LiDARs themselves, once the stage is open (run() builds them). Named here, without a stage,
        # so every stream name is available from construction: self.lidar.stream(side) is the one answer
        # to "what is this side's stream called", and it must not depend on the sensors existing yet.
        self.lidar = LidarCapture(None, cfg, self.paths, self.lidar_ids, self.cap['lidar'], self.lidar_cfg)
        self.plan = PassPlan.from_config(self.cap)
        self.period_ns: int | None = None
        self.returns: ReturnProcessor | None = None
        self.publisher: LivePublisher | None = None
        self.generation = uuid.uuid4().hex[:12]
        self.rgb_capture = None
        self.thermal_capture = None
        self.render_latency: dict | None = None         # measured per run (sim/acquisition/render_latency.py)
        self.render_latency_s = 0.0                     # writer-path latency applied to RTX samples (0 until measured)
        self.probe = None
        self._probe_step = None                         # (update index, absolute state time) of the last pose set
        self._hide_cart = None
        self.origin_ns = 0                              # live: epoch origin of the running pass (sim/liveview/session.py)
        from sim.acquisition.lidar.worker import ScanWorker
        self.scan_worker = ScanWorker(self.cap['lidar']['processing_queue']) if self.cap['lidar']['processing_queue'] else None
        # Incremental recording: when set, each scan is written as it arrives instead of being held to
        # the end of the pass (see on_scan). None keeps the original behaviour, which every caller that
        # does not stream still relies on.
        self.stream_writer: RunWriter | None = None
        self._scan_period_ns: dict[str, int] = {}     # stream -> scan period (ns), for a scan's end time
        self._stream_acc: dict[str, dict] = {}        # per-stream counters built while streaming
        self._stream_hits: dict[str, int] = {}        # hit label -> index, shared by every streamed scan
        self.stream_errors = 0
        self.reset_step_time()

    def start_streaming(self, writer: RunWriter | None, devices: dict | None = None) -> None:
        """Write scans as they arrive, into `writer`. None stops streaming (scans are held again).

        `devices` supplies each stream's scan period, which a scan's end time needs; it must be given
        when streaming starts, because a streamed scan is written long before _write_scans runs.
        """
        self.stream_writer = writer
        self._stream_acc = {}
        self._stream_hits = scan_writing.new_hit_table()
        self.stream_errors = 0
        if devices:
            self._scan_period_ns = {s: d['scan_period_ns'] for s, d in devices.items()
                                    if str(s).startswith('lidar_') and 'scan_period_ns' in d}

    # ---- writer callback -------------------------------------------------------------------------------------------
    def keeps_scan(self, sc: dict) -> bool:
        """Whether this scan belongs to the recording: inside the cart's planned window.

        Overridden by the live session, where a dispatched robot extends a recording past that window:
        the mission has no plan window of its own (the robot walks until its state machine ends), and
        every instrument must keep recording through it (the user's requirement, 2026-12-18). Both the
        per-scan processing above and the write below ask this, so the two cannot disagree -- they did,
        and mission-period scans were delivered but never processed or written (measured 2026-12-18:
        pass_20261218_191159 kept 33 scans a side, all of them the cart's).
        """
        return self.plan.in_window(sc['ts_ns'], self.period_ns)

    def processes_scan(self, sc: dict) -> bool:
        """Whether this scan's returns are computed at all, which is what the live point cloud is made of.

        Separate from `keeps_scan` because the two questions came apart [USER 2026-12-20]: a sealed
        recording stops writing scans to disk but must GO ON publishing them, so the browser's 3-D view
        still shows the robot walking. Here they are the same question -- an offline pass has no viewer
        to feed and computing returns it will not write is wasted work. The live session overrides it.
        """
        return self.keeps_scan(sc)

    def on_scan(self, side: str, sc: dict, stable_ids: dict) -> None:
        """Called by ScanWriter for each delivered scan: process returns once and publish to the live channel, inline or
        on the scan worker (capture.lidar.processing_queue; same order, so the same points and random numbers).

        A scan is also WRITTEN here when the session is recording incrementally (`stream_writer` set): its
        .npy and its truth hits go to disk as soon as its returns exist, and its raw arrays are dropped.
        A recording that holds every scan to the end costs time and memory in proportion to its length,
        which a mission makes long: measured 2026-12-18, a pass that recorded a whole dispatch kept 1270
        scans a side and spent over five minutes writing them after the robot was already home, with the
        session unresponsive throughout. Written per scan that cost is paid while the simulation runs.
        """
        in_window = self.keeps_scan(sc)
        process = in_window or self.processes_scan(sc)
        returns, publisher, period_ns, ids = self.returns, self.publisher, self.period_ns, dict(stable_ids)
        prof = profiling.get()
        t_submit = prof.now_ns()
        queued = self.scan_worker is not None and self.scan_worker.thread is not None

        def task():
            if queued and prof.enabled:
                prof.interval('lidar.queue_wait', t_submit, cat='sim', side=side)
            if process:
                t0 = time.perf_counter()
                with prof.span('lidar.returns', cat='sim', side=side):
                    sc['final'] = returns(sc, side, ids)              # once; reused when writing files
                self.step_time['lidar_returns_s'] += time.perf_counter() - t0
                self.step_time['lidar_scans'] += 1
            if publisher is not None and 'final' in sc:
                pts = sc['final'][0]
                t_start = sc['ts_ns'] * 1e-9 - sc.get('render_latency_s', 0.0)   # render-state time
                with prof.span('lidar.publish', cat='sim', side=side):
                    publisher.publish_scan(self.lidar.stream(side),
                                           dict(t_start=t_start, t_end=t_start + period_ns * 1e-9,
                                                ts_ns=sc['ts_ns'], points=int(len(pts))), pts)
            if self.stream_writer is not None:
                self._stream_scan(side, sc, in_window)
        if self.scan_worker is None:
            task()
        else:
            self.scan_worker.submit(task)

    def _stream_scan(self, side: str, sc: dict, in_window: bool) -> None:
        """Write one scan to disk now and release its arrays. Never raises: a pass must survive a bad scan.

        Runs on the scan worker when there is one, so it is serialised with the returns of the same
        stream and never two writes of one stream at a time. The per-stream accumulators it feeds are
        what `_write_scans` turns into the manifest, so a streamed pass and a held one describe
        themselves identically.
        """
        stream = self.lidar.stream(side)
        acc = self._stream_acc.setdefault(stream, scan_writing.new_accumulator())
        acc['received'] += 1
        scan_writing.record_delivery_lag(acc, sc)
        try:
            if not in_window or 'final' not in sc:
                acc['dropped'] += 1
                return
            self._write_one_scan(self.stream_writer, stream, side, sc, acc)
            acc['kept'] += 1
        except Exception:  # noqa: BLE001 - one bad scan must not end the pass
            self.stream_errors += 1
            logger.exception('writing %s scan at ts_ns=%s failed; the pass continues', stream, sc.get('ts_ns'))
        finally:
            # The arrays are on disk (or lost with the error); holding them would defeat the point.
            scan_writing.release_arrays(sc)

    # ---- stage setup -----------------------------------------------------------------------------------------------
    def _describe_devices(self) -> tuple[dict, dict]:
        """Observation metadata known before acquisition (also the live channel's meta message)."""
        devices, calibration = {}, {}
        self.lidar.describe_devices(devices, calibration, matrix_col)
        return devices, calibration

    def _raycast_context(self, stage, calibration: dict) -> RaycastContext | None:
        """3DGS re-cast against the LiDAR-visible meshes (capture.yaml gs_returns: replace), else None."""
        cap_lidar, plan = self.cap['lidar'], self.plan
        if cap_lidar['gs_returns'] != 'replace':
            return None
        from sim.acquisition.lidar.raycast import SceneRaycaster  # warp: only needed for the re-cast
        cart_on = plan.cart_present
        # The inspection robot stands at its dock through a pass, so its geometry belongs with the static
        # meshes -- the user asked that every sensor be able to see it, and the cameras already do. Its
        # meshes have to be named outright: they hang off `over` prototypes USD composes by path but does
        # not enumerate, so the ordinary root walk finds nothing (measured 2026-12-18, 0 triangles).
        #
        # This is only right while the robot is still, which it is through a pass. Once it walks, the
        # mission builds its own context with the same meshes as a POSED BODY instead, placed per ray
        # from the pose it records each update (sim/liveview/session.py _mission_raycast).
        robot_paths = []
        robot_cfg = self.config.robot
        if robot_cfg.enabled:
            from sim.scene_builder.robot.robot_assets import robot_visual_paths
            root = self.paths.robot_body()
            robot_paths = [root + sub for sub in
                           robot_visual_paths(self.config.resources.repo / robot_cfg.asset)]
        rc = SceneRaycaster(stage, cap_lidar['replace_static_roots'], self.paths.cart_component if cart_on else None,
                            plan.cart_x(0.0), device=self.config.runtime.gpu_device,
                            static_paths_extra=robot_paths)
        ctx = RaycastContext(raycaster=rc, sensor_pose=self.lidar.sensor_pose(calibration),
                             cart_x=plan.cart_x_array if cart_on else None, far_m=self.lidar.far_m())
        print(f"[capture] 3DGS returns re-cast against {rc.static.n} static + {rc.cart.n} cart triangles "
              f"({len(rc.static_paths)} static prims"
              + (f", {len(robot_paths)} of them the robot" if robot_paths else "") + ")", flush=True)
        return ctx

    def _body_context(self, stage, calibration: dict) -> BodyContext | None:
        """capture.yaml lidar_bodies: only_self -> per LiDAR, the bodies of the other LiDARs (housing + os0 mesh)."""
        if self.cap['lidar']['lidar_bodies'] != 'only_self':
            return None
        from sim.acquisition.lidar.raycast import BodyOccluders  # warp
        # Every assembled LiDAR body counts, also one whose side is not captured in this pass (its housing box is in the
        # stage; its OS0 model exists only when that LiDAR is created).
        ids = body_occluder_ids({side: self.lidar.stream(side) for side in self.lidar.sensors},
                                [i['id'] for i in self.lidar_ids.values()], self.cap['lidar']['lidar_bodies'])
        roots = {side: [self.paths.sensor(i) for i in others] for side, others in ids.items()}
        occ = BodyOccluders(stage, roots, device=self.config.runtime.gpu_device)
        for side, info in occ.summary().items():
            print(f"[capture] {self.lidar.stream(side)} sees other LiDAR bodies: "
                  f"{info['triangles']} triangles ({info['prims']})", flush=True)
        return BodyContext(occluders=occ, sensor_pose=self.lidar.sensor_pose(calibration),
                           far_m=self.lidar.far_m())

    def _open_live(self) -> LivePublisher:
        """Open the live channel; the session publishes to it from the writer callbacks (drive_pass closes it)."""
        lv = self.config.runtime.live
        self.publisher = LivePublisher(lv.host, lv.port, lv.queue_scans, settings=lv)
        return self.publisher

    def _prepare_live(self, publisher: LivePublisher, writer: RunWriter, time_base: dict, calibration: dict, devices: dict) -> None:
        lv = self.config.runtime.live
        publisher.set_meta(dict(pass_id=writer.pass_id, time_base=time_base, calibration=calibration, devices=devices,
                                streams=preview_streams(devices)),
                           epoch=1, generation=self.generation)
        print(f"[capture] live channel {lv.host}:{lv.port} ({writer.pass_id}); waiting up to {lv.wait_subscriber_s} s", flush=True)
        print(f"[capture] subscriber connected: {publisher.wait_for_subscriber(lv.wait_subscriber_s)}", flush=True)
        if self.rgb_capture is not None:
            self.rgb_capture.set_publisher(publisher)
        if self.thermal_capture is not None:
            self.thermal_capture.publisher = publisher

    # ---- the pass --------------------------------------------------------------------------------------------------
    def run(self) -> Path:
        app, plan, cap, scene_cfg, paths = self.app, self.plan, self.cap, self.scene_cfg, self.paths
        dt = plan.dt
        stage = sim_runtime.open_stage(app, self.root / scene_cfg['output'],
                                       warmup_updates=scene_cfg['stage_load']['warmup_updates'],
                                       timeout_s=scene_cfg['stage_load']['timeout_s'])
        tcps = stage.GetTimeCodesPerSecond()
        session_layer = stage.GetSessionLayer()
        from sim.scene_builder.robot.hold import DockedRobotHold
        docked_robot = DockedRobotHold(stage, paths.robot)
        docked_robot.hold()
        with Usd.EditContext(stage, session_layer):
            cart = stage.GetPrimAtPath(paths.cart)
            tr = cart.GetAttribute('xformOp:translate')
            # Pose is set explicitly before every update (default value, session layer). USD time samples authored
            # after stage load are not picked up by the renderer (2026-12-11: LiDAR saw the cart frozen at x_start).
            tr.Set(Gf.Vec3d(plan.cart_x(0.0), 0, 0))
            if not plan.cart_present:
                if cap['render_latency']['enabled']:
                    # empty pass: the warm-up latency probe needs the cart; hidden as soon as it is measured (before
                    # the acquisition window, render latency included)
                    self._hide_cart = lambda: _hide(stage, session_layer, cart)
                else:
                    UsdGeom.Imageable(cart).MakeInvisible()
        self.lidar.bind_stage(stage)
        self.lidar.hide_sensor_bodies(session_layer)
        sensors = self.lidar.create(self, session_layer)
        hidden = self.lidar.hidden

        writer = RunWriter(self.config.resources.output, reserved_root=self.config.resources.runs)
        path = None
        try:
            devices, calibration = self._describe_devices()
            if self.rgb_wanted():
                from sim.acquisition.rgb import RgbCapture
                self.rgb_capture = RgbCapture(stage, self.cfg, paths, plan, matrix_col)
                self.rgb_capture.metadata(devices, calibration)
                self.rgb_capture.start(writer, origin_s=0.0, generation=self.generation, epoch=1)
            if self.thermal_wanted():
                from sim.acquisition.thermal import ThermalCapture
                self.thermal_capture = ThermalCapture(stage, self.cfg, paths, plan, matrix_col)
                self.thermal_capture.metadata(devices, calibration)
                self.thermal_capture.start(writer, origin_s=0.0, generation=self.generation, epoch=1,
                                           defects=cap['pass']['defects'])
            time_base = dict(unit='s', dtype='float64', origin='timeline start (t = 0)', lidar_clock='GMO timestampNs + timeOffsetNs, same origin',
                             timeline_update_s=dt, timecodes_per_second=tcps)
            self.period_ns = next(iter(devices.values()))['scan_period_ns']
            self.returns = ReturnProcessor.from_config(cap['lidar']['return_processing'], cap['lidar'], self.lidar_cfg,
                                                       seed=self.config.runtime.seed,
                                                       raycast=self._raycast_context(stage, calibration),
                                                       bodies=self._body_context(stage, calibration))

            self.start_render_latency_probe(stage, paths, plan)
            updates = iter(range(10 ** 9))

            def set_cart_x(x: float) -> float:
                t0 = time.perf_counter()
                with profiling.get().span('pose', cat='sim'):
                    k = next(updates)
                    x_set = x + (self.probe.offset(k) if self.probe is not None else 0.0)
                    self._probe_step = (k, float(omni.timeline.get_timeline_interface().get_current_time()) + plan.dt)
                    with Usd.EditContext(stage, session_layer):
                        tr.Set(Gf.Vec3d(x_set, 0, 0))
                self.step_time['pose_s'] += time.perf_counter() - t0
                return x_set

            live = dict(open_live=self._open_live,
                        prepare_live=lambda pub: self._prepare_live(pub, writer, time_base, calibration, devices)) if self.live else {}
            def update():
                self.timed_update(app.update)

            rgb, thermal = self.rgb_capture, self.thermal_capture
            # Images stop (files drained, live frames flushed) after the timeline stops and before the live channel closes.
            def before_close():               # scans, RGB and thermal flushed while the live channel is still open
                try:
                    if self.scan_worker is not None:
                        self.scan_worker.drain()
                finally:
                    try:
                        if rgb is not None:
                            rgb.stop()
                    finally:
                        if thermal is not None:
                            thermal.stop()
            profiling.get().mark('pass_start', cat='sim', pass_id=writer.pass_id, mode='dataset')
            result = drive_pass(plan, omni.timeline.get_timeline_interface(), update, set_cart_x,
                                before_close=before_close, **live)
            profiling.get().mark('pass_end', cat='sim', pass_id=writer.pass_id, end_reason='completed')
            wall = result.wall_s
            if self.probe is not None:
                raise RuntimeError('render latency probe did not finish')
            time_base['render_latency'] = self.render_latency
            streams, diagnostics = self._write_scans(writer, sensors, devices)
            rgb_errors = rgb.finish(streams, diagnostics) if rgb is not None else []
            rgb_errors += thermal.finish(streams, diagnostics) if thermal is not None else []
            traj = np.asarray(result.traj)
            writer.write_cart_trajectory('t,cart_x\n' + '\n'.join(f'{t:.6f},{x:.6f}' for t, x in traj) + '\n')
            manifest = self._manifest(writer, time_base, streams, calibration, devices, diagnostics, hidden, traj, wall,
                                      result.updates, result.live_dropped)
            if rgb_errors:
                manifest['capture_diagnostics'].update(completed=False, rgb_errors=rgb_errors)
            path = writer.finish(manifest)
            session = profiling.current_session()
            if session is not None:
                session.flush()                  # this pass's trace is complete on disk as soon as the pass is
        except BaseException as exc:
            if path is None:                     # the pass could not be written: leave a marker, then fail
                writer.mark_incomplete(f'{type(exc).__name__}: {exc}', end_reason='error')
            raise
        finally:
            if self.scan_worker is not None:
                self.scan_worker.close()
            if self.rgb_capture is not None:
                self.rgb_capture.close()         # after finish(); on a failed pass it drains and logs pending errors
            if self.thermal_capture is not None:
                self.thermal_capture.close()
        self._print_summary(writer, path, diagnostics, devices, traj, wall)
        if rgb_errors:
            raise RuntimeError(f'{writer.pass_id}: written incomplete (completed=false): {len(rgb_errors)} image error(s); '
                               f'first: {rgb_errors[0]}')
        return path

    def thermal_wanted(self) -> bool:
        return thermal_acquisition_enabled(self.cap, self.cfg['sensors'])

    def start_render_latency_probe(self, stage, paths, plan) -> None:
        """Warm-up measurement of the RTX render latency (capture.render_latency); applied when measured."""
        from sim.acquisition.render_latency import RenderLatencyProbe, latency_window_check
        rl = self.cap['render_latency']
        if not rl['enabled']:
            self.render_latency = dict(enabled=False, note='not measured; RTX samples stamped with their raw times')
            return
        # Every multi-tick delivery path of this run: thermal and (render_mode rtx_multitick) RGB. The
        # probe measures one per rate, and the longest frame period decides how many pose changes it
        # needs, so the warm-up budget is checked against the same number.
        rates = list(self.thermal_capture.tick_rates) if self.thermal_capture is not None else []
        if self.rgb_capture is not None:
            rates += self.rgb_capture.tick_rates
        period = max((max(1, round(plan.updates_hz / r)) for r in rates if r > 0), default=1)
        latency_window_check(rl, int(plan.warmup_s * plan.updates_hz + 1e-9), period)
        self.probe = RenderLatencyProbe(stage, self.cfg, paths, plan, matrix_col, tick_rates=rates)

    @staticmethod
    def _path_latency_s(result: dict, tick_rates) -> float:
        """Latency of one delivery path: its multi-tick measurement at its tick rate, else the writer path."""
        rates = [r for r in tick_rates if r > 0]
        if not rates:
            return result['writer_s']
        return result['multi_tick'][f'{rates[0]:g}']['s']

    def thermal_latency_s(self, result: dict) -> float:
        """Latency of the thermal delivery path."""
        return self._path_latency_s(result, self.thermal_capture.tick_rates)

    def rgb_latency_s(self, result: dict) -> float:
        """Latency of the RGB delivery path: multi-tick when render_mode is rtx_multitick."""
        return self._path_latency_s(result, self.rgb_capture.tick_rates)

    def probe_after_update(self, t_after: float, window_start: float) -> None:
        if self.probe is None or self._probe_step is None:
            return
        k, t_state = self._probe_step
        self._probe_step = None
        self.probe.after_update(k, t_state, t_after)
        if self.probe.ready():
            self.render_latency = dict(enabled=True, **self.probe.result)
            self.render_latency_s = self.probe.result['writer_s']
            if self.rgb_capture is not None:
                self.rgb_capture.set_render_latency(self.rgb_latency_s(self.probe.result))
            if self.thermal_capture is not None:
                self.thermal_capture.set_render_latency(self.thermal_latency_s(self.probe.result))
            print(f"[capture] RTX render latency {self.probe.result['writer_updates']} updates "
                  f"({1e3 * self.render_latency_s:.1f} ms) writer path, {self.probe.result['get_data_updates'] if self.probe.result['get_data_updates'] is not None else 'inconsistent'}"
                  f" {'updates ' if self.probe.result['get_data_updates'] is not None else ''}get_data path"
                  + ''.join(f", {v['updates']} updates multi-tick {k} Hz" for k, v in self.probe.result['multi_tick'].items()),
                  flush=True)
            self.probe = None
            if self._hide_cart is not None:
                self._hide_cart()
                self._hide_cart = None
        elif t_after >= window_start - 1e-9:
            raise RuntimeError('render latency not measured before the acquisition window (capture.render_latency)')

    def rgb_wanted(self) -> bool:
        """RGB acquisition runs only when enabled and at least one rgb instrument is configured."""
        return rgb_acquisition_enabled(self.cap, self.cfg['sensors'])

    def timed_update(self, app_update) -> None:
        """One timeline update plus the RGB acquisition it produced; wall time split for the RTF analysis."""
        st, clock, prof = self.step_time, time.perf_counter, profiling.get()
        t0 = clock()
        with prof.span('app_update', cat='sim'):
            app_update()
        t1 = clock()
        with prof.span('capture_check', cat='sim'):
            if self.rgb_capture is not None:
                self.rgb_capture.check()         # frames were handled by the writer callbacks inside app.update()
            if self.thermal_capture is not None:
                self.thermal_capture.check()
            self.probe_after_update(float(omni.timeline.get_timeline_interface().get_current_time()),
                                    self.origin_ns * 1e-9 + self.plan.window[0])
        st['updates'] += 1
        st['app_update_s'] += t1 - t0
        st['max_update_s'] = max(st['max_update_s'], t1 - t0)
        st['rgb_capture_s'] += clock() - t1

    def reset_step_time(self) -> None:
        self.step_time = dict(updates=0, app_update_s=0.0, rgb_capture_s=0.0, lidar_callback_s=0.0, lidar_returns_s=0.0,
                              lidar_scans=0, pose_s=0.0, presentation_s=0.0, max_update_s=0.0)

    def loop_timing(self, wall_s: float | None = None) -> dict:
        """Wall time per timeline update, split by component (ms per update). app_update contains the RTX render of all
        render products, the LiDAR writer callbacks (decode + return processing incl. the Warp re-cast) and the RGB writer
        callbacks; render_and_engine = app_update minus those callbacks. other = loop wall minus everything measured."""
        st, n = self.step_time, max(self.step_time['updates'], 1)
        ms = lambda v: round(v * 1e3 / n, 3)  # noqa: E731
        rgb = self.rgb_capture.loop_timing if self.rgb_capture is not None else None
        rgb_cb = (rgb or {}).get('callback_ms_per_delivery', 0.0) * (rgb or {}).get('deliveries', 0) / 1e3
        out = dict(updates=st['updates'], app_update_ms_per_update=ms(st['app_update_s']),
                   lidar_callback_ms_per_update=ms(st['lidar_callback_s']),
                   lidar_returns_ms_per_update=ms(st['lidar_returns_s']),
                   lidar_returns_ms_per_scan=round(st['lidar_returns_s'] * 1e3 / max(st['lidar_scans'], 1), 3),
                   rgb_callback_ms_per_update=ms(rgb_cb),
                   render_and_engine_ms_per_update=ms(st['app_update_s'] - st['lidar_callback_s'] - rgb_cb),
                   rgb_capture_ms_per_update=ms(st['rgb_capture_s']), pose_ms_per_update=ms(st['pose_s']),
                   presentation_ms_per_update=ms(st['presentation_s']), max_update_ms=round(st['max_update_s'] * 1e3, 1),
                   lidar_processing=('worker' if self.scan_worker is not None else 'inline'),
                   lidar_queue_wait_s=round(self.scan_worker.wait_s, 3) if self.scan_worker is not None else 0.0,
                   note='app_update = render (all RTX products) + writer callbacks (LiDAR decode/return processing incl. '
                        'Warp re-cast, RGB copy/queue); render_and_engine = app_update minus callbacks; '
                        'rgb_capture = RGB check after update', rgb=rgb,
                   thermal=self.thermal_capture.loop_timing if self.thermal_capture is not None else None)
        if wall_s:
            from sim.liveview.manifest import unmeasured_split
            measured_s = st['app_update_s'] + st['rgb_capture_s'] + st['pose_s'] + st['presentation_s']
            out['wall_ms_per_update'] = ms(wall_s)
            other, why = unmeasured_split(wall_s, measured_s, st['updates'])
            out['other_ms_per_update'] = other
            if why is not None:
                out['other_note'] = why
        return out

    def _write_one_scan(self, writer: RunWriter, stream: str, side: str, sc: dict, acc: dict,
                        stable_ids: dict | None = None, hit_paths: dict | None = None) -> None:
        """Write one scan and fold it into `acc`; the writing itself is scan_writing.write_scan.

        One implementation for both paths, so a pass written scan-by-scan while it runs and one written
        in a block at the end produce identical files and the same manifest numbers.
        """
        period_ns = self._scan_period_ns.get(stream)
        if period_ns is None:
            raise KeyError(f'{stream}: scan period unknown; start_streaming needs the devices mapping')
        pts, paths = sc['final'] if 'final' in sc else self.returns(sc, side, stable_ids or {})
        scan_writing.write_scan(writer, stream, sc, pts, paths, period_ns=period_ns, acc=acc,
                                hit_table=self._stream_hits if hit_paths is None else hit_paths)

    def _write_scans(self, writer: RunWriter, sensors: dict, devices: dict) -> tuple[dict, dict]:
        """Write every held scan and build the manifest's stream entries and diagnostics.

        A streamed pass (start_streaming) has already written its scans and freed their arrays; here it
        only reports what it wrote, from the accumulators `_stream_scan` filled.
        """
        stable_ids, diagnostics, streams = {}, {}, {}
        hit_paths = dict(self._stream_hits) if self.stream_writer is not None else scan_writing.new_hit_table()
        streaming = self.stream_writer is not None
        self._scan_period_ns.update(self.lidar.scan_period_ns(devices))
        for side, s in sensors.items():
            stream = self.lidar.stream(side)
            stable_ids.update(s['writer'].stable_ids)
            if streaming:
                acc = self._stream_acc.get(stream) or scan_writing.new_accumulator()
            else:
                acc = scan_writing.new_accumulator()
                acc['received'] = len(s['writer'].scans)
                for sc in s['writer'].scans[:scan_writing.MAX_LAG_SAMPLES]:
                    scan_writing.record_delivery_lag(acc, sc)
                for sc in s['writer'].scans:
                    if not self.keeps_scan(sc):          # warm-up, boundary-spanning or post-plan scans
                        acc['dropped'] += 1
                        continue
                    self._write_one_scan(writer, stream, side, sc, acc, stable_ids, hit_paths)
                    acc['kept'] += 1
            ring_elevation = scan_writing.ring_elevation_list(acc, devices[stream]['native_channels'])
            devices[stream].update(ring_elevation_deg=ring_elevation,
                                   rings_without_returns=[k for k, v in enumerate(ring_elevation) if v is None])
            streams[stream] = dict(kind='lidar', scans=acc['kept'], directory=stream,
                                   dtype=str(LIDAR_DTYPE.descr), frame='sensor')
            diagnostics[stream] = dict(scans_received=acc['received'], scans_kept=acc['kept'],
                                       scans_dropped_warmup_or_boundary=acc['dropped'],
                                       empty_outputs=s['writer'].empty, times_monotonic=acc['monotonic'],
                                       delivery_lag_s=acc['lag'])
            if streaming:
                diagnostics[stream].update(written='incrementally while the pass ran',
                                           stream_write_errors=self.stream_errors)
        writer.write_hit_prims({str(v): k for k, v in hit_paths.items()})
        return streams, diagnostics

    def _manifest(self, writer, time_base, streams, calibration, devices, diagnostics, hidden, traj, wall, n_updates,
                  live_dropped) -> dict:
        cfg, cap, scene_cfg, plan, paths = self.cfg, self.cap, self.scene_cfg, self.plan, self.paths
        try:
            from isaacsim.core.version import get_version
            version = [str(v) for v in get_version()]
        except Exception as e:  # noqa: BLE001
            version = f'unavailable: {e}'
        scene = self.root / scene_cfg['output']
        return dict(
            created_utc=datetime.now(timezone.utc).isoformat(timespec='seconds'),
            time_base=time_base,
            streams=streams, calibration=calibration, devices=devices,
            scene=dict(usd=str(scene.relative_to(self.root) if scene.is_relative_to(self.root) else scene),
                       sha16=file_sha256(scene, length=SHORT), cart_asset=cfg['portal']['cart']['asset'],
                       cart_asset_sha16=file_sha256(self.root / cfg['portal']['cart']['asset'], length=SHORT),
                       mode=scene_cfg['architecture'],
                       session_overrides=dict(hidden_prims=hidden + ([] if plan.cart_present else [paths.cart]),
                                              cart_translate=f'{paths.cart} xformOp:translate set before each update to the planned x at the next timeline step')),
            software=dict(isaac_sim=version, generator=GENERATOR,
                          config_sha16=self.config.hashes('capture', 'sensors', 'portal', 'scene', 'runtime', length=16)),
            capture_diagnostics=dict(diagnostics, live_published=self.live, live_dropped=live_dropped,
                                     gs_returns=self.returns.step('gs_returns').diagnostics(),
                                     lidar_bodies=self.returns.step('lidar_bodies').diagnostics(),
                                     wall_time_s=round(wall, 2), sim_time_s=round(traj[-1, 0], 4),
                                     realtime_factor=round(traj[-1, 0] / wall, 3), updates=n_updates,
                                     loop_timing=self.loop_timing(wall)),
            # Generation-only (outside OBSERVATION_MANIFEST_KEYS): never read by fusion.
            plan=dict(seed=self.config.runtime.seed, cart_present=plan.cart_present, speed_mps=plan.speed_mps,
                      x_start=plan.x_start, x_end=plan.x_end, warmup_s=plan.warmup_s, tail_s=plan.tail_s,
                      motion_window_s=[plan.t_move0, plan.t_move1], defects=[dict(d) for d in cap['pass']['defects']]),
            resolved_config=cfg,
            truth_files=writer.truth_files()[:5] + ['...'],
        )

    def _print_summary(self, writer, path, diagnostics, devices, traj, wall) -> None:
        print(f'[capture] {writer.pass_id}: wrote {display_path(path, self.root)}', flush=True)
        for stream, dgn in diagnostics.items():
            if devices.get(stream, {}).get('kind') in ('rgb', 'thermal'):
                print(f'[capture] {stream}: {dgn}', flush=True)
                continue
            scans = writer.index.get(stream, [])
            pts = [s['points'] for s in scans]
            print(f"[capture] {stream}: scans {dgn['scans_kept']} kept / {dgn['scans_dropped_warmup_or_boundary']} dropped, "
                  f"t {scans[0]['t_start'] if scans else None}..{scans[-1]['t_end'] if scans else None} s, "
                  f"points/scan {min(pts) if pts else 0}..{max(pts) if pts else 0}, monotonic {dgn['times_monotonic']}, "
                  f"empty outputs {dgn['empty_outputs']}, rings without returns {devices[stream]['rings_without_returns']}", flush=True)
        kinds = {d.get('kind') for d in devices.values()}
        missing = [k for k in ('thermal', 'acoustic') if k not in kinds] + ['presentation']
        print(f'[capture] sim {traj[-1, 0]:.2f} s in {wall:.1f} s wall. {", ".join(missing)}: NOT CAPTURED.', flush=True)
