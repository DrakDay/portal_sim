"""RGB instrument render products on the existing stage and continuous acquisition timeline.

Frames arrive through one Replicator writer per camera (RgbFrameWriter, the mechanism LiDAR ScanWriter uses): the pixel
buffer and its reference time come from the same writer payload, so an image can never be paired with another frame's
time. Lifecycle per pass: start() -> frames via the writer during app.update() -> check() after each update (re-raises
callback failures) -> stop() (drain PNG, flush live JPEG; before the live channel closes) -> finish() (index, diagnostics).
close() detaches writers and render products once, at the end of the session.
"""
from __future__ import annotations

import logging
import time

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Gf, Sdf, Usd, UsdGeom

from portal_core.camera import (distortion_is_zero, instrument_camera_calibration, rgb_acquisition_parameters,
                                rgb_device_record)
from portal_core.image_stream import DeliveryGate, FrameSchedule, JpegPublisher, PngSink, RenderTick


def _log() -> logging.Logger:
    return logging.getLogger(__name__)


# Isaac Sim 6 RTX lens model matching portal_core.camera.distort_normalized (OpenCV pinhole, Brown-Conrady).
OPENCV_PINHOLE_API = 'OmniLensDistortionOpenCvPinholeAPI'
OPENCV_PINHOLE_ATTR = 'omni:lensdistortion:opencvPinhole:'


def rgb_instances(sensors: dict) -> list[dict]:
    return [i for i in sensors['instances'] if i['type'] == 'rgb']


def _apply_lens_distortion(cam, intr: dict) -> str:
    """Nonzero coefficients only: author the RTX OpenCV pinhole lens schema (session layer) so the rendered image uses
    the same model as the projection. Zero leaves the prim untouched (ideal pinhole, identical to earlier passes)."""
    d = intr.get('distortion')
    if distortion_is_zero(d):
        return 'ideal pinhole, no distortion'
    prim = cam.GetPrim()
    prim.AddAppliedSchema(OPENCV_PINHOLE_API)
    values = dict(fx=intr['fx'], fy=intr['fy'], cx=intr['cx'], cy=intr['cy'], **{k: d[k] for k in ('k1', 'k2', 'p1', 'p2', 'k3')})
    for key, value in values.items():
        prim.CreateAttribute(OPENCV_PINHOLE_ATTR + key, Sdf.ValueTypeNames.Float).Set(float(value))
    prim.CreateAttribute(OPENCV_PINHOLE_ATTR + 'imageSize', Sdf.ValueTypeNames.Int2).Set(
        Gf.Vec2i(intr['width'], intr['height']))
    return 'OpenCV pinhole lens distortion (RTX OmniLensDistortionOpenCvPinholeAPI); rendered RGB, not raw Bayer'


class RgbFrameWriter(rep.Writer):
    """Hands every delivered RGB frame (pixels + the payload's reference time) of one camera to its RgbCapture."""

    def __init__(self, capture=None, stream: str = '?'):
        self.data_structure = 'renderProduct'
        self.annotators = [rep.annotators.get('rgb')]
        self.capture, self.stream = capture, stream

    def write(self, data):
        ref = data.get('reference_time')
        for payload in data.get('renderProducts', {}).values():
            rgb = payload.get('rgb')
            rgb = rgb.get('data') if isinstance(rgb, dict) else rgb
            self.capture.on_frame(self.stream, ref, rgb)


_registered = False


class RgbCapture:
    def __init__(self, stage, config: dict, paths, plan, matrix_col, *, profile_name='dataset'):
        global _registered
        sensors = config['sensors']
        if not rgb_instances(sensors):
            raise ValueError('RgbCapture needs at least one rgb instrument (construct it only when one is configured)')
        self.profile_name = profile_name
        self.io = config['capture']['rgb_io']
        self.render = config['capture']['render_schedule']
        self.jpeg_quality = sensors['rgb']['jpeg_quality']
        self.plan, self.channels = plan, {}
        defaults = sensors['camera_defaults']
        if not _registered:
            rep.WriterRegistry.register(RgbFrameWriter)
            _registered = True
        for inst in rgb_instances(sensors):
            profile = rgb_acquisition_parameters(sensors, inst, profile_name)
            stream = inst['id']
            path = paths.sensor_camera(stream)
            cam = UsdGeom.Camera(stage.GetPrimAtPath(path))
            if not cam.GetPrim().IsValid():
                raise RuntimeError(f'RGB camera missing from stage: {path} (rebuild the scene: sim/scene.py)')
            calibration = instrument_camera_calibration(
                profile, defaults, matrix_col(stage.GetPrimAtPath(paths.sensor(stream))), inst['frame'])
            intr = calibration['intrinsics']
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                cam.GetHorizontalApertureAttr().Set(intr['horizontal_aperture_mm'])     # sensor width (mm)
                cam.GetVerticalApertureAttr().Set(intr['horizontal_aperture_mm'] * intr['height'] / intr['width'])
                cam.GetFocalLengthAttr().Set(intr['focal_mm'])
                cam.CreateShutterOpenAttr(0.0)
                cam.CreateShutterCloseAttr(profile['exposure_s'] * stage.GetTimeCodesPerSecond())
                optics = _apply_lens_distortion(cam, intr)
            resolution = tuple(profile['resolution'])
            product = rep.create.render_product(path, resolution)
            writer = rep.WriterRegistry.get(RgbFrameWriter.__name__, init_params=dict(capture=self, stream=stream))
            writer.attach([product])
            self.channels[stream] = dict(product=product, writer=writer, calibration=calibration, profile=profile,
                                         optics=optics, shape=(resolution[1], resolution[0]))
        self.writer = None
        self.png: PngSink | None = None
        self.jpeg: JpegPublisher | None = None
        self.failure: BaseException | None = None
        self.loop_timing: dict | None = None
        self.stopped = True
        self.closed = False
        self.renders = 0                          # RGB render-product updates during passes (all cameras)
        self._set_rendering(self.render['rgb'] == 'every_update')   # due_updates: off until a pass needs frames

    def _set_rendering(self, on: bool, channel: dict | None = None) -> None:
        for ch in (channel,) if channel is not None else self.channels.values():
            if ch.get('rendering') != on:
                ch['product'].hydra_texture.set_updates_enabled(on)
                ch['rendering'] = on

    def before_update(self, t_render: float) -> None:
        """Before each timeline update (render time t_render, timeline seconds): with render_schedule.rgb =
        due_updates, a camera renders only on updates whose frame its FrameSchedule keeps (plus prewarm updates)."""
        due_mode = self.render['rgb'] == 'due_updates'
        for ch in self.channels.values():
            on = (not due_mode) or (not self.stopped and ch['tick'].due(t_render - self.origin_s))
            self._set_rendering(on, ch)
            self.renders += int(on and not self.stopped)

    def metadata(self, devices: dict, calibration: dict) -> None:
        for stream, channel in self.channels.items():
            devices[stream] = rgb_device_record(channel['profile'], channel['calibration'], channel['optics'])
            calibration[stream] = channel['calibration']

    # ---- pass lifecycle --------------------------------------------------------------------------------------------
    def start(self, writer, *, origin_s: float, generation: str, epoch: int, publisher=None) -> None:
        """New pass: fresh schedules, counters, PNG sink and (live) a JPEG publisher of its own."""
        if not self.stopped:
            raise RuntimeError('RgbCapture.start: previous pass not stopped')
        self.origin_s = origin_s
        self.identity = dict(generation=generation, epoch=epoch, pass_id=writer.pass_id)
        self.png = PngSink(self.io['png_threads'], self.io['max_pending_png'])
        self.jpeg = JpegPublisher(publisher, self.jpeg_quality, self.io['live_jpeg_queue']) if publisher is not None else None
        self.time_s = dict(callback=0.0, copy=0.0, png_submit=0.0, jpeg_submit=0.0)
        self.failure = None
        for channel in self.channels.values():
            channel['schedule'] = FrameSchedule(*self.plan.window, channel['profile']['fps'], step=self.plan.dt)
            channel['tick'] = RenderTick(*self.plan.window, channel['profile']['fps'], self.plan.dt,
                                         self.render['prewarm_updates'])
            channel['gate'] = DeliveryGate(channel['schedule'], channel['shape'], self.io['max_consecutive_bad_frames'])
            channel['counters'] = dict(outside_pass=0, write_failed=0)
        self.renders = 0
        self.stopped = False
        self.writer = writer                      # last: frames are accepted from here on

    def set_publisher(self, publisher) -> None:
        """Live channel opened after start() (sim/capture.py --live): this pass publishes from now on."""
        if self.stopped or self.jpeg is not None:
            raise RuntimeError('RgbCapture.set_publisher: no running pass, or it already has a publisher')
        self.jpeg = JpegPublisher(publisher, self.jpeg_quality, self.io['live_jpeg_queue'])

    def on_frame(self, stream: str, ref, data) -> None:
        """Writer callback (inside app.update()). Never raises into Replicator: failures are kept for check()."""
        channel = self.channels[stream]
        c = channel.get('counters')
        if c is None:
            return                                # before the first pass
        if self.writer is None or self.failure is not None:
            c['outside_pass'] += 1
            return
        t0 = time.perf_counter()
        try:
            self._accept(stream, channel, c, ref, data)
        except BaseException as exc:  # noqa: BLE001 - surfaced by check() on the simulation loop
            self.failure = exc
            _log().exception('RGB %s: frame handling failed', stream)
        finally:
            self.time_s['callback'] += time.perf_counter() - t0

    def _accept(self, stream, channel, c, ref, data) -> None:
        gate = channel['gate']
        anomalies = gate.anomalies
        to_sim_t = SimulationManager._simulation_manager_interface.get_simulation_time_at_time
        kept = gate.accept(ref, data, lambda r: float(to_sim_t(r)) - self.origin_s)
        if gate.anomalies != anomalies and (gate.anomalies == 1 or gate.anomalies % 100 == 0):
            _log().warning('RGB %s: delivery skipped (%s); %d anomalous skips this pass', stream, gate.last_skip, gate.anomalies)
        if kept is None:
            return
        seq, sim_t = kept
        ref = (int(ref[0]), int(ref[1]))
        t1 = time.perf_counter()
        rgb = np.array(data, copy=True, order='C')   # owned contiguous copy (memcpy); alpha dropped in the workers
        t2 = time.perf_counter()
        self.time_s['copy'] += t2 - t1
        entry = dict(self.identity, stream=stream, instrument=True, seq=seq, sim_t=sim_t, raw_sim_t=float(to_sim_t(ref)),
                     reference_time=dict(referenceTimeNumerator=ref[0], referenceTimeDenominator=ref[1]),
                     exposure_s=channel['profile']['exposure_s'], rendered_wall=time.time())
        self.png.submit(self.writer, stream, rgb, entry, channel['profile']['png_compress_level'])
        t3 = time.perf_counter()
        self.time_s['png_submit'] += t3 - t2
        if self.jpeg is not None:
            self.jpeg.submit(rgb, dict(entry, camera=channel['calibration'], width=rgb.shape[1], height=rgb.shape[0]))
            self.time_s['jpeg_submit'] += time.perf_counter() - t3

    def check(self) -> None:
        """After each update: re-raise a failure from the writer callback on the simulation loop."""
        if self.failure is not None:
            raise RuntimeError(f'RGB capture failed: {self.failure}') from self.failure

    def stop(self) -> None:
        """End of acquisition (idempotent): no more frames accepted, PNG drained (failures kept), live JPEG flushed."""
        if self.stopped:
            return
        self.writer_ref, self.writer = self.writer, None
        self.stopped = True
        if self.render['rgb'] == 'due_updates':
            self._set_rendering(False)              # no consumer until the next pass
        try:
            self.png.close()
        finally:
            if self.jpeg is not None:
                self.jpeg.close(self.io['live_jpeg_close_timeout_s'])

    def finish(self, streams: dict, diagnostics: dict) -> list[str]:
        """Index and diagnostics of the stopped pass. Frames whose PNG failed are removed from the index and counted;
        returns the error messages (empty list = complete), including a writer-callback failure, if any."""
        self.stop()
        errors = []
        index = self.writer_ref.frame_index
        for stream, name, exc in self.png.take_failures():
            index[stream] = [e for e in index.get(stream, []) if e['file'] != name]
            self.channels[stream]['counters']['write_failed'] += 1
            errors.append(f'{stream}/{name}: {type(exc).__name__}: {exc}')
        if errors:
            _log().error('RGB PNG write failed for %d frame(s); first: %s', len(errors), errors[0])
        if self.failure is not None:
            errors.append(f'RGB capture failed: {type(self.failure).__name__}: {self.failure}')
        for stream, channel in self.channels.items():
            schedule, c = channel['schedule'], channel['counters']
            kept = len(index.get(stream, []))
            streams[stream] = dict(kind='rgb', instrument=True, directory=stream, index='frames.json',
                                   encoding='PNG', frames=kept, frames_per_sim_s=channel['profile']['fps'],
                                   resolution=channel['profile']['resolution'])
            diagnostics[stream] = dict(frames_expected=schedule.expected, frames_expected_nominal=schedule.expected_nominal,
                                       frames_not_renderable=schedule.expected_nominal - schedule.expected, frames_kept=kept,
                                       frames_missing=schedule.expected - kept,
                                       deliveries=dict(channel['gate'].counters, **c))
        n = max(sum(ch['gate'].counters['delivered'] for ch in self.channels.values()), 1)
        self.loop_timing = dict(delivery='replicator writer callback (pixels and reference time from one payload)',
                                deliveries=n, **{f'{k}_ms_per_delivery': round(v * 1e3 / n, 3) for k, v in self.time_s.items()},
                                png_backpressure_wait_s=round(self.png.wait_s, 3), png_bytes=self.png.bytes,
                                live_jpeg=self.jpeg.counters() if self.jpeg is not None else None,
                                render_schedule=self.render['rgb'], render_product_updates=self.renders)
        return errors

    def close(self) -> None:
        """End of session (idempotent): stop a pass still running (errors logged), detach writers and products."""
        if self.closed:
            return
        self.closed = True
        try:
            self.stop()                            # no-op when before_close / finish() already stopped the pass
            if self.png is not None:
                self.png.log_unclaimed()           # failures finish() did not report (failed or aborted pass)
        finally:
            for channel in self.channels.values():
                channel['writer'].detach()
                channel['product'].destroy()
