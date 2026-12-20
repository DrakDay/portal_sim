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

from portal_core.calibration.pinhole import distortion_is_zero, instrument_camera_calibration
from portal_core.config.video import resolve_video_mapping
from portal_core.sensors.instruments import rgb_acquisition_parameters
from portal_core.sensors.rgb import rgb_device_record
from portal_core import profiling
from sim.acquisition.camera_common import set_channels_rendering
from portal_core.sensors import video_stream
from portal_core.sensors.image_stream import DeliveryGate, FrameSchedule, JpegPublisher, PngSink


logger = logging.getLogger(__name__)


# Isaac Sim 6 RTX lens model matching portal_core.calibration.pinhole.distort_normalized (OpenCV pinhole, Brown-Conrady).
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
    # [USER 2026-12-20] Set when the gantry's recording is sealed: the cart has left its window or the
    # robot has been dispatched, and the video stops there rather than recording the parked cart for the
    # minutes the robot walks. See sim/liveview/session.py _LiveCapture.sealed for why.
    sealed = False

    def __init__(self, stage, config: dict, paths, plan, matrix_col, *, profile_name='dataset'):
        global _registered
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        sensors = config['sensors']
        if not rgb_instances(sensors):
            raise ValueError('RgbCapture needs at least one rgb instrument (construct it only when one is configured)')
        # Multi-tick renders each camera at the profile fps instead of every timeline update (the same
        # D7 contract as thermal). Requires the renderer gates in sim/runtime.MULTITICK_ARGS and a
        # playing timeline; the fps must divide the timeline rate, which the config validation enforces.
        self.render_mode = sensors['rgb'].get('render_mode', 'every_update')
        self.profile_name = profile_name
        self.io = config['capture']['rgb_io']
        self.jpeg_quality = sensors['rgb']['jpeg_quality']
        self.video_cfg = sensors['rgb']['video']
        self.encoding_cfg = sensors['video_encoding']      # the machine's one encoder preset, shared on purpose
        self.video_codec = None            # the encoder a pass actually used, for the manifest
        self.video_unavailable = None      # why a pass recorded no video, when it could not
        self.video_summaries: dict[str, dict] = {}
        self.plan, self.channels = plan, {}
        defaults = sensors['camera_defaults']
        if not _registered:
            rep.WriterRegistry.register(RgbFrameWriter)
            _registered = True
        for inst in rgb_instances(sensors):
            profile = rgb_acquisition_parameters(sensors, inst, profile_name)
            # Per camera, not once: camera_overrides may give a camera its own fps.
            tick = float(profile['fps']) if self.render_mode == 'rtx_multitick' else 0.0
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
            writer = rep.WriterRegistry.get(RgbFrameWriter.__name__, init_params=dict(capture=self, stream=stream))
            if tick:
                # Multi-tick: the camera renders at its own tick rate instead of every timeline update.
                # Same wiring as thermal (sim/acquisition/thermal.py), including attaching the writer to
                # the CameraSensor's render product PATH -- a writer on the wrapper object receives
                # nothing, and `CameraSensor.get_data()` is not used anywhere on this path.
                camera = RtxCamera(path, tick_rate=tick)
                sensor = CameraSensor(camera, resolution=(resolution[1], resolution[0]), annotators=['rgb'])
                writer.attach([str(sensor.render_product.GetPath())])
                product = sensor.render_product
            else:
                camera = sensor = None
                product = rep.create.render_product(path, resolution)
                writer.attach([product])
            self.channels[stream] = dict(product=product, writer=writer, calibration=calibration, profile=profile,
                                         optics=optics, shape=(resolution[1], resolution[0]),
                                         camera=camera, sensor=sensor, tick_rate=tick)
        self.writer = None
        # Whether on_frame() takes frames at all, as ThermalCapture declares it. Set here and not only in
        # start(), because a teardown may have to switch it off before any pass has run (the live
        # session's close() does exactly that).
        self.accepting = False
        self.png: PngSink | None = None
        self.jpeg: JpegPublisher | None = None
        self.failure: BaseException | None = None
        self.loop_timing: dict | None = None
        self.stopped = True
        self.closed = False
        self.render_latency_s = 0.0               # set_render_latency(): measured RTX writer-path latency

    @property
    def tick_rates(self) -> list[float]:
        """Render tick rates of the RGB cameras (empty when every_update); the latency probe measures each."""
        return sorted({float(ch['tick_rate']) for ch in self.channels.values() if ch['tick_rate'] > 0})

    def metadata(self, devices: dict, calibration: dict) -> None:
        for stream, channel in self.channels.items():
            devices[stream] = rgb_device_record(channel['profile'], channel['calibration'], channel['optics'])
            calibration[stream] = channel['calibration']

    # ---- pass lifecycle --------------------------------------------------------------------------------------------
    def start(self, writer, *, origin_s: float, generation: str, epoch: int, publisher=None,
              pass_id: str | None = None) -> None:
        """New pass: fresh schedules, counters, PNG sink and (live) a JPEG publisher of its own.

        `writer` may be None: a live pass the operator chose not to save (2026-12-18). Frames are then
        still delivered, gated, counted and published to the viewer -- only the PNG write is skipped,
        which is where the cost is. `pass_id` supplies the identity the writer would otherwise give, so
        an unsaved pass still carries one through the live channel and the gateway.
        """
        if not self.stopped:
            raise RuntimeError('RgbCapture.start: previous pass not stopped')
        if writer is None and pass_id is None:
            raise ValueError('RgbCapture.start needs a writer or a pass_id')
        self.origin_s = origin_s
        self.identity = dict(generation=generation, epoch=epoch,
                             pass_id=writer.pass_id if writer is not None else pass_id)
        self.png = PngSink(self.io['png_threads'], self.io['max_pending_png']) if writer is not None else None
        self.jpeg = JpegPublisher(publisher, self.jpeg_quality, self.io['live_jpeg_queue']) if publisher is not None else None
        self.time_s = dict(callback=0.0, copy=0.0, png_submit=0.0, jpeg_submit=0.0, video_submit=0.0)
        self.video_summaries = {}
        self.failure = None
        for stream, channel in self.channels.items():
            channel['schedule'] = FrameSchedule(*self.plan.window, channel['profile']['fps'], step=self.plan.dt)
            channel['gate'] = DeliveryGate(channel['schedule'], channel['shape'], self.io['max_consecutive_bad_frames'])
            # preview_unusable: deliveries outside the window that could not even be SHOWN (no reference
            # time, a repeat, an empty or wrong-shaped buffer). Listed here so a pass reports 0 rather
            # than omitting the key, which is the difference between "none were broken" and "nobody looked".
            channel['counters'] = dict(outside_pass=0, write_failed=0, preview_unusable=0)
            channel['video'] = self._open_video(writer, stream, channel)
        self.stopped = False
        # Accepting frames is its own state: a pass that is not being saved has no writer but must still
        # deliver, count and publish. Conflating the two skipped the live view along with the PNGs.
        self.accepting = True
        self.writer = writer                      # last: frames are accepted from here on

    def set_render_latency(self, latency_s: float) -> None:
        """Measured RTX latency (sim/acquisition/render_latency.py): frames are gated and stamped with their render-state time."""
        self.render_latency_s = float(latency_s)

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
        if not self.accepting or self.failure is not None:
            c['outside_pass'] += 1
            return
        t0 = time.perf_counter()
        try:
            with profiling.get().span('rgb.callback', cat='sim', stream=stream):
                self._accept(stream, channel, c, ref, data)
        except BaseException as exc:  # noqa: BLE001 - surfaced by check() on the simulation loop
            self.failure = exc
            logger.exception('RGB %s: frame handling failed', stream)
        finally:
            self.time_s['callback'] += time.perf_counter() - t0

    def _accept(self, stream, channel, c, ref, data) -> None:
        gate = channel['gate']
        anomalies = gate.anomalies
        to_sim_t = SimulationManager._simulation_manager_interface.get_simulation_time_at_time
        lat = self.render_latency_s           # render-state time = delivered reference time - render latency
        kept = gate.accept(ref, data, lambda r: float(to_sim_t(r)) - self.origin_s - lat)
        if gate.anomalies != anomalies and (gate.anomalies == 1 or gate.anomalies % 100 == 0):
            logger.warning('RGB %s: delivery skipped (%s); %d anomalous skips this pass', stream, gate.last_skip, gate.anomalies)
        # The video records BEFORE the gate, because the gate is the cart's plan window and the video is
        # the main storage stream: it covers the whole pass, not just the frames kept as lossless
        # pictures for triggers and training (2026-12-18, PROJECT_SPEC "相机数据的两条流").
        #
        # It stops at the seal, though [USER 2026-12-20]. A gantry camera watching a parked cart for the
        # minutes a mission takes added tens of seconds of identical frames to the end of every video,
        # which at the playback rate reads as fast-forwarded stills. From the seal on, the robot's own
        # ptz_*.mp4 is the record of what happens; these five have nothing left to see.
        video = channel.get('video') if not self.sealed else None
        if video is not None:
            t_v = time.perf_counter()
            try:
                raw = float(to_sim_t(ref))
                video.submit(self._video_frame(data, channel['video_cfg']['resolution']),
                             dict(seq=len(video.index), sim_t=raw - self.origin_s - lat, raw_sim_t=raw,
                                  delivered_sim_t=raw - self.origin_s, render_latency_s=lat,
                                  exposure_s=channel['profile']['exposure_s'], rendered_wall=time.time()))
            except Exception:  # noqa: BLE001 - the video must never cost a pass its lossless frames
                logger.exception('RGB %s: video frame rejected; the recording continues', stream)
            self.time_s['video_submit'] += time.perf_counter() - t_v
        if kept is None:
            # Nothing is RECORDED from this frame -- but the viewer is still shown it [USER 2026-12-20].
            # The gate is the cart's plan window, so once the cart leaves it (which is also when the
            # recording seals) every gantry camera went dark in the browser: `kept is None` returned
            # before the live JPEG below was ever reached. For the minutes a dispatch takes, the operator
            # watching it saw five black panels where the portal cameras should be.
            #
            # Only a frame that can actually be DRAWN: `unusable` applies the gate's own rules for a
            # missing reference time, a repeat, an empty buffer and a wrong shape (the window is what
            # brought us here, so that one is not among them). Without the check a render product
            # delivering nothing fed the copy, the JPEG encoder and the publisher at the camera's full
            # rate, and logged every failure -- for frames with no picture in them.
            broken = gate.unusable(ref, data)
            if broken is not None:
                if gate.anomalies != anomalies:        # the gate already counted and logged this one
                    return
                c['preview_unusable'] = c.get('preview_unusable', 0) + 1
                if c['preview_unusable'] == 1 or c['preview_unusable'] % 100 == 0:
                    logger.warning('RGB %s: preview frame unusable (%s); %d this pass',
                                   stream, broken, c['preview_unusable'])
                return
            self._publish_live(stream, channel, ref, data, to_sim_t, seq=None)
            return
        seq, sim_t = kept
        ref = (int(ref[0]), int(ref[1]))
        t1 = time.perf_counter()
        rgb = np.array(data, copy=True, order='C')   # owned contiguous copy (memcpy); alpha dropped in the workers
        t2 = time.perf_counter()
        self.time_s['copy'] += t2 - t1
        entry = dict(self.identity, stream=stream, instrument=True, seq=seq, sim_t=sim_t, raw_sim_t=float(to_sim_t(ref)),
                     delivered_sim_t=sim_t + lat, render_latency_s=lat,
                     reference_time=dict(referenceTimeNumerator=ref[0], referenceTimeDenominator=ref[1]),
                     exposure_s=channel['profile']['exposure_s'], rendered_wall=time.time())
        if self.png is not None:                 # None: this pass is not being saved
            self.png.submit(self.writer, stream, rgb, entry, channel['profile']['png_compress_level'])
        t3 = time.perf_counter()
        self.time_s['png_submit'] += t3 - t2
        if self.jpeg is not None:
            self.jpeg.submit(rgb, dict(entry, camera=channel['calibration'], width=rgb.shape[1], height=rgb.shape[0]))
            self.time_s['jpeg_submit'] += time.perf_counter() - t3

    def _publish_live(self, stream, channel, ref, data, to_sim_t, *, seq) -> None:
        """Show the viewer a frame that is not being recorded. Display only; never raises.

        [USER 2026-12-20] A sealed recording, or a cart outside its window, stops the WRITING. The five
        gantry cameras keep rendering and keep streaming to the browser, because an operator watching a
        dispatch needs to see the portal. Marked `recorded: False` so nothing downstream can mistake a
        preview for a sample: the frame carries no sequence number and was never gated.
        """
        if self.jpeg is None:
            return
        t0 = time.perf_counter()
        try:
            rgb = np.array(data, copy=True, order='C')
            raw = float(to_sim_t((int(ref[0]), int(ref[1]))))
            self.jpeg.submit(rgb, dict(self.identity, stream=stream, instrument=True, seq=seq,
                                       sim_t=raw - self.origin_s - self.render_latency_s, raw_sim_t=raw,
                                       render_latency_s=self.render_latency_s, recorded=False,
                                       sealed=bool(self.sealed), camera=channel['calibration'],
                                       width=rgb.shape[1], height=rgb.shape[0],
                                       exposure_s=channel['profile']['exposure_s'],
                                       rendered_wall=time.time()))
        except Exception:  # noqa: BLE001 - a preview is display only; it must never cost a pass anything
            logger.exception('RGB %s: live preview frame dropped; the pass continues', stream)
        self.time_s['jpeg_submit'] += time.perf_counter() - t0

    def _open_video(self, writer, stream: str, channel: dict):
        """The continuous video of one camera, or None when this pass records none.

        None when the pass is not being saved (there is no directory to write into), when video is
        turned off, or when this machine has no encoder -- a pass says so in its manifest rather than
        failing. The GPU encoder is preferred and the CPU one is the fallback; measured 2026-12-18 at
        1224x1024 NVENC costs 3.6 ms a frame, which three cameras at 23 fps can afford and libx264's
        32.9 ms at full resolution could not.
        """
        if writer is None:
            return None
        # Resolved per camera, because camera_overrides may give a camera its own fps and resolution:
        # the fallback for an unset value is THIS camera's acquisition profile, never another device's
        # block (portal_core/config/video.py, 2026-12-19).
        cfg = resolve_video_mapping(self.video_cfg, self.encoding_cfg,
                                    native_resolution=channel['profile']['resolution'],
                                    native_rate_hz=float(channel['profile']['fps']))
        channel['video_cfg'] = cfg
        if not cfg['enabled']:
            return None
        ok, detail = video_stream.encoder_available()
        if not ok:
            if not getattr(self, '_video_warned', False):
                logger.warning('RGB video recording is configured but no encoder is available (%s); '
                               'the pass records lossless frames only', detail)
                self._video_warned = True
            self.video_unavailable = detail
            return None
        codec, why = video_stream.resolve_codec(cfg['codec'], cfg['fallback_codec'])
        if why != 'configured' and not getattr(self, '_video_warned', False):
            logger.warning('RGB video: %s; recording with %s', why, codec)
            self._video_warned = True
        self.video_codec = codec
        return video_stream.VideoStream(
            writer.dir / f'{stream}{video_stream.SUFFIX}', cfg['rate_hz'],
            quality=cfg['quality'], max_queue=cfg['max_queue'], codec=codec,
            output_params=list(cfg['nvenc_params']) if codec.endswith('nvenc') else None)

    def _video_frame(self, data, size):
        """The 8-bit RGB frame the video records: `size`, this camera's resolved video resolution, alpha dropped.

        Downscaled here rather than recorded at the acquisition resolution: the video is what a person
        watches and replays, and 2x2 binning keeps the whole field of view at a quarter of the pixels
        (the user's choice, 2026-12-18; measured 3.6 ms a frame against 11.8 at 2448x2048). The lossless
        frames below are untouched, so training samples and evaluation keep full resolution.
        """
        a = np.asarray(data)[:, :, :3]
        w, h = int(size[0]), int(size[1])
        if (a.shape[1], a.shape[0]) == (w, h):
            return a
        import cv2
        return cv2.resize(a, (w, h), interpolation=cv2.INTER_AREA)

    def set_rendering(self, enabled: bool) -> dict:
        """Start or stop rendering every camera of this capture (sim/acquisition/camera_common.py).

        Used when the gantry's recording is sealed and the session turns to a robot mission: the cart has
        gone, nothing reads these frames, and rendering them is the loop's dominant cost (measured
        2026-12-20 with the cameras built as this class builds them: the five gantry cameras are 20.63 of
        29.21 ms per update). Resuming is clean -- every camera delivered a correct frame again after 20
        updates, with no black frames.
        """
        return set_channels_rendering(self.channels, enabled, label='RGB')

    def check(self) -> None:
        """After each update: re-raise a failure from the writer callback on the simulation loop."""
        if self.failure is not None:
            raise RuntimeError(f'RGB capture failed: {self.failure}') from self.failure

    def stop(self) -> None:
        """End of acquisition (idempotent): no more frames accepted, PNG drained (failures kept), live JPEG flushed."""
        if self.stopped:
            return
        self.writer_ref, self.writer = self.writer, None
        self.accepting = False
        self.stopped = True
        try:
            if self.png is not None:             # None: the pass was not being saved
                self.png.close()
        finally:
            try:
                # Close the videos before the live JPEG channel: each flushes its encoder, and a video
                # left open is a file that cannot be played.
                for stream, channel in self.channels.items():
                    video = channel.get('video')
                    if video is None:
                        continue
                    self.video_summaries[stream] = video.close()
                    channel['video'] = None
            finally:
                if self.jpeg is not None:
                    self.jpeg.close(self.io['live_jpeg_close_timeout_s'])

    def finish(self, streams: dict, diagnostics: dict) -> list[str]:
        """Index and diagnostics of the stopped pass. Frames whose PNG failed are removed from the index and counted;
        returns the error messages (empty list = complete), including a writer-callback failure, if any."""
        self.stop()
        errors = []
        if self.writer_ref is None:
            # A pass that was not saved has no index and no manifest; its frames were delivered, counted
            # and shown live. Diagnostics below still describe what the cameras did.
            index = {}
        else:
            index = self.writer_ref.frame_index
        for stream, name, exc in (self.png.take_failures() if self.png is not None else ()):
            index[stream] = [e for e in index.get(stream, []) if e['file'] != name]
            self.channels[stream]['counters']['write_failed'] += 1
            errors.append(f'{stream}/{name}: {type(exc).__name__}: {exc}')
        if errors:
            logger.error('RGB PNG write failed for %d frame(s); first: %s', len(errors), errors[0])
        if self.failure is not None:
            errors.append(f'RGB capture failed: {type(self.failure).__name__}: {self.failure}')
        for stream, channel in self.channels.items():
            schedule, c = channel['schedule'], channel['counters']
            kept = len(index.get(stream, []))
            streams[stream] = dict(kind='rgb', instrument=True, directory=stream, index='frames.json',
                                   encoding='PNG', frames=kept, frames_per_sim_s=channel['profile']['fps'],
                                   resolution=channel['profile']['resolution'])
            # The continuous video beside the lossless frames: the main storage stream, covering the
            # whole pass including a robot dispatch, while `frames` above covers the cart's window only.
            # Recorded as two keys, never merged, so nothing can mistake one for the other.
            video = self.video_summaries.get(stream)
            if video is not None:
                streams[stream]['video'] = dict(
                    video, note='continuous main storage stream (H.264, lossy); the PNG frames above '
                                'are the lossless record used for evaluation and training')
            elif self.video_unavailable is not None:
                streams[stream]['video'] = dict(available=False, reason=self.video_unavailable)
            diagnostics[stream] = dict(frames_expected=schedule.expected, frames_expected_nominal=schedule.expected_nominal,
                                       frames_not_renderable=schedule.expected_nominal - schedule.expected, frames_kept=kept,
                                       frames_missing=schedule.expected - kept,
                                       deliveries=dict(channel['gate'].counters, **c))
        n = max(sum(ch['gate'].counters['delivered'] for ch in self.channels.values()), 1)
        self.loop_timing = dict(delivery='replicator writer callback (pixels and reference time from one payload)',
                                deliveries=n, **{f'{k}_ms_per_delivery': round(v * 1e3 / n, 3) for k, v in self.time_s.items()},
                                # None when the pass was not saved: there is no PNG sink to report, and
                                # dereferencing it crashed finish() for an unsaved live pass (2026-12-19).
                                # Every other use of self.png in this class is already guarded this way.
                                png_backpressure_wait_s=(round(self.png.wait_s, 3) if self.png is not None else None),
                                png_bytes=self.png.bytes if self.png is not None else None,
                                live_jpeg=self.jpeg.counters() if self.jpeg is not None else None)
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
                if channel['sensor'] is None:
                    channel['product'].destroy()
                else:
                    # Multi-tick: the render product belongs to the CameraSensor wrapper and is
                    # released with it (it is a Usd prim, not a Replicator product with destroy()),
                    # as sim/acquisition/render_latency.py does for its probe sensors.
                    channel['sensor'] = channel['camera'] = channel['product'] = None
