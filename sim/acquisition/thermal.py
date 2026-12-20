"""M3 thermal instruments (thermal_left / thermal_right) on the Single Pass stage (SENSOR_FUSION "M3 thermal contract").

Each camera is wrapped as an RTX sensor camera (`isaacsim.sensors.experimental.rtx.RtxCamera`) rendering at its own tick
rate (`sensors.thermal.render_mode: rtx_multitick`, validated 2026-12-14: 30 Hz on the 60 Hz timeline renders every 2nd
update on the 1/30 s grid) with the OpenCV pinhole lens of the contract (spec FOV 95 x 74 deg). A Replicator writer per
camera receives the instance-ID image, its ID -> prim path table and the reference time in one payload; `DeliveryGate`
keeps one frame per cadence slot. Synthesis (synth/thermal.py) runs per stream on one worker thread, in frame order:
radiometric PNG16 -> thermal_<side>/, instance mask -> truth/thermal_<side>/, live preview (iron JPEG + radiometric grid)
every k-th frame. Lifecycle as sim/acquisition/rgb.py: start -> frames -> check -> stop -> finish -> close.
"""
from __future__ import annotations

import logging
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.simulation_manager import SimulationManager

from portal_core import profiling
from sim.acquisition.camera_common import set_channels_rendering
from portal_core.calibration.pinhole import instrument_camera_calibration
from portal_core.config.video import resolve_video_mapping
from portal_core.sensors.image_stream import DeliveryGate, FrameSchedule
from portal_core.sensors import video_stream
from portal_core.sensors.thermal import (ENCODING, KIND, colourise, live_frame, preview_every,
                                          thermal_camera_parameters)
from synth.thermal import MODEL, MODEL_VERSION, ThermalSynthesizer

LENS_API = 'OmniLensDistortionOpenCvPinholeAPI'
LENS_ATTR = 'omni:lensdistortion:opencvPinhole:'
SEGMENTATION = 'instance_id_segmentation'                  # CameraSensor annotator name
SEGMENTATION_OUT = 'instance_id_segmentation_fast'         # its Replicator annotator / payload key


logger = logging.getLogger(__name__)


def thermal_instances(sensors: dict) -> list[dict]:
    return [i for i in sensors['instances'] if i['type'] == KIND]


class ThermalFrameWriter(rep.Writer):
    """Hands every delivered segmentation frame (IDs, ID -> prim path, reference time) of one camera to ThermalCapture."""

    def __init__(self, capture=None, stream: str = '?'):
        self.data_structure = 'renderProduct'
        self.annotators = [rep.annotators.get(SEGMENTATION_OUT)]
        self.capture, self.stream = capture, stream

    def write(self, data):
        ref = data.get('reference_time')
        for payload in data.get('renderProducts', {}).values():
            seg = payload.get(SEGMENTATION_OUT)
            ids = seg.get('data') if isinstance(seg, dict) else seg
            labels = seg.get('idToLabels', {}) if isinstance(seg, dict) else {}
            self.capture.on_frame(self.stream, ref, ids, labels)


_registered = False


class ThermalCapture:
    # [USER 2026-12-20] Set when the gantry's recording is sealed; see RgbCapture.sealed and
    # sim/liveview/session.py _LiveCapture.sealed. Gated in _submit_video, which both the gated path and
    # the synthesised video-only path go through, so one check covers the whole palette video.
    sealed = False

    def __init__(self, stage, config: dict, paths, plan, matrix_col):
        global _registered
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        sensors = config['sensors']
        if not thermal_instances(sensors):
            raise ValueError('ThermalCapture needs at least one thermal instrument')
        self.cfg, self.plan = config, plan
        self.io = config['capture']['thermal_io']
        self.th = sensors['thermal']
        self.channels = {}
        if not _registered:
            rep.WriterRegistry.register(ThermalFrameWriter)
            _registered = True
        tick = float(self.th['fps']) if self.th['render_mode'] == 'rtx_multitick' else 0.0
        for inst in thermal_instances(sensors):
            stream = inst['id']
            prm = thermal_camera_parameters(sensors, inst)
            cal = instrument_camera_calibration(prm, sensors['camera_defaults'],
                                                matrix_col(stage.GetPrimAtPath(paths.sensor(stream))), inst['frame'])
            intr = cal['intrinsics']
            d = intr['distortion']
            scale = float(self.th['render_fx_scale'])          # renderer focal correction (measured; see config)
            attrs = {LENS_ATTR + k: float(v) for k, v in dict(fx=intr['fx'] * scale, fy=intr['fy'] * scale, cx=intr['cx'], cy=intr['cy'],
                                                             k1=d['k1'], k2=d['k2'], p1=d['p1'], p2=d['p2'], k3=d['k3']).items()}
            from pxr import Gf
            attrs[LENS_ATTR + 'imageSize'] = Gf.Vec2i(intr['width'], intr['height'])
            attrs.update({'focalLength': float(intr['focal_mm']), 'horizontalAperture': float(intr['horizontal_aperture_mm']),
                          'verticalAperture': float(intr['horizontal_aperture_mm']) * intr['height'] / intr['width']})
            cam_path = paths.sensor_camera(stream)
            if not stage.GetPrimAtPath(cam_path).IsValid():
                raise RuntimeError(f'thermal camera missing from stage: {cam_path} (rebuild the scene: sim/scene.py)')
            camera = RtxCamera(cam_path, tick_rate=tick, schemas=[LENS_API], attributes=attrs)
            sensor = CameraSensor(camera, resolution=(intr['height'], intr['width']), annotators=[SEGMENTATION])
            writer = rep.WriterRegistry.get(ThermalFrameWriter.__name__, init_params=dict(capture=self, stream=stream))
            writer.attach([str(sensor.render_product.GetPath())])
            self.channels[stream] = dict(camera=camera, sensor=sensor, writer=writer, calibration=cal, params=prm,
                                         shape=(intr['height'], intr['width']), tick_rate=tick)
        self.writer = None
        # The writer stop() hands on to finish(), which reads the index after frames stop arriving. Set
        # here and not only in stop(), because `writer_ref_or_live()` reads it from the WORKER while a
        # pass runs: before 2026-12-20 the gate guaranteed that could not happen before stop(), and the
        # ungated preview path broke that guarantee -- 42 AttributeErrors in one probe dispatch, every
        # one of them a frame the viewer did not get.
        self.writer_ref = None
        # Whether on_frame() takes frames at all. Separate from `writer` on purpose: a pass may be running
        # without being saved, and then frames are still synthesised, counted and previewed (2026-12-19).
        self.accepting = False
        self.render_latency_s = 0.0               # set_render_latency(): measured multi-tick writer-path latency
        self.failure: BaseException | None = None
        self.stopped = True
        self.closed = False
        self.loop_timing: dict | None = None
        self.video_summaries: dict[str, dict] = {}

    @property
    def tick_rates(self) -> list[float]:
        """Render tick rates of the thermal cameras (0 = every update); the latency probe measures each."""
        return sorted({float(ch['tick_rate']) for ch in self.channels.values()})

    def set_render_latency(self, latency_s: float) -> None:
        """Measured latency of this delivery path (sim/acquisition/render_latency.py): frames are gated and stamped with their
        render-state time (SENSOR_FUSION "Time base: render-state time")."""
        self.render_latency_s = float(latency_s)

    def metadata(self, devices: dict, calibration: dict) -> None:
        th = self.th
        for stream, ch in self.channels.items():
            intr = ch['calibration']['intrinsics']
            devices[stream] = dict(
                kind=KIND, model=th['model'], profile=dict(th),
                effective=dict(resolution=[intr['width'], intr['height']], fps=th['fps'], hfov_deg=ch['params']['hfov_deg'],
                               vfov_deg=ch['params']['vfov_deg'], distortion=intr['distortion'], netd_mk=th['netd_mk'],
                               psf_sigma_px=th['synthesis']['psf_sigma_px'], bolometer_tau_s=th['synthesis']['bolometer_tau_s'],
                               kelvin_per_lsb=th['recording']['kelvin_per_lsb'], render_mode=th['render_mode'],
                               tick_rate_hz=ch['tick_rate']),
                synthesis=dict(model=MODEL, version=MODEL_VERSION, note='synthetic, not radiometrically calibrated'))
            calibration[stream] = ch['calibration']

    # ---- pass lifecycle --------------------------------------------------------------------------------------------
    def start(self, writer, *, origin_s: float, generation: str, epoch: int, publisher=None, defects=(),
              pass_id: str | None = None) -> None:
        """`writer` may be None: a live pass the operator chose not to save (2026-12-18). Frames are still
        synthesised, counted and previewed to the viewer; only the 16-bit PNG and the truth mask are not
        written. `pass_id` then supplies the identity the writer would have given."""
        if not self.stopped:
            raise RuntimeError('ThermalCapture.start: previous pass not stopped')
        if writer is None and pass_id is None:
            raise ValueError('ThermalCapture.start needs a writer or a pass_id')
        self.origin_s, self.publisher = origin_s, publisher
        self.identity = dict(generation=generation, epoch=epoch,
                             pass_id=writer.pass_id if writer is not None else pass_id)
        self.failure = None
        self.time_s = dict(callback=0.0, synth=0.0, wait=0.0)
        self.video_summaries = {}
        every = preview_every(self.th['fps'], self.th['preview']['rate_hz'])
        for stream, ch in self.channels.items():
            ch['schedule'] = FrameSchedule(*self.plan.window, float(self.th['fps']), step=self.plan.dt)
            ch['gate'] = DeliveryGate(ch['schedule'], ch['shape'], self.io['max_consecutive_bad_frames'],
                                      dtype=np.uint32, channels=None)
            # preview_unusable / preview_rate_skipped describe the ungated (viewer-only) path: frames
            # that could not be shown at all, and frames dropped to the browser's preview rate. Listed
            # at 0 rather than created on first use, so a pass that had none still says so.
            ch['counters'] = dict(outside_pass=0, write_failed=0, previews=0, fusion_only=0,
                                  preview_unusable=0, preview_rate_skipped=0)
            ch['ungated_seen'] = 0                  # ungated deliveries worth showing, for the preview rate
            ch['video'] = self._open_video(writer, stream, ch)
            ch['synth'] = ThermalSynthesizer(temperatures=self.cfg['temperatures'], scene_paths=self.cfg['scene']['paths'],
                                             thermal=self.th, seed=self.cfg['runtime']['seed'], stream=stream,
                                             defects=defects)
            ch['pool'] = ThreadPoolExecutor(max_workers=1, thread_name_prefix=f'{stream}-synth')   # frame order
            ch['slots'] = threading.BoundedSemaphore(self.io['max_pending_frames'])
            ch['futures'] = []
            ch['preview_every'] = every
        self.stopped = False
        self.writer = writer
        self.accepting = True

    def on_frame(self, stream: str, ref, ids, labels) -> None:
        """Writer callback (inside app.update()); failures are kept for check()."""
        ch = self.channels[stream]
        c = ch.get('counters')
        if c is None:
            return
        # `accepting`, not `writer is not None`: an unsaved live pass has no writer, and until 2026-12-19
        # every one of its frames was counted as outside_pass and dropped here -- so the viewer got no
        # thermal preview at all for a pass the operator chose not to save, which is exactly the case
        # start()'s docstring promises still previews. Only the PNG16 and the truth mask need a writer,
        # and _process already skips those when there is none.
        if not self.accepting or self.failure is not None:
            c['outside_pass'] += 1
            return
        t0 = time.perf_counter()
        prof = profiling.get()
        span = prof.span('thermal.callback', cat='sim', stream=stream)
        span.__enter__()
        try:
            data = ids.numpy() if hasattr(ids, 'numpy') else (None if ids is None else np.asarray(ids))
            to_sim_t = SimulationManager._simulation_manager_interface.get_simulation_time_at_time
            lat = self.render_latency_s           # render-state time = delivered reference time - render latency
            anomalies = ch['gate'].anomalies      # before accept(): tells the preview path whether the gate counted this one
            kept = ch['gate'].accept(ref, data, lambda r: float(to_sim_t(r)) - self.origin_s - lat)
            # The palette video is the main storage stream and runs past the cart's window; the
            # radiometric PNG16 below stays gated. Two streams, two purposes: the video is what a person
            # watches, the PNG16 is the measurement (the user's rule, 2026-12-18, PROJECT_SPEC
            # "相机数据的两条流"). Outside the window only the video is produced, so the extra cost is one
            # synthesis and one encode, not a second recording -- and once sealed, not even that: the
            # synthesis is skipped here rather than thrown away in _submit_video.
            # Outside the window (and that includes a sealed recording) the frame is still synthesised
            # when there is a video to record it or a viewer to show it [USER 2026-12-20]: the five
            # gantry cameras keep streaming to the browser through a dispatch, even though nothing of
            # what they see is being written. Before this, `kept is None` returned here and the two
            # thermal panels went dark in the viewer for the whole mission.
            if kept is None and (self.publisher is not None
                                 or (ch.get('video') is not None and not self.sealed)):
                self._ungated_frame(stream, ch, ref, data, dict(labels), float(to_sim_t(ref)), lat,
                                    anomalies_before=anomalies)
            if kept is None:
                return
            seq, sim_t = kept
            ref = (int(ref[0]), int(ref[1]))
            entry = dict(self.identity, stream=stream, instrument=True, kind=KIND, seq=seq, sim_t=sim_t,
                         raw_sim_t=float(to_sim_t(ref)), delivered_sim_t=sim_t + lat, render_latency_s=lat,
                         reference_time=dict(referenceTimeNumerator=ref[0], referenceTimeDenominator=ref[1]),
                         encoding=ENCODING, kelvin_per_lsb=float(self.th['recording']['kelvin_per_lsb']))
            frame = np.array(data, copy=True)
            id_to_path = {int(k): str(v) for k, v in dict(labels).items()}
            t1 = time.perf_counter()
            t1_ns = prof.now_ns()
            ch['slots'].acquire()                                 # back-pressure: the loop waits, never drops
            self.time_s['wait'] += time.perf_counter() - t1
            if prof.enabled:
                prof.interval('thermal.backpressure', t1_ns, cat='sim', stream=stream)
            future = ch['pool'].submit(self._process, stream, ch, frame, id_to_path, entry)
            future.add_done_callback(lambda _f, s=ch['slots']: s.release())
            ch['futures'].append(future)
        except BaseException as exc:  # noqa: BLE001 - surfaced by check() on the simulation loop
            self.failure = exc
            logger.exception('thermal %s: frame handling failed', stream)
        finally:
            span.__exit__(None, None, None)
            self.time_s['callback'] += time.perf_counter() - t0

    def _process(self, stream: str, ch: dict, ids: np.ndarray, id_to_path: dict, entry: dict) -> None:
        prof = profiling.get()
        t0 = time.perf_counter()
        with prof.span('thermal.synth', cat='sim', stream=stream):
            f = ch['synth'].frame(ids, id_to_path, entry['seq'])
        self.time_s['synth'] += time.perf_counter() - t0
        writer = self.writer_ref_or_live()
        if writer is not None:                   # None: this pass is not being saved
            with prof.span('thermal.write', cat='sim', stream=stream):
                writer.write_thermal_frame(stream, f.raw, entry)
                writer.write_thermal_mask(stream, entry['sim_t'], f.mask)
        self._submit_video(ch, f.observed_c, entry)
        if self.publisher is not None:
            pv = self.th['preview']
            preview_due = entry['seq'] % ch['preview_every'] == 0
            with prof.span('thermal.preview', cat='sim', stream=stream, preview=preview_due):
                # Two channels out of one frame, because they answer to different limits.
                #
                # FUSION gets EVERY frame. Its thermal mapping samples the frame nearest each scan, so
                # halving the frames halves the observations and doubles the time offset -- measured
                # 2026-12-18 that put detection on a knife edge and the same injected 70.9 C bearing was
                # found on some runs and missed on others (live saw 194 frames where an offline replay
                # of the same recording saw 402, and reported a 41.2 C maximum against 70.6 C). The
                # preview rate exists to limit what a BROWSER receives; it must not decide how much
                # data fusion sees.
                #
                # The browser keeps its configured rate, and only those frames carry the palette JPEG,
                # which is the expensive part of the payload. A fusion-only frame carries the
                # radiometric grid alone.
                live_entry, jpeg = live_frame(entry, f.observed_c, ch['calibration'], pv, time.time(),
                                              self.th['palettes'][pv['palette']],
                                              with_jpeg=preview_due)
                self.publisher.publish_frame(live_entry, jpeg)
            if preview_due:
                ch['counters']['previews'] += 1
            else:
                ch['counters']['fusion_only'] = ch['counters'].get('fusion_only', 0) + 1

    def _open_video(self, writer, stream: str, ch: dict):
        """The palette video of one thermal camera, or None when this pass records none.

        A VIEWING stream, never data: it is the iron-palette rendering at 8 bits, so temperatures are
        not recoverable from it. The radiometric PNG16 beside it is the measurement, and nothing that
        reads temperatures may read this (the user's rule, 2026-12-18).

        Until 2026-12-19 this read `sensors.rgb.video`, so these 640x480 heads were handed the Basler
        cameras' 2x2 binned 1224x1024 and switching the portal RGB video off switched the thermal video
        off with it. It now reads `sensors.thermal.video` and resolves it against this camera's own
        acquisition resolution and rate -- small enough that the binning the RGB cameras use would cost
        detail for nothing, which is why the configured resolution is null.
        """
        if writer is None:
            return None
        cfg = resolve_video_mapping(self.th['video'], self.cfg['sensors']['video_encoding'],
                                    native_resolution=self.th['resolution'],
                                    native_rate_hz=float(self.th['fps']))
        if not cfg['enabled']:
            return None
        ok, _ = video_stream.encoder_available()
        if not ok:
            return None
        codec, _ = video_stream.resolve_codec(cfg['codec'], cfg['fallback_codec'])
        return video_stream.VideoStream(
            writer.dir / f'{stream}{video_stream.SUFFIX}', cfg['rate_hz'],
            quality=cfg['quality'], max_queue=cfg['max_queue'], codec=codec,
            output_params=list(cfg['nvenc_params']) if codec.endswith('nvenc') else None)

    def _ungated_frame(self, stream: str, ch: dict, ref, data, labels: dict, raw_sim_t: float, lat: float,
                       *, anomalies_before: int) -> None:
        """Synthesise one frame the cadence gate rejected, for the video and the viewer. Never raises.

        The temperatures only exist after synthesis, which normally runs behind the gate, so a frame the
        window rejects has to be synthesised here to reach either. Done on the same worker pool as the
        gated frames, so it cannot block the simulation loop; a failure costs this one frame.

        Marked `recorded: False`: no PNG16 and no truth mask are written from it, and it carries no
        acquisition sequence number, so nothing downstream can mistake a preview for a sample.

        Two filters before the worker, because an ungated frame costs a full SYNTHESIS -- the most
        expensive thing this class does -- and it is the gate's rejects that come here, i.e. the ones
        nothing has vetted:

        * `gate.unusable` applies the gate's own rules for a missing reference time, a repeat, an empty
          buffer and a wrong shape. A render product delivering nothing would otherwise be synthesised,
          colourised and logged at the camera's full rate.
        * `preview_every` when there is no video to record: the browser's rate is lower than the
          camera's (`sensors.thermal.preview.rate_hz` against `fps`), and the gated path has always
          honoured it. A preview-only frame is produced for the browser alone, so synthesising one the
          browser does not want is pure cost. With a video open every frame is still synthesised: the
          recording's cadence is the camera's, not the viewer's.
        """
        video = ch.get('video')
        broken = ch['gate'].unusable(ref, data)
        if broken is not None:
            if ch['gate'].anomalies == anomalies_before:         # the gate did not already count it
                c = ch['counters']
                c['preview_unusable'] += 1
                if c['preview_unusable'] == 1 or c['preview_unusable'] % 100 == 0:
                    logger.warning('thermal %s: ungated frame unusable (%s); %d this pass',
                                   stream, broken, c['preview_unusable'])
            return
        if video is None:
            # Preview only: honour the browser's rate rather than the camera's.
            ch['ungated_seen'] += 1
            if (ch['ungated_seen'] - 1) % ch['preview_every']:
                ch['counters']['preview_rate_skipped'] += 1
                return
        entry = dict(self.identity, stream=stream, instrument=True, kind=KIND,
                     seq=len(video.index) if video is not None else 0,
                     sim_t=raw_sim_t - self.origin_s - lat,
                     raw_sim_t=raw_sim_t, delivered_sim_t=raw_sim_t - self.origin_s,
                     render_latency_s=lat, recorded=False, sealed=bool(self.sealed),
                     rendered_wall=time.time())
        frame = np.array(data, copy=True)
        try:
            # Tracked in `futures`, exactly like a gated frame. Before this the future was dropped on the
            # floor: `stop()` drained `futures` and shut the pool down, so an ungated frame still being
            # synthesised raced the pool shutdown and the video close that follows it -- a frame submitted
            # to an encoder that stop() had already closed. It also hid its own failures, because nothing
            # ever called `.result()`. The same bounded semaphore gives it the same back-pressure, so a
            # preview cannot queue without limit while the loop runs ahead.
            ch['slots'].acquire()
            try:
                future = ch['pool'].submit(self._encode_ungated_frame, stream, ch, frame,
                                           {int(k): str(v) for k, v in labels.items()}, entry)
            except BaseException:
                ch['slots'].release()              # the callback below never runs: give the slot back here
                raise
            future.add_done_callback(lambda _f, s=ch['slots']: s.release())
            ch['futures'].append(future)
        except Exception:  # noqa: BLE001 - neither a video frame nor a preview may cost the pass
            logger.exception('thermal %s: queueing an ungated frame failed', stream)

    def _encode_ungated_frame(self, stream: str, ch: dict, ids, id_to_path: dict, entry: dict) -> None:
        """Synthesise one frame, record it to the video and show it to the viewer. Worker thread; never raises."""
        try:
            f = ch['synth'].frame(ids, id_to_path, entry['seq'])
            self._submit_video(ch, f.observed_c, entry)
            self._publish_live(stream, ch, f, entry)
        except Exception:  # noqa: BLE001
            logger.exception('thermal %s: ungated frame failed', stream)

    def _publish_live(self, stream: str, ch: dict, f, entry: dict) -> None:
        """Send one ungated frame's preview to the viewer. Display only; never raises.

        Only the display channel: the FUSION channel carries recorded samples, and an ungated frame is
        not one. Sending it there would feed the thermal mapping frames that no manifest accounts for.
        """
        publisher = self.publisher
        if publisher is None:
            return
        try:
            pv = self.th['preview']
            # with_jpeg=True always: an ungated frame exists only to be LOOKED at. The gated path sends
            # some frames as a radiometric grid alone (the browser's rate is lower than the camera's),
            # but a frame with no picture in it would give the viewer nothing while still costing a
            # message.
            live_entry, jpeg = live_frame(entry, f.observed_c, ch['calibration'], pv, time.time(),
                                          self.th['palettes'][pv['palette']], with_jpeg=True)
            # The radiometric grid is what FUSION reads (fusion/thermal/frames.py takes
            # entry['radiometric'] as a temperature source). An ungated frame is not a recorded sample:
            # no manifest accounts for it and no PNG16 exists beside it, so it must not reach the
            # thermal mapping. Removed here rather than relying on a `recorded: False` flag that every
            # consumer would have to remember to check.
            live_entry.pop('radiometric', None)
            publisher.publish_frame(live_entry, jpeg)
        except Exception:  # noqa: BLE001
            logger.exception('thermal %s: live preview frame dropped; the pass continues', stream)

    def _submit_video(self, ch: dict, observed_c, entry: dict) -> None:
        """Colourise degrees C with the configured palette and record it. 8-bit: a picture, not data."""
        video = ch.get('video')
        if video is None or self.sealed:
            return                # sealed: the cart is parked and the robot's own video is the record
        pv = self.th['preview']
        try:
            rgb = colourise(observed_c, pv['range_c'], self.th['palettes'][pv['palette']])
            video.submit(np.ascontiguousarray(rgb), entry)
            if video.frames == 0 and video.failure is not None:
                logger.error('thermal %s: the video encoder rejected the first frame: %s',
                             entry.get('stream'), video.failure)
        except Exception:  # noqa: BLE001 - the video must never cost the radiometric record
            logger.exception('thermal %s: video frame rejected; the recording continues', entry.get('stream'))

    def writer_ref_or_live(self):
        return self.writer if self.writer is not None else self.writer_ref

    def set_rendering(self, enabled: bool) -> dict:
        """Start or stop rendering every camera of this capture (sim/acquisition/camera_common.py).

        Used when the gantry's recording is sealed and the session turns to a robot mission: the cart has
        gone, nothing reads these frames, and rendering them is the loop's dominant cost (measured
        2026-12-20: the five gantry cameras are 56.89 of 65.44 ms per update). Resuming is clean -- every
        camera delivered a correct frame again after 20 updates, with no black frames.
        """
        return set_channels_rendering(self.channels, enabled, label='thermal')

    def check(self) -> None:
        if self.failure is not None:
            raise RuntimeError(f'thermal capture failed: {self.failure}') from self.failure

    def stop(self) -> None:
        """End of acquisition (idempotent): no new frames; every queued frame synthesised and written (errors kept).

        `futures` holds the ungated viewer frames as well as the gated ones, so this drains both and the
        pool shuts down with nothing in flight. An ungated frame reports no error here because
        `_encode_ungated_frame` handles its own (a preview must never fail a pass); draining it is about
        not closing its video and its pool underneath it.
        """
        if self.stopped:
            return
        self.writer_ref, self.writer = self.writer, None
        self.accepting = False            # closes on_frame(); the writer is kept in writer_ref for finish()
        self.stopped = True
        self.process_errors = []
        for stream, ch in self.channels.items():
            for f in ch['futures']:
                try:
                    f.result()
                except Exception as exc:  # noqa: BLE001 - reported by finish(), pass marked incomplete
                    self.process_errors.append(f'{stream}: {type(exc).__name__}: {exc}')
                    ch['counters']['write_failed'] += 1
            ch['futures'] = []
            ch['pool'].shutdown(wait=True)
            # After the pool, so every synthesised frame has reached the encoder.
            if ch.get('video') is not None:
                self.video_summaries[stream] = ch['video'].close()
                ch['video'] = None

    def finish(self, streams: dict, diagnostics: dict) -> list[str]:
        self.stop()
        errors = list(self.process_errors)
        if self.failure is not None:
            errors.append(f'thermal capture failed: {type(self.failure).__name__}: {self.failure}')
        writer = self.writer_ref
        events = dict(model=MODEL, model_version=MODEL_VERSION, streams={})
        for stream, ch in self.channels.items():
            # A pass that was not saved has no index and no instance table to write; the diagnostics
            # below still describe what the cameras delivered.
            index = writer.frame_index.get(stream, []) if writer is not None else []
            if writer is not None:
                writer.write_thermal_instances(stream, ch['synth'].instances())
            ev = ch['synth'].events()
            events['defects'] = ev['defects']
            events['streams'][stream] = ev
            s = ch['schedule']
            streams[stream] = dict(kind=KIND, instrument=True, directory=stream, index='frames.json', encoding=ENCODING,
                                   unit='K', kelvin_per_lsb=float(self.th['recording']['kelvin_per_lsb']), frames=len(index),
                                   frames_per_sim_s=float(self.th['fps']), resolution=[ch['shape'][1], ch['shape'][0]])
            # The palette video beside the radiometric frames: a VIEWING stream covering the whole pass,
            # the robot's dispatch included. Temperatures are not recoverable from it -- it is 8-bit
            # colour. Anything that reads temperatures reads the PNG16 above.
            video = self.video_summaries.get(stream)
            if video is not None:
                streams[stream]['video'] = dict(
                    video, palette=self.th['preview']['palette'],
                    range_c=list(self.th['preview']['range_c']),
                    note='continuous palette video for viewing (8-bit, lossy); temperatures come from '
                         'the radiometric PNG16 frames above, never from this')
            diagnostics[stream] = dict(frames_expected=s.expected, frames_expected_nominal=s.expected_nominal,
                                       frames_kept=len(index), frames_missing=s.expected - len(index),
                                       deliveries=dict(ch['gate'].counters, **ch['counters']))
        # Guarded like the two writes above: an unsaved pass has no writer, and this was the one call in
        # the method that still assumed one, so finishing an unsaved pass raised AttributeError here
        # after the frames had been synthesised and previewed correctly (2026-12-19).
        if writer is not None:
            writer.write_thermal_events(events)
        n = max(sum(ch['gate'].counters['kept'] for ch in self.channels.values()), 1)
        self.loop_timing = dict(callback_ms_per_kept_frame=round(self.time_s['callback'] * 1e3 / n, 3),
                                synth_ms_per_frame=round(self.time_s['synth'] * 1e3 / n, 3),
                                backpressure_wait_s=round(self.time_s['wait'], 3))
        return errors

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self.stop()
            for e in getattr(self, 'process_errors', []):
                logger.error('thermal: %s (during cleanup)', e)
        finally:
            for ch in self.channels.values():
                try:
                    ch['writer'].detach()
                except Exception:  # noqa: BLE001
                    logger.exception('thermal writer detach failed')
