"""RGB instrument render products on the existing stage and continuous acquisition timeline."""
from __future__ import annotations

import time

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Gf, Sdf, Usd, UsdGeom

from portal_core.camera import (distortion_is_zero, instrument_camera_calibration, rgb_acquisition_parameters,
                                rgb_device_record)
from portal_core.image_stream import FrameSchedule, JpegPublisher, PngSink

# Isaac Sim 6 RTX lens model matching portal_core.camera.distort_normalized (OpenCV pinhole, Brown-Conrady).
OPENCV_PINHOLE_API = 'OmniLensDistortionOpenCvPinholeAPI'
OPENCV_PINHOLE_ATTR = 'omni:lensdistortion:opencvPinhole:'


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


class _Timing:
    """Wall-time accounting of the RGB work done on the simulation loop (seconds, summed over capture() calls)."""

    def __init__(self):
        self.calls = 0
        self.total = dict(readback=0.0, copy=0.0, png_submit=0.0, jpeg_submit=0.0)

    def summary(self, png: PngSink, jpeg: JpegPublisher | None) -> dict:
        n = max(self.calls, 1)
        return dict(capture_calls=self.calls, **{f'{k}_ms_per_call': round(v * 1e3 / n, 3) for k, v in self.total.items()},
                    png_backpressure_wait_s=round(png.wait_s, 3),
                    live_jpeg_dropped=jpeg.dropped if jpeg else 0, live_jpeg_published=jpeg.published if jpeg else 0)


class RgbCapture:
    def __init__(self, stage, config: dict, paths, plan, matrix_col, *, profile_name='dataset'):
        sensors = config['sensors']
        self.profile_name = profile_name
        self.io = config['capture']['rgb_io']
        self.plan, self.channels = plan, {}
        defaults = sensors['camera_defaults']
        for inst in sensors['instances']:
            if inst['type'] != 'rgb':
                continue
            profile = rgb_acquisition_parameters(sensors, inst, profile_name)
            stream = inst['id']
            path = paths.sensor_camera(stream)
            cam = UsdGeom.Camera(stage.GetPrimAtPath(path))
            if not cam.GetPrim().IsValid():
                raise RuntimeError(f'RGB camera missing from stage: {path}')
            calibration = instrument_camera_calibration(
                profile, defaults, matrix_col(stage.GetPrimAtPath(paths.sensor(stream))), inst['frame'])
            intr = calibration['intrinsics']
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                cam.GetHorizontalApertureAttr().Set(defaults['horizontal_aperture_mm'])
                cam.GetVerticalApertureAttr().Set(defaults['horizontal_aperture_mm'] * intr['height'] / intr['width'])
                cam.GetFocalLengthAttr().Set(intr['focal_mm'])
                cam.CreateShutterOpenAttr(0.0)
                cam.CreateShutterCloseAttr(profile['exposure_s'] * stage.GetTimeCodesPerSecond())
                optics = _apply_lens_distortion(cam, intr)
            resolution = tuple(profile['resolution'])
            product = rep.create.render_product(path, resolution)
            rgb = rep.AnnotatorRegistry.get_annotator('rgb')
            reference = rep.AnnotatorRegistry.get_annotator('ReferenceTime')
            rgb.attach(product)
            reference.attach(product)
            self.channels[stream] = dict(product=product, rgb=rgb, reference=reference, calibration=calibration,
                                         profile=profile, optics=optics, shape=(resolution[1], resolution[0]))
        self.writer = None
        self.png: PngSink | None = None
        self.jpeg: JpegPublisher | None = None
        self.loop_timing: dict | None = None

    def metadata(self, devices: dict, calibration: dict) -> None:
        for stream, channel in self.channels.items():
            devices[stream] = rgb_device_record(channel['profile'], channel['calibration'], channel['optics'])
            calibration[stream] = channel['calibration']

    def start(self, writer, *, origin_s: float, generation: str, epoch: int) -> None:
        self.writer, self.origin_s = writer, origin_s
        self.identity = dict(generation=generation, epoch=epoch, pass_id=writer.pass_id)
        self.png = PngSink(self.io['png_threads'], self.io['max_pending_png'])
        self.timing = _Timing()
        for channel in self.channels.values():
            channel['schedule'] = FrameSchedule(*self.plan.window, channel['profile']['fps'])

    def capture(self, publisher=None) -> None:
        if self.writer is None:
            return
        timing, clock = self.timing, time.perf_counter
        timing.calls += 1
        if publisher is not None and self.jpeg is None:
            any_profile = next(iter(self.channels.values()))['profile']
            self.jpeg = JpegPublisher(publisher, any_profile['jpeg_quality'], self.io['live_jpeg_queue'])
        for stream, channel in self.channels.items():
            t0 = clock()
            ref = channel['reference'].get_data()
            if not ref or not ref['referenceTimeDenominator']:
                continue
            raw_t = SimulationManager._simulation_manager_interface.get_simulation_time_at_time(
                (ref['referenceTimeNumerator'], ref['referenceTimeDenominator']))
            sim_t = float(raw_t) - self.origin_s
            seq = channel['schedule'].peek(sim_t)
            if seq is None:                      # not a new cadence slot: skip the host readback entirely
                timing.total['readback'] += clock() - t0
                continue
            data = np.asarray(channel['rgb'].get_data())
            t1 = clock()
            timing.total['readback'] += t1 - t0
            if data.ndim != 3 or data.shape[:2] != channel['shape']:
                continue
            channel['schedule'].commit(seq)
            if data.dtype != np.uint8 or data.shape[2] not in (3, 4):
                raise RuntimeError(f'{stream}: unexpected rgb annotator buffer {data.dtype} {data.shape}')
            rgb = np.array(data, copy=True, order='C')   # owned contiguous copy (memcpy); alpha dropped in the workers
            t2 = clock()
            timing.total['copy'] += t2 - t1
            entry = dict(self.identity, stream=stream, instrument=True, seq=seq, sim_t=sim_t,
                         raw_sim_t=float(raw_t), reference_time={k: int(v) for k, v in ref.items()},
                         exposure_s=channel['profile']['exposure_s'], rendered_wall=time.time())
            self.png.submit(self.writer, stream, rgb, entry, channel['profile']['png_compress_level'])
            t3 = clock()
            timing.total['png_submit'] += t3 - t2
            if self.jpeg is not None:
                self.jpeg.submit(rgb, dict(entry, camera=channel['calibration'], width=rgb.shape[1], height=rgb.shape[0]))
                timing.total['jpeg_submit'] += clock() - t3

    def finish(self, streams: dict, diagnostics: dict) -> None:
        if self.png is not None:
            self.png.drain()                     # every indexed frame is on disk before the manifest is written
            self.png.close()
        for stream, channel in self.channels.items():
            schedule = channel['schedule']
            streams[stream] = dict(kind='rgb', instrument=True, directory=stream, index='frames.json',
                                   encoding='PNG', frames=schedule.received, frames_per_sim_s=channel['profile']['fps'],
                                   resolution=channel['profile']['resolution'])
            diagnostics[stream] = dict(frames_expected=schedule.expected, frames_kept=schedule.received,
                                       frames_missing=schedule.missing)
        self.loop_timing = self.timing.summary(self.png, self.jpeg)
        self.writer = None

    def close(self) -> None:
        if self.png is not None:
            self.png.close()
        if self.jpeg is not None:
            self.jpeg.close()
        for channel in self.channels.values():
            channel['rgb'].detach(channel['product'])
            channel['reference'].detach(channel['product'])
            channel['product'].destroy()
