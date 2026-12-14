"""RGB instrument render products on the existing stage and continuous acquisition timeline."""
from __future__ import annotations

import time

import numpy as np
import omni.replicator.core as rep
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Usd, UsdGeom

from portal_core.camera import instrument_camera_calibration, sensor_parameters
from portal_core.image_stream import FrameSchedule, encode_jpeg


class RgbCapture:
    def __init__(self, stage, config: dict, paths, plan, matrix_col, *, profile_name='dataset'):
        self.profile = dict(config['sensors']['rgb'])
        workloads = self.profile.pop('profiles')
        self.profile.update(workloads[profile_name], name=profile_name)
        self.plan, self.channels = plan, {}
        defaults = config['sensors']['camera_defaults']
        for inst in config['sensors']['instances']:
            if inst['type'] != 'rgb':
                continue
            profile = sensor_parameters(config['sensors'], inst)
            profile.pop('profiles')
            profile.update(workloads[profile_name], name=profile_name)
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
                cam.CreateShutterCloseAttr(self.profile['exposure_s'] * stage.GetTimeCodesPerSecond())
            product = rep.create.render_product(path, tuple(self.profile['resolution']))
            rgb = rep.AnnotatorRegistry.get_annotator('rgb')
            reference = rep.AnnotatorRegistry.get_annotator('ReferenceTime')
            rgb.attach(product)
            reference.attach(product)
            self.channels[stream] = dict(product=product, rgb=rgb, reference=reference, calibration=calibration, profile=profile)
        self.writer = None

    def metadata(self, devices: dict, calibration: dict) -> None:
        for stream, channel in self.channels.items():
            devices[stream] = dict(kind='rgb', profile=channel['profile'], output_pixel_format='rgb8',
                                   optics='ideal pinhole, no distortion; rendered RGB, not raw Bayer')
            calibration[stream] = channel['calibration']

    def start(self, writer, *, origin_s: float, generation: str, epoch: int) -> None:
        self.writer, self.origin_s = writer, origin_s
        self.identity = dict(generation=generation, epoch=epoch, pass_id=writer.pass_id)
        for channel in self.channels.values():
            channel['schedule'] = FrameSchedule(*self.plan.window, self.profile['fps'])

    def capture(self, publisher=None) -> None:
        if self.writer is None:
            return
        for stream, channel in self.channels.items():
            ref = channel['reference'].get_data()
            if not ref or not ref['referenceTimeDenominator']:
                continue
            raw_t = SimulationManager._simulation_manager_interface.get_simulation_time_at_time(
                (ref['referenceTimeNumerator'], ref['referenceTimeDenominator']))
            sim_t = float(raw_t) - self.origin_s
            data = np.asarray(channel['rgb'].get_data())
            if data.ndim != 3 or data.shape[:2] != tuple(reversed(self.profile['resolution'])):
                continue
            seq = channel['schedule'].select(sim_t)
            if seq is None:
                continue
            rgb = np.ascontiguousarray(data[..., :3], dtype=np.uint8)
            entry = dict(self.identity, stream=stream, instrument=True, seq=seq, sim_t=sim_t,
                         raw_sim_t=float(raw_t), reference_time={k: int(v) for k, v in ref.items()},
                         exposure_s=self.profile['exposure_s'], rendered_wall=time.time())
            self.writer.write_rgb_frame(stream, rgb, entry)
            if publisher is not None:
                jpeg = encode_jpeg(rgb, self.profile['jpeg_quality'])
                publisher.publish_frame(dict(entry, camera=channel['calibration'], width=rgb.shape[1],
                                             height=rgb.shape[0], jpeg_bytes=len(jpeg)), jpeg)

    def finish(self, streams: dict, diagnostics: dict) -> None:
        for stream, channel in self.channels.items():
            schedule = channel['schedule']
            streams[stream] = dict(kind='rgb', instrument=True, directory=stream, index='frames.json',
                                   encoding='PNG', frames=schedule.received, frames_per_sim_s=self.profile['fps'])
            diagnostics[stream] = dict(frames_expected=schedule.expected, frames_kept=schedule.received,
                                       frames_missing=schedule.missing)
        self.writer = None

    def close(self) -> None:
        for channel in self.channels.values():
            channel['rgb'].detach(channel['product'])
            channel['reference'].detach(channel['product'])
            channel['product'].destroy()
