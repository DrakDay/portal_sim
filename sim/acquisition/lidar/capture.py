"""The gantry's RTX LiDARs on the capture stage: create them, receive their scans, write them. Needs Kit.

Taken out of `sim/acquisition/session.py`, where it sat beside the RGB and thermal captures without being one.
`RgbCapture` and `ThermalCapture` each own their cameras, their writer and their teardown; the LiDARs
alone were spread across the session, which is why every stream name in that file was spelled
`f'lidar_{side}'` by hand.

**Stream names come from the configured instrument, never from the side.** `LidarCapture.stream(side)`
reads `sensors.instances`, so renaming an instrument renames its stream, its directory and its
calibration entry together. The shipped configuration happens to make the two agree (`lidar_left` has
`side: left`), which is exactly why the coupling went unnoticed: an installation with `os0_port`/
`os0_starboard` would have written scans under names nothing else in the project knew.
"""
from __future__ import annotations

import logging
import time

import numpy as np
import omni.replicator.core as rep
import omni.timeline
from isaacsim.sensors.experimental.rtx import (Lidar, LidarSensor, parse_generic_model_output_data,
                                               parse_stable_id_map_data)
from pxr import Usd, UsdGeom

from portal_core import profiling
from sim.acquisition.lidar.returns import StableIdTable, object_id_words, rtx_hidden_body_ids

logger = logging.getLogger(__name__)

_registered = False


class ScanWriter(rep.Writer):
    """Keeps every non-empty GenericModelOutput scan in memory (raw arrays + object IDs) and hands it to the session."""

    def __init__(self, session=None, side: str = '?'):
        self.data_structure = 'renderProduct'
        self.annotators = [rep.annotators.get('GenericModelOutput'), rep.annotators.get('StableIdMap')]
        self.session, self.side, self.scans, self.stable_ids, self.empty = session, side, [], {}, 0
        self.id_table = StableIdTable()                  # rebuilt only when the stable-ID map grows

    def write(self, data):
        t0 = time.perf_counter()
        try:
            with profiling.get().span('lidar.callback', cat='sim', side=self.side):
                self._handle(data)
        finally:
            if self.session is not None:
                self.session.step_time['lidar_callback_s'] += time.perf_counter() - t0

    def _handle(self, data):                         # not _write: that name is Replicator's internal Writer method
        tl = omni.timeline.get_timeline_interface()
        for d in data.get('renderProducts', {}).values():
            sid = d.get('StableIdMap')
            sid = sid.get('data') if isinstance(sid, dict) else sid
            if sid is not None:
                self.stable_ids.update(parse_stable_id_map_data(sid))
            raw = d.get('GenericModelOutput')
            raw = raw.get('data') if isinstance(raw, dict) else raw
            if raw is None:
                continue
            g = parse_generic_model_output_data(raw)
            n = int(g.numElements)
            if not n:
                self.empty += 1
                continue
            self.scans.append(dict(
                delivered_timeline_s=float(tl.get_current_time()), ts_ns=int(g.timestampNs),
                render_latency_s=self.session.render_latency_s if self.session is not None else 0.0,
                frame_start_ns=int(g.frameStart.timestampNs), frame_end_ns=int(g.frameEnd.timestampNs),
                coords=str(g.elementsCoordsType),
                az=np.array(g.x[:n], np.float64), el=np.array(g.y[:n], np.float64), r=np.array(g.z[:n], np.float64),
                intensity=np.array(g.scalar[:n], np.float32), ring=np.array(g.channelId[:n], np.uint16),
                off_ns=np.array(g.timeOffsetNs[:n], np.int64),
                obj=None, obj_words=object_id_words(g.objId, n) if g.objId is not None else None,
                id_table=self.id_table))
            self.session.on_scan(self.side, self.scans[-1], self.stable_ids)


def register_writer() -> None:
    """Register ScanWriter with Replicator once per process.

    Guarded like `RgbCapture`'s and `ThermalCapture`'s: `rep.WriterRegistry.register` was called on every
    `CaptureSession`, and a live session builds several in one process.
    """
    global _registered
    if not _registered:
        rep.WriterRegistry.register(ScanWriter)
        _registered = True


class LidarCapture:
    """The LiDARs of one capture: their prims, their runtimes and their ScanWriters.

    Created by the session once the stage is open; `sensors` is the per-side table every later step
    (device metadata, calibration, raycast contexts, scan writing) reads.
    """

    def __init__(self, stage, cfg: dict, paths, lidar_ids: dict, capture_lidar: dict, lidar_cfg: dict):
        """`stage` may be None: the session builds this at construction, before a stage exists, so that
        `stream(side)` answers from the start. Naming must not wait for the sensors -- the live session
        asks for a stream name while deciding what to publish, which happens on paths that never reach
        `create()`."""
        self.stage, self.cfg, self.paths = stage, cfg, paths
        # side -> the configured instrument. Every stream name below comes from here.
        self.lidar_ids = dict(lidar_ids)
        self.cap_lidar, self.lidar_cfg = capture_lidar, lidar_cfg
        self.sensors: dict[str, dict] = {}
        self.hidden: list[str] = []

    # ---- naming ----------------------------------------------------------------------------------
    def stream(self, side: str) -> str:
        """This side's stream name: the configured instrument's id, not 'lidar_' + side."""
        return self.lidar_ids[side]['id']

    @property
    def streams(self) -> dict[str, str]:
        """side -> stream name, for every captured side."""
        return {side: self.stream(side) for side in self.sensors}

    # ---- stage setup -----------------------------------------------------------------------------
    def bind_stage(self, stage) -> None:
        """Give this capture the stage it will create its sensors on."""
        self.stage = stage

    def hide_sensor_bodies(self, session_layer) -> list[str]:
        """Session-layer invisibility for RTX: every LiDAR housing (RTX cannot hide a body from one LiDAR only;
        capture.yaml lidar_bodies decides which LiDAR sees which body, in the return processing) and the housings of
        sensor types not listed in capture.yaml other_sensor_bodies. Returns hidden paths."""
        ids = rtx_hidden_body_ids(self.cfg['sensors']['instances'], self.cap_lidar['other_sensor_bodies'])
        with Usd.EditContext(self.stage, session_layer):
            for body in (self.paths.sensor_body(i) for i in ids):
                UsdGeom.Imageable(self.stage.GetPrimAtPath(body)).MakeInvisible()
                self.hidden.append(body)
        return self.hidden

    def create(self, session, session_layer) -> dict:
        """Create one RTX LiDAR per captured side, with a ScanWriter attached. Returns the sensor table."""
        register_writer()
        lidar_cfg = self.lidar_cfg
        for side in self.cap_lidar['sides']:
            lidar = Lidar.create(path=self.paths.sensor_child(self.stream(side), self.cap_lidar['prim_name']),
                                 config=lidar_cfg['sim_config'], variant=lidar_cfg['sim_variant'],
                                 aux_output_level=lidar_cfg['aux_output_level'],
                                 attributes=lidar_cfg['sim_attribute_overrides'])
            # The sensor's own visual mesh (os0_mesh) is hit at 5 cm otherwise; hidden from RTX like the housings.
            # The asset is <prim_name>/sensor (OmniLidar, = lidar.prims[0]) next to <prim_name>/os0_mesh: hide from the parent.
            with Usd.EditContext(self.stage, session_layer):
                for q in Usd.PrimRange(lidar.prims[0].GetParent()):
                    if q.IsA(UsdGeom.Gprim):
                        UsdGeom.Imageable(q).MakeInvisible()
                        self.hidden.append(str(q.GetPath()))
            runtime = LidarSensor(lidar, annotators=['generic-model-output'])
            self.sensors[side] = dict(prim=lidar.prims[0], runtime=runtime,
                                      writer=runtime.attach_writer('ScanWriter', session=session, side=side))
        return self.sensors

    # ---- observation metadata --------------------------------------------------------------------
    def describe_devices(self, devices: dict, calibration: dict, matrix_col) -> None:
        """Fill in what is known before acquisition (also the live channel's meta message)."""
        lidar_cfg = self.lidar_cfg
        for side, s in self.sensors.items():
            stream, prim = self.stream(side), s['prim']
            s['attrs'] = attrs = {a.GetName(): a.Get() for a in prim.GetAttributes()
                                  if a.GetName().startswith('omni:sensor:Core:')}
            attr_el = attrs.get('omni:sensor:Core:emitterState:s001:elevationDeg')
            devices[stream] = dict(
                kind='lidar', sim_variant=lidar_cfg['sim_variant'],
                native_channels=int(attrs['omni:sensor:Core:numberOfChannels']),
                scan_period_ns=round(1e9 / float(attrs['omni:sensor:Core:scanRateBaseHz'])),
                emitter_elevation_deg_attr=[float(v) for v in attr_el] if attr_el is not None else None,
                resolved_attributes={k: (v if isinstance(v, (int, float, str, bool)) else str(v)[:120])
                                     for k, v in attrs.items() if 'emitterState' not in k},
                hardware=dict(revision=lidar_cfg['hardware_revision'], channels=lidar_cfg['channels'],
                              beam_spacing=lidar_cfg['beam_spacing'], min_range_m=lidar_cfg['min_range_m'],
                              horizontal_resolution=lidar_cfg['horizontal_resolution'],
                              rotation_hz=lidar_cfg['rotation_hz'], range_noise=lidar_cfg['range_noise']))
            calibration[stream] = dict(frame_id=self.lidar_ids[side]['frame'],
                                       sensor_to_portal=matrix_col(prim),
                                       source='USD world transform of the simulated sensor prim (ideal mount)')

    def sensor_pose(self, calibration: dict) -> dict:
        """side -> (R sensor->portal, origin in portal frame), from the calibration just described."""
        pose = {}
        for side in self.sensors:
            T = np.asarray(calibration[self.stream(side)]['sensor_to_portal'], float)
            pose[side] = (T[:3, :3], T[:3, 3])
        return pose

    def far_m(self) -> float:
        return float(next(iter(self.sensors.values()))['attrs']['omni:sensor:Core:farRangeM'])

    def scan_period_ns(self, devices: dict) -> dict[str, int]:
        """stream -> scan period, which a streamed scan's end time needs."""
        return {self.stream(side): devices[self.stream(side)]['scan_period_ns'] for side in self.sensors}
