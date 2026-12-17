"""Thermal stream content: a recorded pass at 30 Hz, stream metadata as the live channel publishes it,
one frame entry and one hotspot record.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, Run, RunWriter
from portal_core.sensors import thermal as th


PREVIEW = dict(rate_hz=15.0, range_c=[0.0, 100.0], palette='iron', jpeg_quality=80, grid=[16, 12])
STOPS = [[0.0, 0, 0, 10], [0.5, 184, 36, 107], [1.0, 255, 253, 232]]


def thermal_run(tmp: str, n: int = 6) -> Run:
    """Recorded pass with one thermal stream at 30 Hz (64 x 48) and one LiDAR scan."""
    w = RunWriter(Path(tmp))
    for k in range(n):
        t = 1.0 + k / 30
        entry = dict(generation='g', epoch=1, pass_id=w.pass_id, stream='thermal_left', instrument=True, kind='thermal',
                     seq=k + 1, sim_t=t, raw_sim_t=t, reference_time=dict(referenceTimeNumerator=0, referenceTimeDenominator=1),
                     encoding='png16_kelvin', kelvin_per_lsb=0.01)
        w.write_thermal_frame('thermal_left', th.celsius_to_raw(np.full((48, 64), 20.0 + k), 0.01), entry)
    pts = np.zeros(3, dtype=LIDAR_DTYPE)
    w.write_lidar_scan('lidar_left', pts, 1.0, 1.1, {})
    w.finish(dict(streams={'thermal_left': dict(kind='thermal', instrument=True, directory='thermal_left',
                                                encoding='png16_kelvin', unit='K', kelvin_per_lsb=0.01),
                           'lidar_left': dict(kind='lidar')},
                  devices={'thermal_left': dict(kind='thermal', profile=dict(fps=30.0, preview=PREVIEW, palettes=dict(iron=STOPS)),
                                            effective=dict(fps=30.0))},
                  calibration={'thermal_left': dict(instrument=True, frame_id='thermal_left')}))
    return Run(w.dir)


def preview_meta(fps=30.0, rate=15.0):
    """Meta as the live channel / gateway replay publish it (production shape: sim.preview_streams)."""
    from portal_core.sensors.thermal import preview_streams
    devices = {s: dict(kind='thermal', profile=dict(fps=fps, preview=dict(rate_hz=rate)), effective=dict(fps=fps))
               for s in ('thermal_left', 'thermal_right')}
    return dict(pass_id='p', devices=devices, streams=preview_streams(devices))


def make_synthetic_thermal_frame_entry(*, stream='thermal_left', seq=1, sim_t=1.2, temp_img=None):
    if temp_img is None:
        temp_img = np.full((480, 640), 24.0, dtype=np.float64)
        temp_img[200:280, 280:360] = 75.5
    grid = th.radiometric_grid(temp_img, (160, 120))
    entry = dict(
        generation='g-m3', epoch=1, pass_id='pass_m3_synth', stream=stream, instrument=True, kind='thermal',
        seq=seq, sim_t=sim_t, raw_sim_t=sim_t,
        reference_time=dict(referenceTimeNumerator=int(round(sim_t * 30)), referenceTimeDenominator=30),
        width=640, height=480, encoding='png16_kelvin', kelvin_per_lsb=0.01,
        camera={}, palette='iron', range_c=[15.0, 80.0], radiometric=grid, rendered_wall=100.0,
    )
    th.validate_frame_entry(entry, live=True)
    return entry


def make_synthetic_hotspot(**kw):
    h = dict(
        id=0, side='left',
        centroid_cart_m=[-0.266, 0.4655, 0.114],
        bbox_cart_m=dict(min=[-0.31, 0.42, 0.08], max=[-0.22, 0.50, 0.15]),
        centroid_rel_m=[-0.266, 0.4655, 0.114],
        n_voxels=18, t_peak_c=76.2, t_stat_c=71.8, t_reference_c=26.5, delta_c=45.3,
        part='bearing_1_left', part_distance_m=0.0,
        evidence=dict(streams=['thermal_left', 'lidar_left'], frame_seqs=[12, 14, 16], t_first=2.1, t_last=2.5),
        state='candidate',
    )
    h.update(kw)
    th.validate_hotspot(h)
    return h
