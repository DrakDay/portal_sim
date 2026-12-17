"""A recorded LiDAR pass built from explicit points (128-beam device, two streams)."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, Run, RunWriter


NATIVE_ELEVATIONS = list(np.linspace(44.5, -44.5, 128))


def lidar_run(root: Path, scans: dict) -> Run:
    w = RunWriter(root)
    dev = dict(kind='lidar', native_channels=128, scan_period_ns=100_000_000, emitter_elevation_deg_attr=NATIVE_ELEVATIONS,
               ring_elevation_deg=NATIVE_ELEVATIONS)
    for stream, items in scans.items():
        for t0, pts in items:
            w.write_lidar_scan(stream, pts, t0, t0 + 0.1, {})
    w.write_truth('cart_trajectory.csv', 't,cart_x\n')
    eye = np.eye(4).tolist()
    w.finish(dict(streams={s: dict(kind='lidar') for s in scans}, devices={s: dev for s in scans},
                  calibration={s: dict(sensor_to_portal=eye) for s in scans}, plan=dict(secret=1)))
    return Run(w.dir)


def lidar_points(xyz, t, ring=0):
    p = np.zeros(len(xyz), LIDAR_DTYPE)
    p['x'], p['y'], p['z'] = xyz.T
    p['t'], p['ring'] = t, ring
    return p
