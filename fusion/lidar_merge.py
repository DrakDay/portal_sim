"""Dual-LiDAR merge in the portal frame for a shared time window (M1, no motion compensation yet)."""
from __future__ import annotations

import numpy as np

from portal_core import LidarProfile, Run, select_points, sensor_to_portal


def merge_window(run: Run, t0: float, t1: float, streams: list[str] | None = None,
                 lidar_cfg: dict | None = None) -> dict:
    """Points with t0 <= t < t1 from each stream, emulated device applied when lidar_cfg is given.

    Returns xyz (N x 3, portal frame), source (index into 'streams'), t, ring, intensity, and per-stream counts.
    """
    streams = streams or run.lidar_streams
    parts, counts = [], {}
    for k, stream in enumerate(streams):
        profile = LidarProfile.from_config(lidar_cfg, run.manifest['devices'][stream]) if lidar_cfg else None
        T = run.sensor_to_portal(stream)
        n = 0
        for entry in run.scans(stream):
            if entry['t_end'] <= t0 or entry['t_start'] >= t1:
                continue
            pts = select_points(run.load_scan(stream, entry), profile)
            pts = pts[(pts['t'] >= t0) & (pts['t'] < t1)]
            if len(pts):
                parts.append((k, pts, sensor_to_portal(pts, T)))
                n += len(pts)
        counts[stream] = n
    if not parts:
        return dict(xyz=np.zeros((0, 3)), source=np.zeros(0, int), t=np.zeros(0), ring=np.zeros(0, int),
                    intensity=np.zeros(0), streams=streams, counts=counts)
    return dict(xyz=np.vstack([p[2] for p in parts]), source=np.concatenate([np.full(len(p[1]), p[0]) for p in parts]),
                t=np.concatenate([p[1]['t'] for p in parts]), ring=np.concatenate([p[1]['ring'] for p in parts]),
                intensity=np.concatenate([p[1]['intensity'] for p in parts]), streams=streams, counts=counts)
