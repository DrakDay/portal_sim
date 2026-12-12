"""Merge corresponding LiDAR scans in the portal frame without motion compensation."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from portal_core import LidarProfile, Run, select_mask, sensor_to_portal


@dataclass(frozen=True)
class MergedScans:
    xyz: np.ndarray
    source: np.ndarray
    ring: np.ndarray
    masks: dict[str, np.ndarray]


def merge_scans(run: Run, entries: dict[str, dict], profiles: dict[str, LidarProfile | None]) -> MergedScans:
    """Merge one scan per stream in entry order and retain masks for aligned per-return attributes."""
    xyz, sources, rings = [], [], []
    masks = {}
    for source, (stream, entry) in enumerate(entries.items()):
        points = run.load_scan(stream, entry)
        keep = select_mask(points, profiles[stream])
        selected = points[keep]
        masks[stream] = keep
        xyz.append(sensor_to_portal(selected, run.sensor_to_portal(stream)))
        sources.append(np.full(len(selected), source, dtype=np.intp))
        rings.append(selected['ring'])
    return MergedScans(np.concatenate(xyz), np.concatenate(sources), np.concatenate(rings), masks)
