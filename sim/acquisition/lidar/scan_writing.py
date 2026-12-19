"""Writing one LiDAR scan to a run, and the counters a pass reports about its scans.

Kit-free on purpose. `sim/acquisition/session.py` cannot be imported without Isaac Sim (it imports
omni.replicator at module level), so logic that lives there can only be checked by running Isaac. This
module holds the part that is pure data handling, so the thing most likely to corrupt a recording --
how a scan reaches disk -- is covered by ordinary tests.

Two callers, one implementation: a pass written scan-by-scan while it runs (the live session, so that a
long recording does not pay minutes of writing after the robot is already home) and one written in a
block at the end (the offline recorder). They must produce identical files and identical manifest
numbers, which is why neither has a copy of this.
"""
from __future__ import annotations

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.runs.truth import UNMAPPED_HIT


def new_accumulator() -> dict:
    """The per-stream counters a pass builds while its scans are written."""
    return dict(kept=0, dropped=0, received=0, last_t=-1.0, monotonic=True, ring_el={}, lag=[])


def new_hit_table() -> dict:
    """Hit label -> index, shared by every scan of a recording so a label keeps one index throughout."""
    return {UNMAPPED_HIT: 0}


# Arrays dropped once a scan is on disk; holding them is what makes a long recording expensive.
SCAN_ARRAY_KEYS = ('az', 'el', 'r', 'intensity', 'ring', 'off_ns', 'obj', 'obj_words', 'final')

MAX_LAG_SAMPLES = 3            # delivery lags reported in the manifest


def ring_elevations_deg(points: np.ndarray) -> dict[int, float]:
    """Median elevation (degrees) of each ring present in a scan."""
    r = np.sqrt(points['x'].astype(float) ** 2 + points['y'] ** 2 + points['z'] ** 2)
    el = np.degrees(np.arcsin(np.clip(points['z'] / np.maximum(r, 1e-9), -1, 1)))
    return {int(ring): float(np.median(el[points['ring'] == ring])) for ring in np.unique(points['ring'])}


def scan_bounds_s(sc: dict, period_ns: int) -> tuple[float, float]:
    """(start, end) of a scan in seconds, on render-state time.

    Window membership stays on the raw device clock, so the latency is subtracted from both ends rather
    than changing which scans belong to the pass.
    """
    lat = sc.get('render_latency_s', 0.0)
    return sc['ts_ns'] * 1e-9 - lat, (sc['ts_ns'] + period_ns) * 1e-9 - lat


def write_scan(writer, stream: str, sc: dict, points: np.ndarray, paths, *, period_ns: int,
               acc: dict, hit_table: dict) -> None:
    """Write one scan's points and its truth hits, and fold it into `acc`.

    `points` must already carry LIDAR_DTYPE: a scan reaches disk exactly as fusion and replay will read
    it, never re-derived here.
    """
    if points.dtype != LIDAR_DTYPE:
        raise TypeError(f'{stream}: points dtype {points.dtype}, expected LIDAR_DTYPE')
    t0, t1 = scan_bounds_s(sc, period_ns)
    acc['monotonic'] &= bool(points['t'][0] > acc['last_t'])
    acc['last_t'] = float(points['t'][-1])
    for ring, el in ring_elevations_deg(points).items():
        acc['ring_el'].setdefault(ring, []).append(el)
    writer.write_lidar_scan(stream, points, t0, t1, dict(
        ts_ns=sc['ts_ns'], frame_start_ns=sc['frame_start_ns'], frame_end_ns=sc['frame_end_ns'],
        render_latency_s=sc.get('render_latency_s', 0.0),
        delivered_timeline_s=round(sc['delivered_timeline_s'], 6)))
    idx = np.array([hit_table.setdefault(q, len(hit_table)) for q in paths], np.uint16)   # same order
    writer.write_lidar_hits(stream, t0, idx)


def record_delivery_lag(acc: dict, sc: dict) -> None:
    """Keep the first few delivery lags; one per scan would grow without bound in a long recording."""
    if len(acc['lag']) < MAX_LAG_SAMPLES:
        acc['lag'].append(round(sc['delivered_timeline_s'] - sc['frame_end_ns'] * 1e-9, 4))


def release_arrays(sc: dict) -> None:
    """Drop a written scan's raw arrays and mark it written."""
    for key in SCAN_ARRAY_KEYS:
        sc.pop(key, None)
    sc['streamed'] = True


def ring_elevation_list(acc: dict, native_channels: int) -> list[float | None]:
    """Median elevation per native channel, None where a ring produced no returns."""
    ring_el = acc['ring_el']
    return [float(np.median(ring_el[k])) if k in ring_el else None for k in range(native_channels)]
