"""Scan preparation for the offline ICP benchmark: deterministic stress perturbations and foreground frames.

Split out of evaluation/icp_benchmark.py (2026-12-20). The external runners never see a recorded Run: they
receive the uniform frames this module builds, which is what lets Mode A (both LiDARs merged per scan period)
and Mode B (one stream) feed the very same runner code.
"""
from __future__ import annotations

import time

import numpy as np

from fusion.lidar.background import Background
from fusion.lidar.preprocessing import ScanPreprocessor
from portal_core import Run
from portal_core.sensors.lidar import resolve_lidar_devices


def build_perturbed_scans(run: Run, stress_spec: dict | None, seed: int) -> list[dict]:
    """Load recorded scans in acquisition order and apply optional deterministic stress perturbation."""
    raw_items = sorted((e['t_end'], s, e) for s in run.lidar_streams for e in run.scans(s))
    if stress_spec is None:
        return [dict(stream=s, entry=e, points=run.load_scan(s, e), published_wall=0.0)
                for _t, s, e in raw_items]

    rng = np.random.default_rng(int(seed))
    ring_stride = int(stress_spec.get('ring_stride', 1))
    keep_share = stress_spec.get('dropout_keep_share')
    drop_stream = stress_spec.get('drop_stream')
    drop_win = stress_spec.get('drop_window_s')
    scan_stride = int(stress_spec.get('scan_stride', 1))

    # Map unique scan period t_start -> period index for deterministic scan_stride across both LiDARs
    periods = sorted({round(float(e['t_start']), 6) for _, _, e in raw_items})
    kept_periods = set(periods[::scan_stride]) if scan_stride > 1 else None

    out = []
    for _t, stream, entry in raw_items:
        t_start = float(entry['t_start'])
        t_end = float(entry['t_end'])
        if kept_periods is not None and round(t_start, 6) not in kept_periods:
            continue
        if drop_stream and stream == drop_stream and drop_win is not None:
            t_mid = 0.5 * (t_start + t_end)
            if float(drop_win[0]) <= t_mid <= float(drop_win[1]):
                continue
        pts = run.load_scan(stream, entry)
        if ring_stride > 1 and len(pts):
            unique_rings = np.unique(pts['ring'])
            keep_rings = unique_rings[::ring_stride]
            pts = pts[np.isin(pts['ring'], keep_rings)]
        if keep_share is not None and len(pts):
            mask = rng.random(len(pts)) < float(keep_share)
            pts = pts[mask]
        out.append(dict(stream=stream, entry=entry, points=pts, published_wall=0.0))
    return out


def extract_foreground_frames(
    scans: list[dict],
    manifest: dict,
    lidar_cfg: dict,
    fusion_cfg: dict,
    portal_cfg: dict,
    background: Background | None,
    *,
    mode: str,
) -> list[dict]:
    """Run exact ScanPreprocessor on every scan and assemble uniform frames for Mode A ('merged') or Mode B (stream)."""
    fc = fusion_cfg['lidar_online']
    devices = resolve_lidar_devices(manifest, lidar_cfg)
    profiles = {s: d.profile(manifest['devices'][s]) for s, d in devices.items()}
    transforms = {s: np.asarray(manifest['calibration'][s]['sensor_to_portal'], float) for s in profiles}
    pre = ScanPreprocessor(profiles, transforms, fc, portal_cfg, background)

    if mode != 'merged':
        frames = []
        for sc in scans:
            if sc['stream'] != mode:
                continue
            t0 = time.perf_counter()
            fg, ts, n_prof = pre.process(sc['stream'], sc['points'])
            pre_s = time.perf_counter() - t0
            t_start = float(sc['entry']['t_start'])
            t_end = float(sc['entry']['t_end'])
            frames.append(dict(
                t_start=t_start, t_end=t_end, t_mid=0.5 * (t_start + t_end),
                xyz=fg, times=ts,
                source_ids=np.zeros(len(fg), dtype=np.int32),
                pre_s=pre_s, profile_points=n_prof,
            ))
        return frames

    # Mode A: group scans sharing the same scan period [t_start, t_end]
    stream_idx = {s: i for i, s in enumerate(sorted(profiles))}
    grouped: dict[float, list[dict]] = {}
    for sc in scans:
        key = round(float(sc['entry']['t_start']), 6)
        grouped.setdefault(key, []).append(sc)
    frames = []
    for key in sorted(grouped):
        bucket = grouped[key]
        fgs, tss, srcs = [], [], []
        pre_s = 0.0
        n_prof = 0
        t_start = min(float(sc['entry']['t_start']) for sc in bucket)
        t_end = max(float(sc['entry']['t_end']) for sc in bucket)
        for sc in bucket:
            t0 = time.perf_counter()
            fg, ts, np_cnt = pre.process(sc['stream'], sc['points'])
            pre_s += time.perf_counter() - t0
            n_prof += np_cnt
            if len(fg):
                fgs.append(fg)
                tss.append(ts)
                srcs.append(np.full(len(fg), stream_idx[sc['stream']], dtype=np.int32))
        xyz = np.vstack(fgs) if fgs else np.zeros((0, 3), dtype=np.float64)
        times = np.concatenate(tss) if tss else np.zeros(0, dtype=np.float64)
        source_ids = np.concatenate(srcs) if srcs else np.zeros(0, dtype=np.int32)
        frames.append(dict(
            t_start=t_start, t_end=t_end, t_mid=0.5 * (t_start + t_end),
            xyz=xyz, times=times, source_ids=source_ids,
            pre_s=pre_s, profile_points=n_prof,
        ))
    return frames
