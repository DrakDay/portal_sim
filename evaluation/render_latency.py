"""Render-state time check: does every recorded stream show the cart where truth has it at the stamped time?

A pass recorded with the step motion profile (capture.pass.motion.profile: steps) moves the cart in discrete jumps.
For a candidate time offset L (sample shows the truth state at stamp - L):
  * image streams (RGB): frame i must differ from frame i-1 exactly when a truth jump lies in (t[i-1] - L, t[i] - L];
    the feasible offsets are those with the fewest violations;
  * LiDAR: cart points (truth hit labels) moved into the cart frame with the truth pose at t_point - L form the most
    compact cloud at the right offset (voxel count).
After the render-state fix the feasible offset set contains 0 (within evaluation.render_latency_check.tolerance_s).
A static pass has no jumps: no frame may change and the LiDAR cloud is offset-independent.

Pure functions (numpy only) plus run readers; truth is read only here (evaluation layer).
"""
from __future__ import annotations

import numpy as np


def step_jumps(traj: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """State times (traj column 0) at which the cart x (column 1) changed."""
    traj = np.asarray(traj, float)
    return traj[1:, 0][np.abs(np.diff(traj[:, 1])) > eps]


def pose_at(traj: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Cart x of the state in force at time t (step-hold: last trajectory row at or before t; first row before it)."""
    traj = np.asarray(traj, float)
    i = np.searchsorted(traj[:, 0], np.asarray(t, float) + 1e-9, side='right') - 1
    return traj[np.clip(i, 0, len(traj) - 1), 1]


def image_offset_violations(times, changed, jumps, lags) -> np.ndarray:
    """Violations per candidate offset: frames whose observed change disagrees with the truth jumps."""
    times, changed, jumps = np.asarray(times, float), np.asarray(changed, bool), np.asarray(jumps, float)
    out = []
    for L in lags:
        lo, hi = times[:-1] - L, times[1:] - L
        expect = np.array([np.any((jumps > a + 1e-6) & (jumps <= b + 1e-6)) for a, b in zip(lo, hi)], bool)
        out.append(int(np.count_nonzero(expect != changed[1:])))
    return np.array(out)


def image_changes(frames, factor: float) -> np.ndarray:
    """changed[i]: mean absolute difference to frame i-1 above factor x the median difference (first frame False)."""
    diffs, prev = [0.0], None
    for a in frames:
        a = np.asarray(a, np.float32)
        if prev is not None:
            diffs.append(float(np.abs(a - prev).mean()))
        prev = a
    d = np.array(diffs)
    if len(d) < 2:
        return np.zeros(len(d), bool)
    thr = max(factor * float(np.median(d[1:])), 1e-6)
    return d > thr


def lidar_offset_voxels(xyz_portal: np.ndarray, t: np.ndarray, traj: np.ndarray, lags, voxel_m: float) -> np.ndarray:
    """Occupied voxels of the cart-frame cloud per candidate offset (fewest = the cart pose matches the points)."""
    out = []
    for L in lags:
        xc = xyz_portal[:, 0] - pose_at(traj, np.asarray(t) - L)
        q = np.floor(np.stack([xc, xyz_portal[:, 1], xyz_portal[:, 2]], 1) / voxel_m).astype(np.int64)
        out.append(len(np.unique(q, axis=0)))
    return np.array(out)


def feasible(lags, score) -> dict:
    """Offsets with the best (lowest) score."""
    lags, score = np.asarray(lags, float), np.asarray(score)
    ok = lags[score == score.min()]
    nearest = float(ok[np.argmin(np.abs(ok))])
    return dict(best_score=int(score.min()), offset_min_s=float(ok.min()), offset_max_s=float(ok.max()),
                offset_nearest_zero_s=nearest)


def verdict(result: dict, tolerance_s: float, moving: bool) -> bool:
    """Moving pass: the feasible offsets reach 0 within tolerance. Static pass: no score depends on the offset."""
    if not moving:
        return result.get('offset_independent', False)
    return abs(result['offset_nearest_zero_s']) <= tolerance_s + 1e-12


# ---- run readers (evaluation only) -------------------------------------------------------------------------------
def check_run(run_dir, check_cfg: dict, hit_classes_cfg) -> dict:
    """All RTX streams of one recorded pass. check_cfg: evaluation.render_latency_check."""
    from pathlib import Path
    from portal_core import Run
    from portal_core.runs.truth import (HitClasses, cart_trajectory_path, hit_prim_table,
                                        is_raycast, load_hits)
    run_dir = Path(run_dir)
    run = Run(run_dir)
    traj = np.loadtxt(cart_trajectory_path(run_dir), delimiter=',', skiprows=1, ndmin=2)
    jumps = step_jumps(traj)
    import json
    manifest = json.loads((run_dir / 'manifest.json').read_text(encoding='utf-8'))
    plan = manifest.get('plan', {})
    profile = (((manifest.get('resolved_config') or {}).get('capture') or {}).get('pass') or {}).get('motion', {}).get('profile')
    moving = len(jumps) > 0 and plan.get('cart_present', True)     # an invisible cart moves nothing the sensors see
    lo, hi = check_cfg['lag_search_s']
    dt = float(np.median(np.diff(traj[:, 0])))
    tol = float(check_cfg['tolerance_s'])
    report = dict(pass_dir=str(run_dir), moving=moving, truth_jumps=int(len(jumps)), tolerance_s=tol, streams={})

    img_lags = np.arange(lo, hi + 1e-9, 0.001)
    for s in run.rgb_streams:
        fr = run.frames(s)
        t = np.array([f['sim_t'] for f in fr])
        changed = image_changes((run.load_rgb(s, f)[::4, ::4] for f in fr), check_cfg['image_change_factor'])
        r = dict(kind='image', samples=len(fr), changes=int(changed[1:].sum()),
                 stamp_minus_delivery_s=_stamp_shift(fr))
        if moving and (profile != 'steps' or not _image_informative(t, jumps)):
            r.update(checkable=False, note=f'motion profile {profile}: image changes carry no timing information '
                                           '(record with --motion steps)')
        elif moving:
            r.update(feasible(img_lags, image_offset_violations(t, changed, jumps, img_lags)))
        else:
            r['offset_independent'] = not bool(changed[1:].any())
        r['ok'] = verdict(r, tol, moving) if r.get('checkable', True) else None
        report['streams'][s] = r

    classes = HitClasses.for_run(hit_classes_cfg, run_dir)
    for s in run.thermal_streams:                     # truth instance masks of the cart (M3 thermal)
        fr = run.frames(s)
        t = np.array([f['sim_t'] for f in fr])
        masks = thermal_cart_masks(run_dir, s, fr, classes)
        changed = mask_changes(masks, check_cfg['mask_change_fraction'])
        r = dict(kind='image', samples=len(fr), changes=int(changed[1:].sum()), stamp_minus_delivery_s=_stamp_shift(fr))
        if moving and (profile != 'steps' or not _image_informative(t, jumps)):
            r.update(checkable=False, note=f'motion profile {profile}: image changes carry no timing information '
                                           '(record with --motion steps)')
        elif moving:
            r.update(feasible(img_lags, image_offset_violations(t, changed, jumps, img_lags)))
        else:
            r['offset_independent'] = not bool(changed[1:].any())
        r['ok'] = verdict(r, tol, moving) if r.get('checkable', True) else None
        report['streams'][s] = r

    table = hit_prim_table(run_dir)
    labels = classes.labels(table)
    cart_idx = np.array([i for i, (p, lab) in enumerate(zip(table, labels)) if lab == 'cart' and not is_raycast(p)])
    lid_lags = np.arange(lo, hi + 1e-9, 0.002)
    for s in run.lidar_streams:
        T = run.sensor_to_portal(s)
        P, tt = [], []
        for e in run.scans(s):
            pts = run.load_scan(s, e)
            sel = np.isin(load_hits(run_dir, s, e['t_start']), cart_idx)
            P.append(np.stack([pts['x'], pts['y'], pts['z']], 1)[sel].astype(float) @ T[:3, :3].T + T[:3, 3])
            tt.append(pts['t'][sel].astype(float))
        P, tt = (np.concatenate(P), np.concatenate(tt)) if P else (np.zeros((0, 3)), np.zeros(0))
        r = dict(kind='lidar', samples=len(run.scans(s)), cart_points=int(len(P)))
        if len(P):
            vox = lidar_offset_voxels(P, tt, traj, lid_lags, check_cfg['lidar_voxel_m'])
            r.update(feasible(lid_lags, vox))
            r['voxels_at_zero'] = int(vox[np.argmin(np.abs(lid_lags))])
            r['offset_independent'] = bool(vox.max() == vox.min())
        if not len(P):
            r['offset_independent'] = True            # nothing of the cart to place (empty pass)
        r['ok'] = verdict(r, tol, moving) if len(P) or not moving else False
        report['streams'][s] = r
    checked = [r['ok'] for r in report['streams'].values() if r['ok'] is not None]
    report['ok'] = bool(checked) and all(checked)
    report['timeline_update_s'] = dt
    return report


def mask_changes(masks, fraction: float) -> np.ndarray:
    """changed[i]: more than fraction of the cart pixels of frame i differ from frame i-1 (first frame False)."""
    out, prev = [False], None
    for m in masks:
        if prev is not None:
            out.append(bool(np.count_nonzero(m != prev) > fraction * max(int(m.sum()), int(prev.sum()), 1)))
        prev = m
    return np.array(out[:len(masks)] if masks else [], bool)


def thermal_cart_masks(run_dir, stream: str, frames, classes) -> list:
    """Cart pixels of each thermal frame from truth/<stream>/ (instance index PNG + instances.json)."""
    import json
    from portal_core.sensors.thermal import decode_png16
    from portal_core.runs.truth import THERMAL_INSTANCES_FILE, thermal_mask_name, truth_dir
    d = truth_dir(run_dir) / stream
    inst = json.loads((d / THERMAL_INSTANCES_FILE).read_text(encoding='utf-8'))
    cart = np.array([int(k) for k, v in inst.items() if classes.label(v) == 'cart'], np.int64)
    return [np.isin(decode_png16((d / thermal_mask_name(f['sim_t'])).read_bytes()), cart) for f in frames]


def _image_informative(t, jumps) -> bool:
    """Frame changes carry timing information only if some frame interval contains no truth jump."""
    t = np.asarray(t, float)
    return bool(len(t) > 1 and not np.all(image_offset_violations(t, np.ones(len(t), bool), jumps, [0.0]) == 0))


def _stamp_shift(frames) -> float:
    """Delivered minus stamped time. Only passes recorded 2026-12-14..21 subtracted a configured latency, and they
    carry delivered_sim_t; every other pass, before and after, stamps the delivered time itself."""
    d = [f['delivered_sim_t'] - f['sim_t'] for f in frames if 'delivered_sim_t' in f]
    return float(np.median(d)) if d else 0.0
