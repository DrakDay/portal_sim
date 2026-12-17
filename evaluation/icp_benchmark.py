"""Offline comparison benchmark: KISS-ICP and small_gicp (GICP / PLANE_ICP / VGICP) vs OnlineLidarFusion.

Reads truth (truth/cart_trajectory.csv, clearance.cart_bbox, truth hits for purity check) strictly in evaluation/.
Optional third-party libraries (kiss_icp, small_gicp, matplotlib) are imported lazily inside their runners so this
module and its unit tests import cleanly in Isaac Sim's bundled Python without external packages.
"""
from __future__ import annotations

import argparse
import csv
import importlib.metadata
import json
import logging
import math
import platform
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from fusion.lidar.accumulation import CartAccumulator, cloud_dimensions  # noqa: E402
from fusion.lidar.background import Background  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402
from fusion.lidar.preprocessing import ScanPreprocessor  # noqa: E402
from portal_core import Run, select_mask, sensor_to_portal  # noqa: E402
from portal_core.calibration.pinhole import rotmat_to_rpy_deg  # noqa: E402
from portal_core.config import load_config, load_experiment_yaml  # noqa: E402
from portal_core.sensors.lidar import resolve_lidar_devices  # noqa: E402
from portal_core.runs.truth import HitClasses, hit_prim_table, load_hits  # noqa: E402

logger = logging.getLogger(__name__)


# --------------------------------------------------------------------------- Pure SE(3) & deskew helpers

def project_se3(T: np.ndarray) -> np.ndarray:
    """Project a 4x4 homogeneous transform onto SE(3) via SVD polar decomposition of R.

    Prevents floating-point non-orthogonality (~1e-16) from amplifying by (1+sqrt(2))^k
    across repeated invert_se3(last_pose) @ new_pose / last_pose @ last_delta updates.
    """
    M = np.asarray(T, dtype=np.float64)
    if M.shape != (4, 4):
        raise ValueError(f'project_se3: expected (4, 4), got {M.shape}')
    U, _, Vt = np.linalg.svd(M[:3, :3])
    R = U @ Vt
    if np.linalg.det(R) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R
    out[:3, 3] = M[:3, 3]
    return out


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Exact rigid-body inverse of a 4x4 SE(3) transform."""
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f'invert_se3: expected (4, 4), got {T.shape}')
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def _skew(w: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]], dtype=np.float64)


def se3_log(T: np.ndarray) -> np.ndarray:
    """Logarithm map SE(3) -> R^6 twist [v_x, v_y, v_z, w_x, w_y, w_z] (Rodrigues exact)."""
    T = np.asarray(T, dtype=np.float64)
    R, t = T[:3, :3], T[:3, 3]
    cos_th = float(np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0))
    theta = math.acos(cos_th)
    if theta < 1e-9:
        w = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
        return np.concatenate([t, w])
    factor = theta / (2.0 * math.sin(theta))
    w = factor * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    W = _skew(w)
    th2 = theta * theta
    half = 0.5 * theta
    c = (1.0 - half / math.tan(half)) / th2
    V_inv = np.eye(3, dtype=np.float64) - 0.5 * W + c * (W @ W)
    v = V_inv @ t
    return np.concatenate([v, w])


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Exponential map R^6 twist [v, w] -> 4x4 SE(3) matrix."""
    xi = np.asarray(xi, dtype=np.float64)
    v, w = xi[:3], xi[3:]
    theta = float(np.linalg.norm(w))
    W = _skew(w)
    W2 = W @ W
    if theta < 1e-9:
        R = np.eye(3, dtype=np.float64) + W + 0.5 * W2
        V = np.eye(3, dtype=np.float64) + 0.5 * W + (1.0 / 6.0) * W2
    else:
        th2 = theta * theta
        sin_th, cos_th = math.sin(theta), math.cos(theta)
        R = np.eye(3, dtype=np.float64) + (sin_th / theta) * W + ((1.0 - cos_th) / th2) * W2
        V = (np.eye(3, dtype=np.float64)
             + ((1.0 - cos_th) / th2) * W
             + ((theta - sin_th) / (th2 * theta)) * W2)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = V @ v
    return T


def deskew_points_se3(xyz: np.ndarray, times: np.ndarray, t_ref: float,
                      delta_T_icp: np.ndarray, dt_period: float) -> np.ndarray:
    """Compensate intra-scan motion of portal-frame points to reference instant t_ref.

    delta_T_icp is the previous virtual-sensor relative step T_{k-2}^{-1} @ T_{k-1} over dt_period
    (for a cart moving +s along +X, delta_T_icp has translation ~[-s, 0, 0]).
    A point observed at t_i = t_ref + dt is shifted by exp((dt / dt_period) * log(delta_T_icp))
    so all returns in the scan align to where the cart was at t_ref.
    """
    pts = np.asarray(xyz, dtype=np.float64)
    if len(pts) == 0 or not np.isfinite(dt_period) or dt_period <= 0.0:
        return pts.copy()
    xi = se3_log(delta_T_icp)
    if float(np.linalg.norm(xi)) < 1e-12:
        return pts.copy()
    alpha = (np.asarray(times, dtype=np.float64) - float(t_ref)) / float(dt_period)
    v, w = xi[:3], xi[3:]
    w_norm = float(np.linalg.norm(w))
    if w_norm < 1e-9:
        # Pure translation fast path (exact and vectorised)
        return pts + alpha[:, None] * v[None, :]
    # Exact vectorised Rodrigues SE(3) exp for each point's alpha_i
    th = alpha * w_norm
    u = w / w_norm
    u_dot_p = pts @ u
    u_cross_p = np.cross(u[None, :], pts)
    cos_th = np.cos(th)[:, None]
    sin_th = np.sin(th)[:, None]
    rot_p = pts * cos_th + u_cross_p * sin_th + u[None, :] * (u_dot_p[:, None] * (1.0 - cos_th))
    # Translation V(alpha * w) @ (alpha * v)
    u_dot_v = float(np.dot(u, v))
    u_cross_v = np.cross(u, v)
    th_safe = np.where(np.abs(th) > 1e-9, th, 1.0)
    a_sin = np.where(np.abs(th) > 1e-9, np.sin(th) / th_safe, 1.0)
    a_cos = np.where(np.abs(th) > 1e-9, (1.0 - np.cos(th)) / th_safe, 0.5 * th)
    a_par = np.where(np.abs(th) > 1e-9, (th - np.sin(th)) / th_safe, (th * th) / 6.0)
    trans = (alpha[:, None] * (
        v[None, :] * a_sin[:, None]
        + u_cross_v[None, :] * a_cos[:, None]
        + u[None, :] * (u_dot_v * a_par[:, None])
    ))
    return rot_p + trans


def pose_to_cart_state(T_icp: np.ndarray) -> dict:
    """Convert moving-sensor pose T_icp = T_{cart0 <- portal(t)} into cart state in the portal frame."""
    T_cart = invert_se3(T_icp)
    roll, pitch, yaw = rotmat_to_rpy_deg(T_cart[:3, :3])
    return dict(
        x=float(T_cart[0, 3]),
        y=float(T_cart[1, 3]),
        z=float(T_cart[2, 3]),
        roll_deg=float(roll),
        pitch_deg=float(pitch),
        yaw_deg=float(yaw),
    )


# --------------------------------------------------------------------------- Truth & Metrics (evaluation/ only)

def load_truth_trajectory(run_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """Read evaluation-only truth/cart_trajectory.csv -> (t_s, cart_x_m) float64 arrays."""
    csv_path = Path(run_dir) / 'truth' / 'cart_trajectory.csv'
    if not csv_path.is_file():
        raise FileNotFoundError(f'truth trajectory not found: {csv_path}')
    ts, xs = [], []
    with csv_path.open('r', encoding='utf-8', newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            ts.append(float(row['t']))
            xs.append(float(row['cart_x']))
    if len(ts) < 2:
        raise ValueError(f'truth trajectory has fewer than 2 samples: {csv_path}')
    return np.asarray(ts, dtype=np.float64), np.asarray(xs, dtype=np.float64)


def truth_at(t_query: np.ndarray, truth_t: np.ndarray, truth_x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Linearly interpolate true cart_x(t) and finite-difference v_true(t) at query float64 timestamps."""
    tq = np.asarray(t_query, dtype=np.float64)
    xq = np.interp(tq, truth_t, truth_x)
    dt = np.diff(truth_t)
    dx = np.diff(truth_x)
    v_seg = dx / dt
    idx = np.clip(np.searchsorted(truth_t, tq, side='right') - 1, 0, len(v_seg) - 1)
    vq = v_seg[idx]
    return xq, vq


def load_truth_cart_bbox(root: Path, scene_output_rel: str) -> list[list[float]]:
    """Read reference cart bbox from assets/portal_scene.json (same reference as evaluation/m1_lidar.py)."""
    scene_json = (Path(root) / scene_output_rel).with_suffix('.json')
    if not scene_json.is_file():
        raise FileNotFoundError(f'scene metadata not found: {scene_json}')
    return json.loads(scene_json.read_text(encoding='utf-8'))['clearance']['cart_bbox']


def verify_foreground_purity(run_dir: Path, run: Run, empty: Run, app_cfg, *, override_lidar: bool = False) -> dict:
    """Check corridor foreground cart purity against truth hit prims (evaluation/ only)."""
    cfg = app_cfg.as_dict()
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    bg = Background.from_empty_run(empty, lidar_cfg, fc['background_voxel_m'], fc['background_dilate_voxels'],
                                   resources=app_cfg.resources, override_lidar=override_lidar)
    devices = resolve_lidar_devices(run.manifest, lidar_cfg, override=override_lidar)
    classes = HitClasses.for_run(app_cfg.hit_classes, run_dir)
    cls = classes.labels(hit_prim_table(run_dir))
    cart_label = classes.class_label_of_scene_path('cart')
    cart, env = cfg['portal']['cart'], cfg['portal']['envelope']
    half_y = cart['width_y'] / 2 + env['lateral_tolerance']
    z0, z1 = fc['corridor_z_floor_m'], cart['height'] + env['vertical_tolerance']
    x0, x1 = fc['corridor_x_m']
    fg_total, fg_cart, non_cart_counts = 0, 0, {}
    for s in run.lidar_streams:
        prof = devices[s].profile(run.manifest['devices'][s])
        T = run.sensor_to_portal(s)
        for e in run.scans(s):
            p = run.load_scan(s, e)
            h = load_hits(run_dir, s, e['t_start'])
            m = select_mask(p, prof)
            xyz, c = sensor_to_portal(p[m], T), cls[h[m]]
            corr = ((np.abs(xyz[:, 1]) <= half_y) & (xyz[:, 2] >= z0) & (xyz[:, 2] <= z1)
                    & (xyz[:, 0] >= x0) & (xyz[:, 0] <= x1))
            fg = corr & (~bg.contains(xyz))
            fg_total += int(fg.sum())
            fg_cart += int((fg & (c == cart_label)).sum())
            for lbl, cnt in zip(*np.unique(c[fg & (c != cart_label)], return_counts=True)):
                non_cart_counts[str(lbl)] = non_cart_counts.get(str(lbl), 0) + int(cnt)
    return dict(
        cart_pass=run.pass_id,
        empty_pass=empty.pass_id,
        foreground_points=fg_total,
        foreground_cart_points=fg_cart,
        foreground_cart_share=round(fg_cart / max(fg_total, 1), 6),
        non_cart_breakdown=non_cart_counts,
    )


def _err_stats(err: np.ndarray) -> dict:
    if len(err) == 0:
        return dict(n=0, mean=None, rmse=None, p95=None, max_abs=None)
    ae = np.abs(err)
    return dict(
        n=int(len(err)),
        mean=float(np.mean(err)),
        rmse=float(np.sqrt(np.mean(err * err))),
        p95=float(np.percentile(ae, 95)),
        max_abs=float(np.max(ae)),
    )


def evaluate_run_against_truth(
    samples: list[dict],
    cloud: np.ndarray,
    *,
    truth_t: np.ndarray,
    truth_x: np.ndarray,
    motion_window_s: tuple[float, float],
    truth_bbox: list[list[float]],
    extent_percentiles: tuple[float, float],
    motion_margin_s: float,
    entry_window_s: float,
    exit_window_s: float,
    stop_tail_margin_s: float,
    budget_s: float,
    per_period_proc_s: list[float],
) -> dict:
    """Compute full trajectory, velocity, 6-DoF drift, dimension, and runtime metrics vs truth."""
    t0_win, t1_win = float(motion_window_s[0]), float(motion_window_s[1])
    tracked = [s for s in samples if s.get('x') is not None and s.get('t') is not None]
    distinct_t = {round(float(s['t']), 6) for s in tracked}
    if len(tracked) < 5 or len(distinct_t) < 5:
        return dict(tracked_samples=len(distinct_t), failed=True)

    t_arr = np.array([float(s['t']) for s in tracked], dtype=np.float64)
    x_arr = np.array([float(s['x']) for s in tracked], dtype=np.float64)
    y_arr = np.array([float(s.get('y', 0.0)) for s in tracked], dtype=np.float64)
    z_arr = np.array([float(s.get('z', 0.0)) for s in tracked], dtype=np.float64)
    roll_arr = np.array([float(s.get('roll_deg', 0.0)) for s in tracked], dtype=np.float64)
    pitch_arr = np.array([float(s.get('pitch_deg', 0.0)) for s in tracked], dtype=np.float64)
    yaw_arr = np.array([float(s.get('yaw_deg', 0.0)) for s in tracked], dtype=np.float64)

    x_true, v_true = truth_at(t_arr, truth_t, truth_x)
    # Anchor both true and estimated displacement to the first tracked sample (matching cart-frame origin).
    dx_true = x_true - x_true[0]
    dx_est = x_arr - x_arr[0]
    disp_err = dx_est - dx_true

    in_motion = (t_arr >= t0_win) & (t_arr <= t1_win)
    in_interior = (t_arr >= t0_win + motion_margin_s) & (t_arr <= t1_win - motion_margin_s)
    in_entry = (t_arr >= t0_win) & (t_arr <= t0_win + entry_window_s)
    in_exit = (t_arr >= t1_win - exit_window_s) & (t_arr <= t1_win)
    in_stop = t_arr >= (t1_win + stop_tail_margin_s)

    motion_err = disp_err[in_motion]
    offset_inv_err = motion_err - float(np.mean(motion_err)) if len(motion_err) else motion_err
    total_travel = float(dx_true[in_motion][-1] - dx_true[in_motion][0]) if int(in_motion.sum()) >= 2 else 0.0
    end_drift = float(motion_err[-1]) if len(motion_err) else None
    stop_drift = float(np.max(np.abs(dx_est[in_stop] - dx_est[in_stop][0]))) if int(in_stop.sum()) >= 2 else None

    # Velocity errors (median-filtered v_est and raw v_raw)
    v_med_mask = np.array([s.get('v_est') is not None for s in tracked], dtype=bool)
    v_med = np.array([float(s['v_est']) if s.get('v_est') is not None else np.nan for s in tracked], dtype=np.float64)
    v_raw_mask = np.array([s.get('v_raw') is not None for s in tracked], dtype=bool)
    v_raw = np.array([float(s['v_raw']) if s.get('v_raw') is not None else np.nan for s in tracked], dtype=np.float64)

    vel_interior = _err_stats((v_med - v_true)[in_interior & v_med_mask])
    vel_full = _err_stats((v_med - v_true)[in_motion & v_med_mask])
    vel_raw_interior = _err_stats((v_raw - v_true)[in_interior & v_raw_mask])
    vel_entry = _err_stats((v_med - v_true)[in_entry & v_med_mask])
    vel_exit = _err_stats((v_med - v_true)[in_exit & v_med_mask])

    # Dimensions from accumulated cloud via shared cloud_dimensions
    dims = cloud_dimensions(cloud, extent_percentiles) if len(cloud) else None
    ref_size = (np.asarray(truth_bbox[1], dtype=np.float64) - np.asarray(truth_bbox[0], dtype=np.float64))
    if dims is not None:
        est_size = np.array([dims['length_m'], dims['width_m'], dims['height_m']], dtype=np.float64)
        dim_err = est_size - ref_size
        cloud_info = dict(
            points=int(len(cloud)),
            extent_m=[round(float(v), 4) for v in est_size],
            truth_bbox_m=[round(float(v), 4) for v in ref_size],
            error_mm=[round(float(v * 1e3), 2) for v in dim_err],
            z_min_m=round(float(cloud[:, 2].min()), 4),
        )
    else:
        cloud_info = dict(points=0, extent_m=None, truth_bbox_m=[round(float(v), 4) for v in ref_size],
                          error_mm=None, z_min_m=None)

    # Runtime stats
    reg_ms = np.array([float(s['reg_s']) * 1e3 for s in samples if s.get('reg_s') is not None], dtype=np.float64)
    tot_ms = np.array([float(s['proc_s']) * 1e3 for s in samples if s.get('proc_s') is not None], dtype=np.float64)
    pp_ms = np.asarray(per_period_proc_s, dtype=np.float64) * 1e3

    def _timing(arr: np.ndarray) -> dict:
        if len(arr) == 0:
            return dict(n=0, p50=None, p95=None, max=None)
        return dict(n=int(len(arr)), p50=round(float(np.median(arr)), 3),
                    p95=round(float(np.percentile(arr, 95)), 3), max=round(float(np.max(arr)), 3))

    return dict(
        failed=False,
        total_frames=int(len(samples)),
        tracked_samples=int(len(tracked)),
        displacement_m=dict(
            motion=_err_stats(motion_err),
            offset_invariant=_err_stats(offset_inv_err),
            entry=_err_stats(disp_err[in_entry]),
            exit=_err_stats(disp_err[in_exit]),
            end_drift_mm=None if end_drift is None else round(end_drift * 1e3, 3),
            end_drift_pct=None if (end_drift is None or total_travel <= 0) else round(100.0 * abs(end_drift) / total_travel, 3),
            stop_tail_drift_mm=None if stop_drift is None else round(stop_drift * 1e3, 3),
            total_travel_m=round(total_travel, 4),
        ),
        velocity_mps=dict(
            interior=vel_interior,
            full_motion=vel_full,
            raw_interior=vel_raw_interior,
            entry=vel_entry,
            exit=vel_exit,
        ),
        parasitic_6dof=dict(
            lateral_y_mm=_err_stats(y_arr[in_motion] * 1e3),
            vertical_z_mm=_err_stats(z_arr[in_motion] * 1e3),
            roll_deg=_err_stats(roll_arr[in_motion]),
            pitch_deg=_err_stats(pitch_arr[in_motion]),
            yaw_deg=_err_stats(yaw_arr[in_motion]),
        ),
        cart_cloud=cloud_info,
        runtime_ms=dict(
            registration=_timing(reg_ms),
            total_per_call=_timing(tot_ms),
            per_period=_timing(pp_ms),
            budget_ms=round(budget_s * 1e3, 1),
            periods_over_budget=int(np.sum(pp_ms > budget_s * 1e3)) if len(pp_ms) else 0,
        ),
        series=dict(
            t=[round(float(v), 6) for v in t_arr],
            x_est=[round(float(v), 6) for v in dx_est],
            x_true=[round(float(v), 6) for v in dx_true],
            disp_err_mm=[round(float(v * 1e3), 3) for v in disp_err],
            v_est=[None if not np.isfinite(v) else round(float(v), 5) for v in v_med],
            v_true=[round(float(v), 5) for v in v_true],
            y_mm=[round(float(v * 1e3), 3) for v in y_arr],
            z_mm=[round(float(v * 1e3), 3) for v in z_arr],
            yaw_deg=[round(float(v), 4) for v in yaw_arr],
        ),
    )


# --------------------------------------------------------------------------- Stress perturbations & foreground extraction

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


# --------------------------------------------------------------------------- Method Runners

def run_ours_numpy(
    scans: list[dict],
    manifest: dict,
    lidar_cfg: dict,
    fusion_cfg: dict,
    portal_cfg: dict,
    background: Background | None,
) -> tuple[list[dict], np.ndarray, list[float]]:
    """Run production OnlineLidarFusion strictly on CPU numpy backend with RGB colouring disabled."""
    fc_local = json.loads(json.dumps(fusion_cfg))
    fc_local['compute'] = dict(fc_local.get('compute') or {}, backend='numpy')
    if 'rgb_colour' in fc_local:
        fc_local['rgb_colour'] = dict(fc_local['rgb_colour'], enabled=False)
    fusion = OnlineLidarFusion(manifest, lidar_cfg, fc_local, portal_cfg, background)

    # Instrument MotionEstimator.estimate without modifying fusion/
    orig_estimate = fusion._motion.estimate
    reg_times: list[float] = []

    def _timed_estimate(*args, **kwargs):
        t0 = time.perf_counter()
        out = orig_estimate(*args, **kwargs)
        reg_times.append(time.perf_counter() - t0)
        return out

    fusion._motion.estimate = _timed_estimate
    samples = []
    per_period: dict[float, float] = {}
    try:
        for sc in scans:
            r = fusion.process(sc)
            reg_s = reg_times[-1] if reg_times else 0.0
            key = round(float(r['t_start']), 6)
            per_period[key] = per_period.get(key, 0.0) + float(r['proc_s'])
            samples.append(dict(
                t=float(r['track_t']) if r['track_t'] is not None else float(r['t_end']),
                x=r['track_displacement'],
                y=0.0, z=0.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0,
                v_est=r['v_est'],
                v_raw=r['v_scan'],
                foreground=r['foreground'],
                reg_s=reg_s,
                proc_s=float(r['proc_s']),
            ))
        samples.sort(key=lambda row: row['t'])
        cloud = fusion.cart_cloud()
    finally:
        fusion.close()
    return samples, cloud, list(per_period.values())


def _accumulate_icp_frame(acc: CartAccumulator, xyz_deskew: np.ndarray, source_ids: np.ndarray,
                          T_icp: np.ndarray) -> None:
    """Transform deskewed portal points to cart frame using T_icp and add to shared CartAccumulator."""
    if len(xyz_deskew) == 0:
        return
    R, t = T_icp[:3, :3], T_icp[:3, 3]
    cart_pts = xyz_deskew @ R.T + t[None, :]
    zero_disp = np.zeros(len(cart_pts), dtype=np.float64)
    for src_val in np.unique(source_ids):
        m = source_ids == src_val
        acc.add(cart_pts[m], zero_disp[m], int(src_val))


def run_kiss_icp(
    frames: list[dict],
    exp_cfg: dict,
    method_spec: dict,
    fusion_cfg: dict,
) -> tuple[list[dict], np.ndarray, list[float]]:
    """Run KISS-ICP (lazy import) on preprocessed foreground frames with kinematic SE(3) inversion."""
    try:
        from kiss_icp.config import KISSConfig
        from kiss_icp.kiss_icp import KissICP
    except ImportError as exc:
        raise RuntimeError('kiss_icp is not installed in this Python environment') from exc

    params = dict(exp_cfg['kiss_icp_defaults'])
    params.update(method_spec.get('params') or {})
    deskew_mode = str(method_spec.get('deskew', 'external'))

    kcfg = KISSConfig()
    kcfg.data.min_range = float(params['min_range'])
    kcfg.data.max_range = float(params['max_range'])
    kcfg.data.deskew = (deskew_mode == 'native')
    kcfg.mapping.voxel_size = float(params['voxel_size'])
    kcfg.mapping.max_points_per_voxel = int(params['max_points_per_voxel'])
    kcfg.adaptive_threshold.initial_threshold = float(params['initial_threshold'])
    kcfg.adaptive_threshold.min_motion_th = float(params['min_motion_th'])
    kcfg.registration.max_num_iterations = int(params['max_num_iterations'])
    kcfg.registration.convergence_criterion = float(params['convergence_criterion'])
    kcfg.registration.max_num_threads = int(params['max_num_threads'])

    od = KissICP(kcfg)
    fc = fusion_cfg['lidar_online']
    acc = CartAccumulator(fc['accumulate_voxel_m'], fc['min_observations'])
    min_fg = int(fc['min_foreground_points'])
    v_win = int(exp_cfg['velocity_window_scans'])
    stall_step = float(exp_cfg['stall_step_threshold_m'])
    max_jump = float(exp_cfg['max_accum_step_deviation_m'])
    nom_dt = float(exp_cfg['nominal_period_s'])

    samples, per_period = [], []
    v_hist: list[float] = []
    prev_state: tuple[float, float] | None = None
    prev_delta_T = np.eye(4, dtype=np.float64)
    prev_dt = nom_dt
    last_pred_x: float | None = None
    have_lock = False

    for fr in frames:
        xyz = fr['xyz']
        ts = fr['times']
        t_start, t_end, t_mid = fr['t_start'], fr['t_end'], fr['t_mid']
        if len(xyz) < min_fg:
            samples.append(dict(t=t_mid, x=None, foreground=int(len(xyz)), reg_s=0.0, proc_s=fr['pre_s']))
            per_period.append(fr['pre_s'])
            continue

        t0 = time.perf_counter()
        if deskew_mode == 'external' and have_lock:
            xyz_in = deskew_points_se3(xyz, ts, t_mid, prev_delta_T, prev_dt)
            ts_in = np.zeros(len(xyz_in), dtype=np.float64)
        elif deskew_mode == 'native':
            xyz_in = np.ascontiguousarray(xyz, dtype=np.float64)
            span = max(t_end - t_start, 1e-6)
            ts_in = np.clip((ts - t_start) / span, 0.0, 1.0)
        else:
            xyz_in = np.ascontiguousarray(xyz, dtype=np.float64)
            ts_in = np.zeros(len(xyz_in), dtype=np.float64)

        deskewed_out, _ = od.register_frame(xyz_in, ts_in)
        reg_s = time.perf_counter() - t0
        T_icp = project_se3(od.last_pose)
        st = pose_to_cart_state(T_icp)

        v_raw, v_est = None, None
        step_x = None
        if prev_state is not None:
            dt = t_mid - prev_state[0]
            if dt > 1e-6:
                step_x = st['x'] - prev_state[1]
                v_raw = step_x / dt
                v_hist = (v_hist + [v_raw])[-v_win:]
                v_est = float(np.median(v_hist))
                prev_dt = dt
        # Accumulate cart cloud with matching stall/overshoot guard (always accumulate first lock scan)
        t_acc0 = time.perf_counter()
        pts_for_acc = deskewed_out if deskew_mode == 'native' else xyz_in
        can_accum = (not have_lock) or (
            step_x is not None
            and abs(step_x) >= stall_step * max(1.0, prev_dt / nom_dt)
            and (last_pred_x is None or abs(st['x'] - last_pred_x) <= max_jump)
        )
        if can_accum:
            _accumulate_icp_frame(acc, pts_for_acc, fr['source_ids'], T_icp)
        acc_s = time.perf_counter() - t_acc0

        if prev_state is not None and step_x is not None:
            last_pred_x = st['x'] + step_x
        prev_state = (t_mid, st['x'])
        prev_delta_T = project_se3(od.last_delta)
        have_lock = True

        proc_s = fr['pre_s'] + reg_s + acc_s
        per_period.append(proc_s)
        samples.append(dict(
            t=t_mid, **st, v_raw=v_raw, v_est=v_est,
            foreground=int(len(xyz)), reg_s=reg_s, proc_s=proc_s,
            sigma=float(od.adaptive_threshold.get_threshold()),
        ))
    return samples, acc.cloud(), per_period


def run_small_gicp(
    frames: list[dict],
    exp_cfg: dict,
    method_spec: dict,
    fusion_cfg: dict,
) -> tuple[list[dict], np.ndarray, list[float]]:
    """Run small_gicp (gicp_map | plane_icp_map | vgicp_map | gicp_s2s) with kinematic SE(3) inversion."""
    try:
        import small_gicp
    except ImportError as exc:
        raise RuntimeError('small_gicp is not installed in this Python environment') from exc

    params = dict(exp_cfg['small_gicp_defaults'])
    params.update(method_spec.get('params') or {})
    variant = str(method_spec.get('variant', 'gicp_map'))
    deskew_mode = str(method_spec.get('deskew', 'external'))

    voxel_size = float(params['voxel_size'])
    max_corr = float(params['max_correspondence_distance'])
    num_neighbors = int(params['num_neighbors'])
    num_threads = int(params['num_threads'])
    max_iter = int(params['max_iterations'])
    rot_eps = float(params['rotation_epsilon'])
    trans_eps = float(params['translation_epsilon'])
    map_max_pts = int(params['map_max_points'])

    fc = fusion_cfg['lidar_online']
    acc = CartAccumulator(fc['accumulate_voxel_m'], fc['min_observations'])
    min_fg = int(fc['min_foreground_points'])
    v_win = int(exp_cfg['velocity_window_scans'])
    stall_step = float(exp_cfg['stall_step_threshold_m'])
    max_jump = float(exp_cfg['max_accum_step_deviation_m'])
    nom_dt = float(exp_cfg['nominal_period_s'])

    samples, per_period = [], []
    v_hist: list[float] = []
    prev_state: tuple[float, float] | None = None
    last_pose = np.eye(4, dtype=np.float64)
    last_delta = np.eye(4, dtype=np.float64)
    prev_dt = nom_dt
    last_pred_x: float | None = None
    have_lock = False

    voxelmap = small_gicp.GaussianVoxelMap(voxel_size) if variant == 'vgicp_map' else None
    map_pts_list: list[np.ndarray] = []
    map_cloud = None
    map_tree = None
    prev_pc = None
    prev_tree = None

    for fr in frames:
        xyz = fr['xyz']
        ts = fr['times']
        t_mid = fr['t_mid']
        if len(xyz) < min_fg:
            samples.append(dict(t=t_mid, x=None, foreground=int(len(xyz)), reg_s=0.0, proc_s=fr['pre_s']))
            per_period.append(fr['pre_s'])
            continue

        t0 = time.perf_counter()
        if deskew_mode == 'external' and have_lock:
            xyz_in = deskew_points_se3(xyz, ts, t_mid, last_delta, prev_dt)
        else:
            xyz_in = np.ascontiguousarray(xyz, dtype=np.float64)

        pc, tree = small_gicp.preprocess_points(
            xyz_in, downsampling_resolution=voxel_size, num_neighbors=num_neighbors, num_threads=num_threads,
        )

        if not have_lock:
            new_pose = np.eye(4, dtype=np.float64)
            converged = True
            inliers = int(len(pc.points()))
            if variant == 'vgicp_map':
                voxelmap.insert(pc, new_pose)
            elif variant in ('gicp_map', 'plane_icp_map'):
                map_pts_list = [np.asarray(pc.points(), dtype=np.float64)[:, :3]]
                map_cloud, map_tree = small_gicp.preprocess_points(
                    map_pts_list[0], downsampling_resolution=voxel_size,
                    num_neighbors=num_neighbors, num_threads=num_threads,
                )
            prev_pc, prev_tree = pc, tree
        else:
            init_guess = project_se3(last_pose @ last_delta)
            if variant == 'vgicp_map':
                res = small_gicp.align(
                    voxelmap, pc, init_T_target_source=init_guess,
                    max_correspondence_distance=max_corr, num_threads=num_threads,
                    max_iterations=max_iter, rotation_epsilon=rot_eps, translation_epsilon=trans_eps,
                )
                new_pose = project_se3(res.T_target_source)
                converged = bool(res.converged)
                inliers = int(res.num_inliers)
            elif variant in ('gicp_map', 'plane_icp_map'):
                reg_type = 'GICP' if variant == 'gicp_map' else 'PLANE_ICP'
                res = small_gicp.align(
                    map_cloud, pc, map_tree, init_T_target_source=init_guess,
                    registration_type=reg_type, max_correspondence_distance=max_corr,
                    num_threads=num_threads, max_iterations=max_iter,
                    rotation_epsilon=rot_eps, translation_epsilon=trans_eps,
                )
                new_pose = project_se3(res.T_target_source)
                converged = bool(res.converged)
                inliers = int(res.num_inliers)
            elif variant == 'gicp_s2s':
                res = small_gicp.align(
                    prev_pc, pc, prev_tree, init_T_target_source=last_delta,
                    registration_type='GICP', max_correspondence_distance=max_corr,
                    num_threads=num_threads, max_iterations=max_iter,
                    rotation_epsilon=rot_eps, translation_epsilon=trans_eps,
                )
                rel = project_se3(res.T_target_source)
                new_pose = project_se3(last_pose @ rel)
                converged = bool(res.converged)
                inliers = int(res.num_inliers)
                prev_pc, prev_tree = pc, tree
            else:
                raise ValueError(f'unknown small_gicp variant: {variant!r}')

            # Update local map for map-based variants
            st_check = pose_to_cart_state(new_pose)
            step_check = None if prev_state is None else (st_check['x'] - prev_state[1])
            moving_ok = (step_check is None) or (abs(step_check) >= stall_step)
            if variant == 'vgicp_map' and moving_ok:
                voxelmap.insert(pc, new_pose)
            elif variant in ('gicp_map', 'plane_icp_map') and moving_ok:
                R_n, t_n = new_pose[:3, :3], new_pose[:3, 3]
                pts_w = np.asarray(pc.points(), dtype=np.float64)[:, :3] @ R_n.T + t_n[None, :]
                map_pts_list.append(pts_w)
                merged_map = np.vstack(map_pts_list)
                if len(merged_map) > map_max_pts:
                    merged_map = merged_map[-map_max_pts:]
                map_cloud, map_tree = small_gicp.preprocess_points(
                    merged_map, downsampling_resolution=voxel_size,
                    num_neighbors=num_neighbors, num_threads=num_threads,
                )
                map_pts_list = [np.asarray(map_cloud.points(), dtype=np.float64)[:, :3]]

        reg_s = time.perf_counter() - t0
        st = pose_to_cart_state(new_pose)

        v_raw, v_est = None, None
        step_x = None
        if prev_state is not None:
            dt = t_mid - prev_state[0]
            if dt > 1e-6:
                step_x = st['x'] - prev_state[1]
                v_raw = step_x / dt
                v_hist = (v_hist + [v_raw])[-v_win:]
                v_est = float(np.median(v_hist))
                prev_dt = dt

        t_acc0 = time.perf_counter()
        can_accum = (not have_lock) or (
            step_x is not None
            and abs(step_x) >= stall_step * max(1.0, prev_dt / nom_dt)
            and (last_pred_x is None or abs(st['x'] - last_pred_x) <= max_jump)
        )
        if can_accum:
            _accumulate_icp_frame(acc, xyz_in, fr['source_ids'], new_pose)
        acc_s = time.perf_counter() - t_acc0

        if prev_state is not None and step_x is not None:
            last_pred_x = st['x'] + step_x
        if have_lock:
            last_delta = project_se3(invert_se3(last_pose) @ new_pose)
        last_pose = new_pose
        prev_state = (t_mid, st['x'])
        have_lock = True

        proc_s = fr['pre_s'] + reg_s + acc_s
        per_period.append(proc_s)
        samples.append(dict(
            t=t_mid, **st, v_raw=v_raw, v_est=v_est,
            foreground=int(len(xyz)), reg_s=reg_s, proc_s=proc_s,
            converged=converged, inliers=inliers,
        ))
    return samples, acc.cloud(), per_period


# --------------------------------------------------------------------------- Experiment orchestration & plotting

def run_method(method_spec: dict, scans: list[dict], manifest: dict, lidar_cfg: dict, fusion_cfg: dict,
               portal_cfg: dict, background: Background | None, exp_cfg: dict,
               fg_cache: dict[str, list[dict]]) -> tuple[list[dict], np.ndarray, list[float]]:
    kind = method_spec['kind']
    if kind == 'ours':
        return run_ours_numpy(scans, manifest, lidar_cfg, fusion_cfg, portal_cfg, background)
    mode = str(method_spec.get('mode', 'merged'))
    if mode not in fg_cache:
        fg_cache[mode] = extract_foreground_frames(
            scans, manifest, lidar_cfg, fusion_cfg, portal_cfg, background, mode=mode,
        )
    frames = fg_cache[mode]
    if kind == 'kiss_icp':
        return run_kiss_icp(frames, exp_cfg, method_spec, fusion_cfg)
    if kind == 'small_gicp':
        return run_small_gicp(frames, exp_cfg, method_spec, fusion_cfg)
    raise ValueError(f'unknown method kind: {kind!r}')


def run_pass_suite(
    cart_pass: str,
    empty_pass: str,
    exp_cfg: dict,
    app_cfg,
    *,
    run_stress: bool,
    method_filter: set[str] | None = None,
) -> dict:
    """Evaluate all configured methods (and optional stress suite) on one recorded cart pass."""
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fusion_cfg = cfg['sensors']['lidar'], cfg['fusion']
    fc = fusion_cfg['lidar_online']
    cart, env = cfg['portal']['cart'], cfg['portal']['envelope']
    portal_cfg = dict(cart=dict(width_y=cart['width_y'], height=cart['height']), envelope=env)

    cart_dir = resources.run_input(cart_pass)
    empty_dir = resources.run_input(empty_pass)
    run, empty = Run(cart_dir), Run(empty_dir)
    bg = Background.from_empty_run(empty, lidar_cfg, fc['background_voxel_m'], fc['background_dilate_voxels'],
                                   resources=resources)
    full_manifest = json.loads((cart_dir / 'manifest.json').read_text(encoding='utf-8'))
    plan = full_manifest['plan']
    motion_window = tuple(float(v) for v in plan['motion_window_s'])
    truth_t, truth_x = load_truth_trajectory(cart_dir)
    truth_bbox = load_truth_cart_bbox(ROOT, cfg['scene']['output'])
    purity = verify_foreground_purity(cart_dir, run, empty, app_cfg)

    scans = build_perturbed_scans(run, None, int(exp_cfg['seed']))
    fg_cache: dict[str, list[dict]] = {}
    methods_by_name = {m['name']: m for m in exp_cfg['methods']}

    results = {}
    for spec in exp_cfg['methods']:
        name = spec['name']
        if method_filter is not None and name not in method_filter:
            continue
        logger.info('[%s] Running method %s ...', run.pass_id, name)
        samples, cloud, pp = run_method(spec, scans, run.manifest, lidar_cfg, fusion_cfg, portal_cfg, bg, exp_cfg, fg_cache)
        ev = evaluate_run_against_truth(
            samples, cloud,
            truth_t=truth_t, truth_x=truth_x, motion_window_s=motion_window,
            truth_bbox=truth_bbox, extent_percentiles=tuple(fc['extent_percentiles']),
            motion_margin_s=float(app_cfg.evaluation.motion_margin_s),
            entry_window_s=float(exp_cfg['entry_window_s']),
            exit_window_s=float(exp_cfg['exit_window_s']),
            stop_tail_margin_s=float(exp_cfg['stop_tail_margin_s']),
            budget_s=float(fc['latency_budget_s']),
            per_period_proc_s=pp,
        )
        ev['spec'] = spec
        results[name] = ev

    stress_results = {}
    if run_stress:
        stress_names = [n for n in exp_cfg['stress_methods'] if method_filter is None or n in method_filter]
        for s_spec in exp_cfg['stress_cases']:
            s_name = s_spec['name']
            logger.info('[%s] Running stress case %s ...', run.pass_id, s_name)
            p_scans = build_perturbed_scans(run, s_spec, int(exp_cfg['seed']))
            p_cache: dict[str, list[dict]] = {}
            stress_results[s_name] = dict(description=s_spec['description'], methods={})
            for m_name in stress_names:
                spec = methods_by_name[m_name]
                samples, cloud, pp = run_method(
                    spec, p_scans, run.manifest, lidar_cfg, fusion_cfg, portal_cfg, bg, exp_cfg, p_cache,
                )
                ev = evaluate_run_against_truth(
                    samples, cloud,
                    truth_t=truth_t, truth_x=truth_x, motion_window_s=motion_window,
                    truth_bbox=truth_bbox, extent_percentiles=tuple(fc['extent_percentiles']),
                    motion_margin_s=float(app_cfg.evaluation.motion_margin_s),
                    entry_window_s=float(exp_cfg['entry_window_s']),
                    exit_window_s=float(exp_cfg['exit_window_s']),
                    stop_tail_margin_s=float(exp_cfg['stop_tail_margin_s']),
                    budget_s=float(fc['latency_budget_s']),
                    per_period_proc_s=pp,
                )
                # Strip per-frame time series from stress results to keep JSON compact
                ev.pop('series', None)
                stress_results[s_name]['methods'][m_name] = ev

    return dict(
        cart_pass=run.pass_id,
        empty_pass=empty.pass_id,
        plan=plan,
        foreground_purity=purity,
        methods=results,
        stress=stress_results,
    )


def _pkg_version(name: str) -> str | None:
    try:
        return importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError:
        return None


def generate_plots(full_report: dict, plots_dir: Path) -> list[Path]:
    """Generate publication-quality matplotlib comparison plots (lazy import, Agg backend)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plots_dir = Path(plots_dir)
    plots_dir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []

    plt.rcParams.update({
        'figure.facecolor': '#ffffff',
        'axes.facecolor': '#f8fafc',
        'axes.grid': True,
        'grid.alpha': 0.35,
        'grid.linestyle': '--',
        'font.size': 9.5,
        'axes.titlesize': 10.5,
        'axes.titleweight': 'bold',
    })

    passes = full_report['passes']
    primary_key = 'pass_0005' if 'pass_0005' in passes else next(iter(passes))
    p_data = passes[primary_key]
    core_order = [
        ('ours_numpy', 'Ours (1-DoF numpy)', '#0284c7', '-', 2.2),
        ('kiss_merged_v002_extdeskew', 'KISS-ICP (v=0.02, ext deskew)', '#ea580c', '-', 1.8),
        ('small_gicp_map_4t', 'small_gicp GICP (map, 4t)', '#16a34a', '-', 1.8),
        ('small_plane_icp_map_4t', 'small_gicp PLANE_ICP (map, 4t)', '#9333ea', '--', 1.6),
        ('small_gicp_s2s_4t', 'small_gicp GICP (scan-to-scan)', '#dc2626', ':', 1.5),
    ]

    # ---- Plot 1: Trajectory error, velocity, and 6-DoF parasitic drift (pass_0005)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.5), constrained_layout=True)
    fig.suptitle(f'LiDAR Motion Comparison vs Truth — {primary_key} (bg {p_data["empty_pass"]})', fontsize=13, fontweight='bold')
    ax_disp, ax_vel, ax_yz, ax_yaw = axes.ravel()

    t_win = p_data['plan']['motion_window_s']
    for ax in (ax_disp, ax_vel, ax_yz, ax_yaw):
        ax.axvline(t_win[0], color='#64748b', lw=0.9, ls=':')
        ax.axvline(t_win[1], color='#64748b', lw=0.9, ls=':')

    # Plot truth velocity reference
    ours_s = p_data['methods'].get('ours_numpy', {}).get('series')
    if ours_s:
        ax_vel.plot(ours_s['t'], ours_s['v_true'], color='#0f172a', lw=1.4, ls='--', label='Truth v(t)')

    for key, label, col, ls, lw in core_order:
        m = p_data['methods'].get(key)
        if not m or m.get('failed') or 'series' not in m:
            continue
        s = m['series']
        t = np.asarray(s['t'], float)
        ax_disp.plot(t, s['disp_err_mm'], color=col, ls=ls, lw=lw, label=label)
        v_arr = np.array([np.nan if v is None else v for v in s['v_est']], float)
        ax_vel.plot(t, v_arr, color=col, ls=ls, lw=lw, label=label)
        if key != 'ours_numpy':
            ax_yz.plot(t, s['y_mm'], color=col, ls=ls, lw=lw, label=f'{label} (Y)')
            ax_yaw.plot(t, s['yaw_deg'], color=col, ls=ls, lw=lw, label=label)

    ax_disp.axhline(0.0, color='#334155', lw=0.8)
    ax_disp.set_title('Along-Track Displacement Error (mm)')
    ax_disp.set_xlabel('Sim time t (s)')
    ax_disp.set_ylabel('s_est - s_true (mm)')
    ax_disp.legend(loc='best', fontsize=8)

    ax_vel.set_title('Estimated Along-Track Velocity (5-scan median)')
    ax_vel.set_xlabel('Sim time t (s)')
    ax_vel.set_ylabel('Velocity (m/s)')
    ax_vel.legend(loc='best', fontsize=8)

    ax_yz.axhline(0.0, color='#334155', lw=0.8)
    ax_yz.set_title('Parasitic Lateral Drift Y (6-DoF ICP; truth = 0 mm)')
    ax_yz.set_xlabel('Sim time t (s)')
    ax_yz.set_ylabel('Lateral Y (mm)')
    ax_yz.legend(loc='best', fontsize=8)

    ax_yaw.axhline(0.0, color='#334155', lw=0.8)
    ax_yaw.set_title('Parasitic Yaw Drift (6-DoF ICP; truth = 0 deg)')
    ax_yaw.set_xlabel('Sim time t (s)')
    ax_yaw.set_ylabel('Yaw (deg)')
    ax_yaw.legend(loc='best', fontsize=8)

    p1 = plots_dir / '01_icp_trajectory_velocity_drift.png'
    fig.savefig(p1, dpi=160)
    plt.close(fig)
    saved.append(p1)

    # ---- Plot 2: Dimensions error & Per-Period Runtime across methods (both passes if present)
    bar_methods = [
        ('ours_numpy', 'Ours\n(1-DoF)'),
        ('kiss_merged_v002_extdeskew', 'KISS\nv=0.02\next'),
        ('kiss_merged_v002_nodeskew', 'KISS\nv=0.02\nno-dsk'),
        ('kiss_merged_v002_nativedeskew', 'KISS\nv=0.02\nnative'),
        ('kiss_merged_v001_extdeskew', 'KISS\nv=0.01'),
        ('kiss_merged_v003_extdeskew', 'KISS\nv=0.03'),
        ('small_gicp_map_4t', 'GICP\nmap 4t'),
        ('small_gicp_map_1t', 'GICP\nmap 1t'),
        ('small_vgicp_map_4t', 'VGICP\nmap 4t'),
        ('small_plane_icp_map_4t', 'PLANE\nmap 4t'),
        ('small_gicp_s2s_4t', 'GICP\ns2s 4t'),
    ]
    present = [(k, lbl) for k, lbl in bar_methods if k in p_data['methods'] and not p_data['methods'][k].get('failed')]

    fig, (ax_dim, ax_rt) = plt.subplots(2, 1, figsize=(13.5, 8.2), constrained_layout=True)
    fig.suptitle(f'Cart Dimensions Error & CPU Runtime — {primary_key} (CPU-only, Option A Budget = 100 ms/period)',
                 fontsize=12.5, fontweight='bold')
    xs = np.arange(len(present))
    w = 0.25
    err_l, err_w, err_h = [], [], []
    reg_p50, reg_p95, per_p95 = [], [], []
    for k, _ in present:
        m = p_data['methods'][k]
        em = m['cart_cloud']['error_mm'] or [0.0, 0.0, 0.0]
        err_l.append(em[0]); err_w.append(em[1]); err_h.append(em[2])
        reg_p50.append(m['runtime_ms']['registration']['p50'] or 0.0)
        reg_p95.append(m['runtime_ms']['registration']['p95'] or 0.0)
        per_p95.append(m['runtime_ms']['per_period']['p95'] or 0.0)

    ax_dim.bar(xs - w, err_l, width=w, label='Length X err (mm)', color='#0284c7')
    ax_dim.bar(xs,     err_w, width=w, label='Width Y err (mm)', color='#f97316')
    ax_dim.bar(xs + w, err_h, width=w, label='Height Z err (mm)', color='#16a34a')
    ax_dim.axhline(0.0, color='#334155', lw=0.9)
    ax_dim.set_xticks(xs)
    ax_dim.set_xticklabels([lbl for _, lbl in present], fontsize=8.5)
    ax_dim.set_ylabel('Extent Error vs Truth BBox (mm)')
    ax_dim.set_title('Accumulated Cloud Extent p0.5–p99.5 Error vs Reference BBox [0.769, 0.941, 0.281] m')
    ax_dim.legend(loc='best', fontsize=8.5)

    ax_rt.bar(xs - w, reg_p50, width=w, label='Registration p50 (ms)', color='#38bdf8')
    ax_rt.bar(xs,     reg_p95, width=w, label='Registration p95 (ms)', color='#0369a1')
    ax_rt.bar(xs + w, per_p95, width=w, label='End-to-end period p95 (ms)', color='#f59e0b')
    ax_rt.axhline(20.0, color='#16a34a', lw=1.1, ls='--', label='Working LiDAR target (20 ms/scan)')
    ax_rt.axhline(100.0, color='#dc2626', lw=1.1, ls=':', label='Hard period budget (100 ms/period)')
    ax_rt.set_xticks(xs)
    ax_rt.set_xticklabels([lbl for _, lbl in present], fontsize=8.5)
    ax_rt.set_ylabel('CPU Time (ms)')
    ax_rt.set_title('Per-Call Registration & Per-Period Total CPU Runtime (Desktop AMD64, No GPU)')
    ax_rt.legend(loc='best', fontsize=8.5, ncol=2)

    p2 = plots_dir / '02_icp_dimensions_and_runtime.png'
    fig.savefig(p2, dpi=160)
    plt.close(fig)
    saved.append(p2)

    # ---- Plot 3: Stress suite & Single-stream / Pass-0007 cross-check
    stress = p_data.get('stress') or {}
    if stress:
        s_names = list(stress.keys())
        m_list = [
            ('ours_numpy', 'Ours (1-DoF)', '#0284c7'),
            ('kiss_merged_v002_extdeskew', 'KISS-ICP (v=0.02)', '#ea580c'),
            ('small_gicp_map_4t', 'small_gicp GICP', '#16a34a'),
            ('small_plane_icp_map_4t', 'small_gicp PLANE_ICP', '#9333ea'),
        ]
        fig, (ax_sdisp, ax_svel) = plt.subplots(1, 2, figsize=(13.5, 5.2), constrained_layout=True)
        fig.suptitle(f'Robustness Stress Suite — {primary_key} (Sparse, Dropout, Sensor Blackout, 2x Speed)',
                     fontsize=12.5, fontweight='bold')
        sx = np.arange(len(s_names))
        bw = 0.2
        for i, (mk, mlbl, mcol) in enumerate(m_list):
            d_vals, v_vals, fails = [], [], []
            for sn in s_names:
                ev = stress[sn]['methods'].get(mk) or {}
                failed = bool(ev.get('failed'))
                d = (ev.get('displacement_m') or {}).get('motion', {}).get('rmse')
                v = (ev.get('velocity_mps') or {}).get('interior', {}).get('rmse')
                fails.append(failed or d is None)
                d_vals.append(d * 1e3 if (not failed and d is not None) else 0.0)
                v_vals.append(v * 1e3 if (not failed and v is not None) else 0.0)
            offs = (i - 1.5) * bw
            ax_sdisp.bar(sx + offs, d_vals, width=bw, label=mlbl, color=mcol)
            ax_svel.bar(sx + offs, v_vals, width=bw, label=mlbl, color=mcol)
            for j, is_fail in enumerate(fails):
                if is_fail:
                    ax_sdisp.text(sx[j] + offs, 1.35, 'FAIL', color='#dc2626', fontsize=7.5,
                                  fontweight='bold', ha='center', va='bottom', rotation=90)
                    ax_svel.text(sx[j] + offs, 1.25, 'FAIL', color='#dc2626', fontsize=7.5,
                                 fontweight='bold', ha='center', va='bottom', rotation=90)
                else:
                    if d_vals[j] >= 50.0:
                        ax_sdisp.text(sx[j] + offs, d_vals[j] * 1.12, f'{d_vals[j]:.0f}',
                                      fontsize=7.2, ha='center', va='bottom', color='#1e293b')
                    if v_vals[j] >= 20.0:
                        ax_svel.text(sx[j] + offs, v_vals[j] * 1.12, f'{v_vals[j]:.0f}',
                                     fontsize=7.2, ha='center', va='bottom', color='#1e293b')

        short_s = [n.replace('_', '\n') for n in s_names]
        ax_sdisp.set_yscale('log')
        ax_sdisp.set_ylim(1.0, 500.0)
        ax_sdisp.set_xticks(sx); ax_sdisp.set_xticklabels(short_s, fontsize=8.5)
        ax_sdisp.set_ylabel('Displacement RMSE (mm, log scale)')
        ax_sdisp.set_title('Along-Track Displacement RMSE Under Stress')
        ax_sdisp.legend(loc='upper right', fontsize=8)

        ax_svel.set_yscale('log')
        ax_svel.set_ylim(1.0, 500.0)
        ax_svel.set_xticks(sx); ax_svel.set_xticklabels(short_s, fontsize=8.5)
        ax_svel.set_ylabel('Interior Velocity RMSE (mm/s, log scale)')
        ax_svel.set_title('Interior Velocity RMSE [1.5, 6.9] s Under Stress')
        ax_svel.legend(loc='upper right', fontsize=8)

        p3 = plots_dir / '03_icp_stress_robustness.png'
        fig.savefig(p3, dpi=160)
        plt.close(fig)
        saved.append(p3)

    return saved


def _fmt_num(val, digits=2, scale=1.0) -> str:
    if val is None:
        return '—'
    return f'{float(val) * scale:.{digits}f}'


def format_markdown_report(full_report: dict) -> str:
    env = full_report['environment']
    L = [
        '# KISS-ICP & small_gicp Comparison Benchmark Report',
        '',
        f"- **Platform:** {env['platform']} · Python {env['python']} (CPU only, no Isaac Sim / no GPU)",
        f"- **Packages:** numpy {env['packages']['numpy']} · kiss-icp {env['packages']['kiss-icp']} · "
        f"small-gicp {env['packages']['small-gicp']} · matplotlib {env['packages']['matplotlib']}",
        f"- **Experiment config:** `{full_report['experiment_file']}`",
        '',
    ]

    for p_key, p_data in full_report['passes'].items():
        pur = p_data['foreground_purity']
        L.extend([
            f"## {p_key} (background `{p_data['empty_pass']}`)",
            '',
            f"- **Plan:** speed `{p_data['plan']['speed_mps']}` m/s, x `{p_data['plan']['x_start']}..{p_data['plan']['x_end']}` m, "
            f"motion window `{p_data['plan']['motion_window_s']}` s",
            f"- **Foreground purity (truth):** `{pur['foreground_cart_share']:.4%}` "
            f"({pur['foreground_cart_points']}/{pur['foreground_points']} corridor foreground points are cart; "
            f"non-cart: `{pur['non_cart_breakdown']}`)",
            '',
            '| Method | Mode | Disp RMSE / Off-Inv / End Drift (mm) | Stop Drift (mm) | Vel RMSE / Max [1.5,6.9] (m/s) | Entry / Exit Vel RMSE (m/s) | Max \\|Y\\| / \\|Z\\| (mm) | Max Yaw (deg) | Extent Err L/W/H (mm) | Reg p50/p95 (ms) | Period p95/max (ms) |',
            '|---|---|---|---|---|---|---|---|---|---|---|',
        ])
        for m_name, ev in p_data['methods'].items():
            if ev.get('failed'):
                L.append(f'| `{m_name}` | {ev.get("spec", {}).get("mode", "—")} | FAILED | — | — | — | — | — | — | — | — |')
                continue
            dm = ev['displacement_m']
            vm = ev['velocity_mps']
            p6 = ev['parasitic_6dof']
            cc = ev['cart_cloud']
            rt = ev['runtime_ms']
            mode_str = ev['spec'].get('mode', '—')
            disp_s = (f"{_fmt_num(dm['motion']['rmse'], 2, 1e3)} / {_fmt_num(dm['offset_invariant']['rmse'], 2, 1e3)} / "
                      f"{_fmt_num(dm['end_drift_mm'], 2)}")
            vel_s = f"{_fmt_num(vm['interior']['rmse'], 4)} / {_fmt_num(vm['interior']['max_abs'], 4)}"
            ee_s = f"{_fmt_num(vm['entry']['rmse'], 4)} / {_fmt_num(vm['exit']['rmse'], 4)}"
            yz_s = f"{_fmt_num(p6['lateral_y_mm']['max_abs'], 2)} / {_fmt_num(p6['vertical_z_mm']['max_abs'], 2)}"
            yaw_s = _fmt_num(p6['yaw_deg']['max_abs'], 3)
            ext_s = '—' if not cc['error_mm'] else f"{cc['error_mm'][0]:+.1f} / {cc['error_mm'][1]:+.1f} / {cc['error_mm'][2]:+.1f}"
            reg_s = f"{_fmt_num(rt['registration']['p50'], 2)} / {_fmt_num(rt['registration']['p95'], 2)}"
            per_s = f"{_fmt_num(rt['per_period']['p95'], 2)} / {_fmt_num(rt['per_period']['max'], 2)}"
            L.append(f'| `{m_name}` | {mode_str} | {disp_s} | {_fmt_num(dm["stop_tail_drift_mm"], 2)} | {vel_s} | {ee_s} | {yz_s} | {yaw_s} | {ext_s} | {reg_s} | {per_s} |')
        L.append('')

        if p_data.get('stress'):
            L.extend([
                f'### Stress Suite — {p_key}',
                '',
                '| Stress Case | Method | Disp RMSE / End Drift (mm) | Vel RMSE [1.5,6.9] (m/s) | Max \\|Y\\| (mm) | Max Yaw (deg) | Extent Err L/W/H (mm) |',
                '|---|---|---|---|---|---|---|',
            ])
            for s_name, s_data in p_data['stress'].items():
                for m_name, ev in s_data['methods'].items():
                    if ev.get('failed'):
                        L.append(f'| `{s_name}` | `{m_name}` | FAILED | — | — | — | — |')
                        continue
                    dm = ev['displacement_m']
                    vm = ev['velocity_mps']
                    p6 = ev['parasitic_6dof']
                    cc = ev['cart_cloud']
                    ext_s = '—' if not cc['error_mm'] else f"{cc['error_mm'][0]:+.1f} / {cc['error_mm'][1]:+.1f} / {cc['error_mm'][2]:+.1f}"
                    L.append(
                        f"| `{s_name}` | `{m_name}` | {_fmt_num(dm['motion']['rmse'], 2, 1e3)} / {_fmt_num(dm['end_drift_mm'], 2)} | "
                        f"{_fmt_num(vm['interior']['rmse'], 4)} | {_fmt_num(p6['lateral_y_mm']['max_abs'], 2)} | "
                        f"{_fmt_num(p6['yaw_deg']['max_abs'], 3)} | {ext_s} |"
                    )
            L.append('')

    return '\n'.join(L) + '\n'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cart', action='append', required=True, help='recorded cart pass(es), e.g. pass_0005 (repeatable)')
    ap.add_argument('--empty', required=True, help='empty-track pass for static background, e.g. pass_0004')
    ap.add_argument('--experiment', default='experiments/icp_comparison.yaml', help='experiment plan YAML')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--plots-dir', help='optional directory to also write comparison PNG plots')
    ap.add_argument('--stress-pass', default='pass_0005', help='pass ID on which to run the stress suite (empty = none)')
    ap.add_argument('--no-plots', action='store_true', help='skip matplotlib plot generation')
    ap.add_argument('--methods', help='comma-separated subset of method names to run')
    a = ap.parse_args(argv)

    overrides = {'runtime': {'output_root': a.output_root}} if a.output_root is not None else None
    app_cfg = load_config(overrides=overrides)
    exp_path = Path(a.experiment)
    if not exp_path.is_absolute():
        exp_path = ROOT / exp_path
    exp_cfg = load_experiment_yaml(exp_path)
    m_filter = {s.strip() for s in a.methods.split(',') if s.strip()} if a.methods else None

    passes_out = {}
    for cart_pass in a.cart:
        run_stress = bool(a.stress_pass) and (Path(cart_pass).name == a.stress_pass)
        res = run_pass_suite(cart_pass, a.empty, exp_cfg, app_cfg, run_stress=run_stress, method_filter=m_filter)
        passes_out[res['cart_pass']] = res

    full_report = dict(
        experiment_file=exp_path.relative_to(ROOT).as_posix() if exp_path.is_relative_to(ROOT) else str(exp_path),
        environment=dict(
            platform=f'{platform.system()} {platform.release()} ({platform.machine()})',
            python=platform.python_version(),
            packages={
                'numpy': _pkg_version('numpy'),
                'pyyaml': _pkg_version('PyYAML'),
                'kiss-icp': _pkg_version('kiss-icp'),
                'small-gicp': _pkg_version('small-gicp'),
                'matplotlib': _pkg_version('matplotlib'),
            },
        ),
        passes=passes_out,
    )

    out_dir = app_cfg.resources.result_dir('evaluation_icp')
    out_dir.mkdir(parents=True, exist_ok=True)
    md = format_markdown_report(full_report)
    app_cfg.resources.writable(out_dir / 'report.json').write_text(json.dumps(full_report, indent=1), encoding='utf-8')
    app_cfg.resources.writable(out_dir / 'report.md').write_text(md, encoding='utf-8')
    logger.info('Wrote ICP comparison report to %s', out_dir)

    if not a.no_plots:
        plot_targets = [out_dir]
        if a.plots_dir:
            plot_targets.append(Path(a.plots_dir))
        for pdir in plot_targets:
            saved = generate_plots(full_report, pdir)
            logger.info('Saved %d plot(s) to %s', len(saved), pdir)
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s', stream=sys.stdout)
    sys.exit(main())
