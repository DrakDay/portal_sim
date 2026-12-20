"""Truth readers and accuracy metrics of the offline ICP benchmark. This module reads truth.

Split out of evaluation/icp_benchmark.py (2026-12-20). Reading truth (truth/cart_trajectory.csv, the truth
hit prims, clearance.cart_bbox) is allowed in evaluation/ and nowhere else, so keeping it in one named module
makes the boundary visible instead of burying it in the middle of a 1340-line file.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from fusion.lidar.accumulation import cloud_dimensions
from fusion.lidar.background import Background
from portal_core import Run, select_mask, sensor_to_portal
from portal_core.runs.truth import HitClasses, hit_prim_table, load_cart_trajectory, load_hits
from portal_core.sensors.lidar import resolve_lidar_devices


def load_truth_trajectory(run_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """(t_s, cart_x_m) float64 arrays; the reader lives with the file name it reads."""
    return load_cart_trajectory(run_dir)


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
