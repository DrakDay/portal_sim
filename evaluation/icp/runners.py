"""Method runners of the offline ICP benchmark: our production fusion, KISS-ICP and small_gicp.

Split out of evaluation/icp_benchmark.py (2026-12-20). kiss_icp and small_gicp are imported lazily inside
their runners, so this module imports in Isaac Sim's bundled Python with neither package installed and the
pure parts of the benchmark stay unit-testable. Every runner takes the uniform frames evaluation/icp/frames.py
builds and returns the same (samples, cart cloud, per-period seconds) triple, which is what makes them
comparable at all.
"""
from __future__ import annotations

import json
import time

import numpy as np

from evaluation.icp.frames import extract_foreground_frames
from evaluation.icp.se3 import deskew_points_se3, invert_se3, pose_to_cart_state, project_se3
from fusion.lidar.accumulation import CartAccumulator
from fusion.lidar.background import Background
from fusion.online import OnlineLidarFusion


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

    # Instrument MotionEstimator.estimate without modifying fusion/. The pipeline names its non-stage
    # collaborators (2026-12-20), so this no longer has to know which attribute holds the estimator.
    motion = fusion.collaborators['4_motion']
    orig_estimate = motion.estimate
    reg_times: list[float] = []

    def _timed_estimate(*args, **kwargs):
        t0 = time.perf_counter()
        out = orig_estimate(*args, **kwargs)
        reg_times.append(time.perf_counter() - t0)
        return out

    motion.estimate = _timed_estimate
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

# --------------------------------------------------------------------------- Method dispatch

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
