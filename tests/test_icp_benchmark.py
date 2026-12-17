"""Deterministic tests for evaluation/icp_benchmark.py (always-on pure tests + optional venv integration tests)."""
from __future__ import annotations

import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np

from evaluation.icp_benchmark import (
    build_perturbed_scans,
    deskew_points_se3,
    evaluate_run_against_truth,
    invert_se3,
    load_truth_trajectory,
    pose_to_cart_state,
    project_se3,
    run_kiss_icp,
    run_small_gicp,
    se3_exp,
    se3_log,
    truth_at,
)
from portal_core import LIDAR_DTYPE, Run
from portal_core.config import load_config, load_experiment_yaml
from portal_core.runs.writer import RunWriter
from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(environ={})


def _has_module(name: str) -> bool:
    return importlib.util.find_spec(name) is not None


def _synthetic_cart_box(seed: int = 7) -> np.ndarray:
    """Rigid 3D open-box cloud mimicking rail cart dimensions (0.76 x 0.92 x 0.27 m)."""
    rng = np.random.default_rng(seed)
    sides = [
        np.column_stack([rng.uniform(-0.38, 0.38, 300), np.full(300, +0.46), rng.uniform(0.0, 0.27, 300)]),
        np.column_stack([rng.uniform(-0.38, 0.38, 300), np.full(300, -0.46), rng.uniform(0.0, 0.27, 300)]),
        np.column_stack([np.full(150, -0.38), rng.uniform(-0.46, 0.46, 150), rng.uniform(0.0, 0.27, 150)]),
        np.column_stack([np.full(150, +0.38), rng.uniform(-0.46, 0.46, 150), rng.uniform(0.0, 0.27, 150)]),
        np.column_stack([rng.uniform(-0.38, 0.38, 200), rng.uniform(-0.46, 0.46, 200), np.full(200, 0.27)]),
    ]
    return np.vstack(sides).astype(np.float64)


class IcpBenchmarkPureTests(unittest.TestCase):
    def test_se3_inverse_log_exp_and_kinematic_duality(self):
        for rpy, xyz in (
            ((0.0, 0.0, 0.0), (0.25, 0.0, 0.0)),
            ((0.0, 0.0, 2.5), (0.25, 0.015, -0.008)),
            ((1.2, -1.8, 3.4), (-0.42, 0.03, 0.01)),
        ):
            T_cart = np.eye(4, dtype=np.float64)
            T_cart[:3, :3] = rotmat_rpy_deg(*rpy)
            T_cart[:3, 3] = xyz

            T_icp = invert_se3(T_cart)
            np.testing.assert_allclose(T_cart @ T_icp, np.eye(4), atol=1e-12)
            np.testing.assert_allclose(se3_exp(se3_log(T_cart)), T_cart, atol=1e-11)
            np.testing.assert_allclose(se3_exp(se3_log(T_icp)), T_icp, atol=1e-11)

            st = pose_to_cart_state(T_icp)
            self.assertAlmostEqual(st['x'], xyz[0], places=10)
            self.assertAlmostEqual(st['y'], xyz[1], places=10)
            self.assertAlmostEqual(st['z'], xyz[2], places=10)
            self.assertAlmostEqual(st['roll_deg'], rpy[0], places=9)
            self.assertAlmostEqual(st['pitch_deg'], rpy[1], places=9)
            self.assertAlmostEqual(st['yaw_deg'], rpy[2], places=9)

            # Verify transforming a moving portal point by T_icp recovers the static cart point
            q_cart = np.array([0.3, -0.2, 0.15])
            q_portal = T_cart[:3, :3] @ q_cart + T_cart[:3, 3]
            q_recovered = T_icp[:3, :3] @ q_portal + T_icp[:3, 3]
            np.testing.assert_allclose(q_recovered, q_cart, atol=1e-12)

        # Chained SE(3) updates with tiny scale perturbation stay orthonormal under project_se3
        last_pose = np.eye(4, dtype=np.float64)
        last_delta = np.eye(4, dtype=np.float64)
        last_delta[:3, :3] = rotmat_rpy_deg(0.05, -0.03, 0.08)
        last_delta[:3, 3] = [-0.025, 0.001, 0.0]
        for _ in range(100):
            guess = project_se3(last_pose @ last_delta)
            perturbed = guess.copy()
            perturbed[:3, :3] *= (1.0 + 1e-6)
            new_pose = project_se3(perturbed)
            last_delta = project_se3(invert_se3(last_pose) @ new_pose)
            last_pose = new_pose
        self.assertLess(float(np.linalg.norm(last_pose[:3, :3].T @ last_pose[:3, :3] - np.eye(3))), 1e-13)
        self.assertAlmostEqual(float(np.linalg.det(last_pose[:3, :3])), 1.0, places=13)

    def test_deskew_points_se3_removes_left_right_sweep_shear(self):
        # Cart moves +0.25 m/s along +X -> virtual sensor delta over 0.1 s is -0.025 m along X.
        # Right LiDAR hits cart at t_start + 0.009 s; Left LiDAR hits cart at t_start + 0.089 s (2.0 cm shear!).
        t_start, dt_period = 2.0, 0.1
        t_mid = t_start + 0.5 * dt_period
        v_cart = 0.25
        base_pts = np.array([[0.0, -0.45, 0.15], [0.0, +0.45, 0.15]], dtype=np.float64)
        times = np.array([t_start + 0.009, t_start + 0.089], dtype=np.float64)
        obs = base_pts.copy()
        obs[:, 0] += v_cart * (times - t_start)
        self.assertAlmostEqual(obs[1, 0] - obs[0, 0], 0.020, places=9)  # 2.0 cm raw shear

        delta_T_icp = np.eye(4, dtype=np.float64)
        delta_T_icp[0, 3] = -v_cart * dt_period
        deskewed = deskew_points_se3(obs, times, t_mid, delta_T_icp, dt_period)
        expected_x = v_cart * (t_mid - t_start)
        np.testing.assert_allclose(deskewed[:, 0], [expected_x, expected_x], atol=1e-12)
        np.testing.assert_allclose(deskewed[:, 1:], base_pts[:, 1:], atol=1e-12)

        # Also check small-angle SE(3) rotation + translation deskew at endpoints t_ref and t_ref + dt_period
        T_step = np.eye(4, dtype=np.float64)
        T_step[:3, :3] = rotmat_rpy_deg(0.0, 0.0, -2.0)
        T_step[:3, 3] = [-0.025, 0.002, 0.0]
        p0 = np.array([[0.2, 0.3, 0.1], [0.2, 0.3, 0.1]], dtype=np.float64)
        out = deskew_points_se3(p0, np.array([t_mid, t_mid + dt_period]), t_mid, T_step, dt_period)
        np.testing.assert_allclose(out[0], p0[0], atol=1e-12)
        np.testing.assert_allclose(out[1], T_step[:3, :3] @ p0[1] + T_step[:3, 3], atol=1e-11)

    def test_truth_trajectory_and_metrics_evaluation(self):
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp) / 'pass_synth'
            (run_dir / 'truth').mkdir(parents=True)
            rows = ['t,cart_x']
            for i in range(0, 78):
                t = i * 0.1
                x = -0.8 if t < 1.0 else (0.8 if t > 7.4 else -0.8 + 0.25 * (t - 1.0))
                rows.append(f'{t:.6f},{x:.6f}')
            (run_dir / 'truth' / 'cart_trajectory.csv').write_text('\n'.join(rows) + '\n', encoding='utf-8')
            tt, tx = load_truth_trajectory(run_dir)
            xq, vq = truth_at(np.array([0.5, 2.0, 7.6]), tt, tx)
            np.testing.assert_allclose(xq, [-0.8, -0.55, 0.8], atol=1e-9)
            np.testing.assert_allclose(vq, [0.0, 0.25, 0.0], atol=1e-9)

            # Synthetic tracked samples with known +2 mm/s velocity bias (+12.8 mm drift over 6.4 s) and +5 mm Y offset
            samples = []
            for k in range(67):
                t = 1.05 + k * 0.1
                x_t = float(np.interp(t, tt, tx)) - float(np.interp(1.05, tt, tx))
                drift = 0.002 * min(max(t - 1.05, 0.0), 6.35)
                samples.append(dict(
                    t=t, x=x_t + drift, y=0.005, z=-0.002,
                    roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.4,
                    v_est=0.252 if t <= 7.4 else 0.0, v_raw=0.252 if t <= 7.4 else 0.0,
                    reg_s=0.004, proc_s=0.009,
                ))
            box = _synthetic_cart_box()
            cloud = np.column_stack([box, np.zeros(len(box))])
            ev = evaluate_run_against_truth(
                samples, cloud,
                truth_t=tt, truth_x=tx, motion_window_s=(1.0, 7.4),
                truth_bbox=[[-0.38, -0.46, 0.0], [0.38, 0.46, 0.27]],
                extent_percentiles=(0.5, 99.5), motion_margin_s=0.5,
                entry_window_s=0.8, exit_window_s=0.8, stop_tail_margin_s=0.05,
                budget_s=0.1, per_period_proc_s=[0.009] * len(samples),
            )
            self.assertFalse(ev['failed'])
            self.assertAlmostEqual(ev['velocity_mps']['interior']['rmse'], 0.002, places=6)
            self.assertAlmostEqual(ev['parasitic_6dof']['lateral_y_mm']['max_abs'], 5.0, places=6)
            self.assertAlmostEqual(ev['parasitic_6dof']['yaw_deg']['max_abs'], 0.4, places=6)
            self.assertAlmostEqual(ev['displacement_m']['end_drift_mm'], 12.6, delta=0.4)
            self.assertAlmostEqual(ev['displacement_m']['stop_tail_drift_mm'], 0.0, places=6)
            self.assertEqual(ev['runtime_ms']['periods_over_budget'], 0)

    def test_stress_perturbations_are_deterministic_and_exact(self):
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp) / 'pass_p')
            for k in range(6):
                t0 = 3.2 + k * 0.1
                for stream in ('lidar_left', 'lidar_right'):
                    pts = np.zeros(64, LIDAR_DTYPE)
                    pts['ring'] = np.arange(64, dtype=np.uint16)
                    pts['x'] = 1.0
                    pts['t'] = t0 + 0.05
                    w.write_lidar_scan(stream, pts, t0, t0 + 0.1, {})
            w.finish(dict(streams={s: dict(kind='lidar') for s in ('lidar_left', 'lidar_right')}))
            run = Run(w.dir)

            # Ring stride 2 -> 32 rings kept per scan
            s_ring = build_perturbed_scans(run, dict(ring_stride=2), seed=42)
            self.assertEqual(len(s_ring), 12)
            self.assertTrue(all(len(sc['points']) == 32 for sc in s_ring))

            # Random dropout deterministic for fixed seed
            s_drop_a = build_perturbed_scans(run, dict(dropout_keep_share=0.5), seed=42)
            s_drop_b = build_perturbed_scans(run, dict(dropout_keep_share=0.5), seed=42)
            for a, b in zip(s_drop_a, s_drop_b):
                np.testing.assert_array_equal(a['points'], b['points'])

            # Left blackout window drops lidar_left inside [3.4, 3.6] only
            s_blk = build_perturbed_scans(run, dict(drop_stream='lidar_left', drop_window_s=[3.4, 3.6]), seed=42)
            dropped_left = [sc for sc in s_blk if sc['stream'] == 'lidar_left' and 3.4 <= sc['entry']['t_start'] + 0.05 <= 3.6]
            self.assertEqual(len(dropped_left), 0)
            self.assertEqual(len([sc for sc in s_blk if sc['stream'] == 'lidar_right']), 6)

            # Scan stride 2 keeps 3 periods (6 scans)
            s_str = build_perturbed_scans(run, dict(scan_stride=2), seed=42)
            self.assertEqual(len(s_str), 6)

    def test_experiment_yaml_loads_through_config_loader(self):
        exp = load_experiment_yaml(ROOT / 'experiments' / 'icp_comparison.yaml')
        names = [m['name'] for m in exp['methods']]
        self.assertIn('ours_numpy', names)
        self.assertIn('kiss_merged_v002_extdeskew', names)
        self.assertIn('small_gicp_map_4t', names)
        self.assertIn('small_plane_icp_map_4t', names)
        self.assertGreaterEqual(len(exp['stress_cases']), 5)


class IcpBenchmarkOptionalVenvTests(unittest.TestCase):
    def _synthetic_frames(self, n_frames: int = 12, speed: float = 0.25, dt: float = 0.1):
        box = _synthetic_cart_box()
        frames = []
        for k in range(n_frames):
            t0 = 1.0 + k * dt
            t1 = t0 + dt
            t_mid = 0.5 * (t0 + t1)
            # Mimic opposing LiDAR sweep times (+9 ms right, +89 ms left)
            ts = np.where(box[:, 1] < 0, t0 + 0.009, t0 + 0.089)
            pts = box.copy()
            pts[:, 0] += speed * (ts - 1.0)
            srcs = np.where(box[:, 1] < 0, 1, 0).astype(np.int32)
            frames.append(dict(t_start=t0, t_end=t1, t_mid=t_mid, xyz=pts, times=ts, source_ids=srcs, pre_s=0.0))
        return frames

    @unittest.skipUnless(_has_module('kiss_icp'), 'kiss_icp not installed in this Python (expected in Isaac Python)')
    def test_kiss_icp_runner_recovers_synthetic_cart_velocity(self):
        exp = load_experiment_yaml(ROOT / 'experiments' / 'icp_comparison.yaml')
        frames = self._synthetic_frames()
        spec = dict(name='kiss_test', kind='kiss_icp', mode='merged', deskew='external', params=dict(voxel_size=0.02))
        samples, cloud, _pp = run_kiss_icp(frames, exp, spec, CFG.as_dict()['fusion'])
        vels = [s['v_est'] for s in samples[4:] if s['v_est'] is not None]
        self.assertGreater(len(vels), 4)
        self.assertAlmostEqual(float(np.median(vels)), 0.25, delta=0.015)
        self.assertLess(max(abs(s['yaw_deg']) for s in samples), 1.5)
        self.assertGreater(len(cloud), 100)

    @unittest.skipUnless(_has_module('small_gicp'), 'small_gicp not installed in this Python (expected in Isaac Python)')
    def test_small_gicp_runners_recover_synthetic_cart_velocity(self):
        exp = load_experiment_yaml(ROOT / 'experiments' / 'icp_comparison.yaml')
        frames = self._synthetic_frames()
        for variant in ('gicp_map', 'plane_icp_map', 'vgicp_map', 'gicp_s2s'):
            with self.subTest(variant=variant):
                spec = dict(name=f'sg_{variant}', kind='small_gicp', variant=variant, mode='merged',
                            deskew='external', params=dict(voxel_size=0.02, num_threads=2))
                samples, cloud, _pp = run_small_gicp(frames, exp, spec, CFG.as_dict()['fusion'])
                vels = [s['v_est'] for s in samples[4:] if s['v_est'] is not None]
                self.assertGreater(len(vels), 4)
                self.assertAlmostEqual(float(np.median(vels)), 0.25, delta=0.015)
                self.assertLess(max(abs(s['yaw_deg']) for s in samples), 1.5)
                self.assertGreater(len(cloud), 100)


if __name__ == '__main__':
    unittest.main()
