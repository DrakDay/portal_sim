"""Render-state time (option B, 2026-12-14): latency from probe events, steps motion profile, regression analysis."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from evaluation import render_latency as rl  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from sim.acquisition.plan import PassPlan, drive_pass  # noqa: E402
from sim.acquisition.render_latency import latency_from_events, latency_window_check, render_state_time  # noqa: E402

DT = 1 / 60


class LatencyFromEvents(unittest.TestCase):
    def frames(self, latency, events, n=40):
        stamps = [k * DT for k in range(n)]
        state = [sum(1 for e in events if e <= t - latency * DT + 1e-9) for t in stamps]
        changed = [False] + [state[i] != state[i - 1] for i in range(1, n)]
        return stamps, changed

    def test_recovers_integer_latency(self):
        events = [6 * DT, 14 * DT]
        for lat in (0, 1, 2, 3):
            self.assertEqual(latency_from_events(*self.frames(lat, events), events, DT), lat)

    def test_missing_change_raises(self):
        events = [6 * DT, 14 * DT]
        stamps, changed = self.frames(2, events)
        changed[16] = False
        with self.assertRaises(ValueError):
            latency_from_events(stamps, changed, events, DT)

    def test_on_off_disagree_raises(self):
        events = [6 * DT, 14 * DT]
        stamps, changed = self.frames(2, events)
        changed[16], changed[17] = False, True
        with self.assertRaises(ValueError):
            latency_from_events(stamps, changed, events, DT)

    def test_multi_tick_period(self):
        # frames every 2 updates; the on/off changes at different update phases pin the latency down
        events = [6 * DT, 15 * DT]
        for lat in (1, 2, 3):
            stamps = [k * DT for k in range(0, 40, 2)]
            state = [sum(1 for e in events if e <= t - lat * DT + 1e-9) for t in stamps]
            changed = [False] + [state[i] != state[i - 1] for i in range(1, len(stamps))]
            self.assertEqual(latency_from_events(stamps, changed, events, DT, period=2), lat)
        same_phase = [6 * DT, 14 * DT]
        stamps = [k * DT for k in range(0, 40, 2)]
        state = [sum(1 for e in same_phase if e <= t - 2 * DT + 1e-9) for t in stamps]
        changed = [False] + [state[i] != state[i - 1] for i in range(1, len(stamps))]
        with self.assertRaises(ValueError):                     # one phase only: latency not unique
            latency_from_events(stamps, changed, same_phase, DT, period=2)

    def test_mask_changes(self):
        a = np.zeros((10, 10), bool); a[2:6, 2:6] = True
        b = a.copy(); b[2, 2] = False                           # one edge pixel: noise
        c = np.roll(a, 2, axis=1)
        self.assertEqual(list(rl.mask_changes([a, b, c], 0.1)), [False, False, True])

    def test_state_time_and_window(self):
        self.assertAlmostEqual(render_state_time(1.0, 2 * DT), 1.0 - 2 * DT)
        cfg = load_config(environ={}).as_dict()['capture']['render_latency']
        latency_window_check(cfg, 60)
        with self.assertRaises(ValueError):
            latency_window_check(cfg, cfg['step_update'] + cfg['hold_updates'])


class StepsMotion(unittest.TestCase):
    def plan(self, profile):
        cap = load_config(environ={}, overrides={'capture': {'pass': {'motion': {'profile': profile}}}}).as_dict()['capture']
        return PassPlan.from_config(cap)

    def test_steps_profile_is_piecewise_constant_on_constant_path(self):
        c, s = self.plan('constant'), self.plan('steps')
        t = np.arange(0, s.t_total, DT)
        xs, xc = s.cart_x_array(t), c.cart_x_array(t)
        self.assertTrue(np.all(s.direction * np.diff(xs) >= -1e-12))      # monotone along the travel direction
        moved = np.abs(np.round((xs - s.x_start) / s.step_m) * s.step_m - (xs - s.x_start))
        end = np.isclose(xs, s.x_end)
        self.assertTrue(np.all((moved < 1e-9) | end))
        self.assertTrue(np.all(np.abs(xs - s.x_start) <= np.abs(xc - c.x_start) + 1e-9))
        self.assertAlmostEqual(float(xs[-1]), s.x_end)

    def test_drive_pass_records_the_pose_actually_set(self):
        plan = self.plan('constant')

        class TL:
            t = 0.0
            def play(self): pass
            def stop(self): pass
            def get_current_time(self): return self.t
        tl = TL()

        def update():
            tl.t += plan.dt
        res = drive_pass(plan, tl, update, lambda x: x + 0.05, clock=iter(range(10 ** 6)).__next__)
        self.assertAlmostEqual(res.traj[0][1], plan.cart_x(plan.dt) + 0.05)


class CaptureOverrides(unittest.TestCase):
    def test_cli_switches_and_live_namespace(self):
        import argparse
        from portal_core.simulator_cli import config_overrides
        from sim.capture import parse_args
        o = config_overrides(parse_args(['--motion', 'steps', '--render-latency', 'off', '--rgb', 'off']))
        self.assertEqual(o['capture'], {'rgb_enabled': False, 'render_latency': {'enabled': False},
                                        'pass': {'motion': {'profile': 'steps'}}})
        d = config_overrides(parse_args(['--defect', 'hot_bearing:1:left:40']))
        self.assertEqual(d['capture']['pass']['defects'], [dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)])
        live = argparse.Namespace(empty=True, gpu_device=None, output_root=None, lidar_bodies=None)   # sim/live.py
        self.assertEqual(config_overrides(live), {'capture': {'pass': {'cart_present': False}}})


class RegressionAnalysis(unittest.TestCase):
    def setUp(self):
        k = np.arange(120)
        t = k * DT
        x = (k // 7) * 0.1                      # jumps every 7 updates: all phases against a 6-update frame cadence
        self.traj = np.stack([t, x], 1)
        self.jumps = rl.step_jumps(self.traj)

    def test_image_offsets(self):
        lags = np.arange(-0.05, 0.15 + 1e-9, 0.001)
        stamps = np.arange(0, 2, 6 * DT)
        for true_lag, stamp_fix in ((2 * DT, 0.0), (2 * DT, 2 * DT)):
            shown = rl.pose_at(self.traj, stamps - true_lag)       # what the renderer showed at each stamp
            t_rec = stamps - stamp_fix                               # recorded stamp (render-state time when fixed)
            changed = np.r_[False, np.abs(np.diff(shown)) > 1e-9]
            f = rl.feasible(lags, rl.image_offset_violations(t_rec, changed, self.jumps, lags))
            self.assertEqual(f['best_score'], 0)
            self.assertEqual(rl.verdict(f, 0.008, True), stamp_fix > 0)

    def test_lidar_offsets(self):
        rng = np.random.default_rng(0)
        cells = (rng.integers(0, 60, (300, 3)) + 0.5) * 0.004        # a surface-like set of 300 voxel cells
        body = cells[rng.integers(0, 300, 3000)]
        t = rng.uniform(0.3, 1.9, 3000)
        lags = np.arange(-0.05, 0.15 + 1e-9, 0.002)
        for stamp_fix in (0.0, 2 * DT):
            P = body + np.c_[rl.pose_at(self.traj, t - 2 * DT), np.zeros((3000, 2))]
            f = rl.feasible(lags, rl.lidar_offset_voxels(P, t - stamp_fix, self.traj, lags, 0.004))
            self.assertEqual(rl.verdict(f, 0.008, True), stamp_fix > 0)

    def test_static_pass(self):
        frames = [np.full((8, 8, 3), 100, np.uint8)] * 5
        self.assertFalse(rl.image_changes(frames, 5.0)[1:].any())
        self.assertTrue(rl.verdict(dict(offset_independent=True), 0.008, False))


class ProbeCamerasAcrossPasses(unittest.TestCase):
    """Regression 2026-12-15: a live session's second pass re-defined the probe camera over xform ops the RTX wrapper
    had reset on the root layer; the pose was applied twice and the probe saw no cart. Pure USD, no Kit."""

    def setUp(self):
        from tests.test_scene_layer import _load_pxr
        pxr = _load_pxr()
        if pxr is None:
            self.skipTest('pxr not available')
        from pxr import Gf, Usd, UsdGeom
        self.Gf, self.Usd, self.UsdGeom = Gf, Usd, UsdGeom
        self.stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(self.stage, '/World')
        self.src = UsdGeom.Camera.Define(self.stage, '/World/src')
        self.m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 30)).SetTranslateOnly(Gf.Vec3d(3.0, -2.0, 1.5))
        self.paths = {0.0: '/World/RenderLatencyProbe', 30.0: '/World/RenderLatencyProbe_tick30'}

    def wrapper_reset(self, r, path):
        """What isaacsim XformPrim.reset_xform_op_properties authors, on whatever edit target is current."""
        prim = self.stage.GetPrimAtPath(path)
        world = self.UsdGeom.Xformable(prim).GetLocalTransformation(self.Usd.TimeCode.Default())
        prim.RemoveProperty('xformOp:transform')
        x = self.UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        x.AddTranslateOp(self.UsdGeom.XformOp.PrecisionDouble).Set(world.ExtractTranslation())
        x.AddOrientOp(self.UsdGeom.XformOp.PrecisionDouble).Set(world.ExtractRotationQuat())
        x.AddScaleOp(self.UsdGeom.XformOp.PrecisionDouble).Set(self.Gf.Vec3d(1, 1, 1))

    def test_repeated_passes_leave_nothing_and_keep_the_pose(self):
        from sim.acquisition.render_latency import place_probe_cameras, remove_probe_cameras
        for _ in range(3):
            place_probe_cameras(self.stage, self.paths, self.m, self.src, 320, 240, self.wrapper_reset)
            for path in self.paths.values():
                got = self.UsdGeom.Xformable(self.stage.GetPrimAtPath(path)).GetLocalTransformation(self.Usd.TimeCode.Default())
                self.assertTrue(self.Gf.IsClose(got.ExtractTranslation(), self.m.ExtractTranslation(), 1e-9))
            remove_probe_cameras(self.stage, self.paths.values())
            for path in self.paths.values():
                self.assertFalse(self.stage.GetPrimAtPath(path).IsValid())
            self.assertEqual(self.stage.GetRootLayer().GetPrimAtPath('/World/RenderLatencyProbe'), None)

    def test_stale_root_layer_opinions_fail_loudly(self):
        from sim.acquisition.render_latency import place_probe_cameras
        self.stage.OverridePrim('/World/RenderLatencyProbe')     # an earlier probe's ops left on the root layer
        with self.assertRaisesRegex(RuntimeError, 'already on the stage'):
            place_probe_cameras(self.stage, self.paths, self.m, self.src, 320, 240, self.wrapper_reset)

    def test_off_pose_camera_is_rejected_and_removed(self):
        from sim.acquisition.render_latency import place_probe_cameras

        def shift(r, path):
            prim = self.stage.GetPrimAtPath(path)
            self.UsdGeom.Xformable(prim).AddTranslateOp(opSuffix='extra').Set(self.Gf.Vec3d(1, 0, 0))
        with self.assertRaisesRegex(RuntimeError, 'not at its placed pose'):
            place_probe_cameras(self.stage, self.paths, self.m, self.src, 320, 240, shift)
        for path in self.paths.values():
            self.assertFalse(self.stage.GetPrimAtPath(path).IsValid())


if __name__ == '__main__':
    unittest.main()
