"""sim/acquisition/render_latency.py: render-state time from probe events, and the probe cameras."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from sim.acquisition.render_latency import latency_from_events, latency_window_check, render_state_time
from tests.fixtures.usd import load_pxr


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

    def test_state_time_and_window(self):
        self.assertAlmostEqual(render_state_time(1.0, 2 * DT), 1.0 - 2 * DT)
        cfg = load_config(environ={}).as_dict()['capture']['render_latency']
        latency_window_check(cfg, 60)
        with self.assertRaises(ValueError):
            latency_window_check(cfg, cfg['step_update'] + cfg['hold_updates'])


class ProbeCamerasAcrossPasses(unittest.TestCase):
    """Regression 2026-12-15: a live session's second pass re-defined the probe camera over xform ops the RTX wrapper
    had reset on the root layer; the pose was applied twice and the probe saw no cart. Pure USD, no Kit."""

    def setUp(self):
        pxr = load_pxr()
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
