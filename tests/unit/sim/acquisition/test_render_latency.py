"""sim/acquisition/render_latency.py: render-state time from probe events, and the probe cameras."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from sim.acquisition.render_latency import (configured_latency, latency_from_events, latency_mismatches,
                                            latency_window_check, render_state_time)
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

    def test_period_three_needs_a_change_per_phase(self):
        """20 Hz RGB on a 60 Hz timeline renders every 3rd update (2026-12-19).

        Two changes cannot pin a period-3 latency: each bounds it to [m-k+1, m], two lags differ by at
        most one, so the intersection is empty or holds more than one integer. The probe steps the cart
        once per phase instead (probe_event_updates), which is what makes 20 Hz measurable at all."""
        from portal_core.sensors.image_stream import probe_event_updates

        def run(event_updates, lat, period):
            """Replay one probe camera: frames on every `period`-th update, the cart pose `lat` late."""
            events = [u * DT for u in event_updates]
            stamps = [k * DT for k in range(0, event_updates[-1] + 4 * period + 2, period)]
            state = [sum(1 for e in events if e <= t - lat * DT + 1e-9) for t in stamps]
            changed = [False] + [state[i] != state[i - 1] for i in range(1, len(stamps))]
            return latency_from_events(stamps, changed, events, DT, period)

        # One schedule serves every camera of the pass: 20 Hz RGB (period 3) and 30 Hz thermal
        # (period 2) are measured from the same pose changes, so it must pin both. A gap that walks
        # mod 3 but not mod 2 passed the RGB camera and failed thermal in the live pass of 2026-12-19.
        schedule = probe_event_updates(7, 9, 3)
        self.assertEqual(schedule, [7, 18, 29])
        for period in (1, 2, 3):
            for lat in (0, 1, 2, 3):
                with self.subTest(period=period, latency=lat):
                    self.assertEqual(run(schedule, lat, period), lat)
        # Two changes only: ambiguous at period 3, whatever the hold. Hence the schedule above.
        for hold in (8, 9, 10, 11):
            with self.subTest(hold=hold), self.assertRaises(ValueError):
                run([6, 6 + hold], 2, 3)

    def test_probe_event_updates_keeps_two_changes_below_period_three(self):
        """Periods 1 and 2 must be untouched: thermal's 30 Hz and the every-update path are validated."""
        from portal_core.sensors.image_stream import probe_event_updates
        for period in (1, 2):
            self.assertEqual(probe_event_updates(6, 9, period), [6, 15])

    def test_state_time_and_window(self):
        self.assertAlmostEqual(render_state_time(1.0, 2 * DT), 1.0 - 2 * DT)
        cfg = load_config(environ={}).as_dict()['capture']['render_latency']
        latency_window_check(cfg, 60)
        with self.assertRaises(ValueError):
            latency_window_check(cfg, cfg['step_update'] + cfg['hold_updates'])


class ConfiguredLatency(unittest.TestCase):
    """2026-12-21: every pass applies the configured latency; measure mode checks it and nothing else does."""

    def setUp(self):
        self.rl = load_config(environ={}).as_dict()['capture']['render_latency']

    def measured(self, writer, get_data, multi=(('20', 0), ('30', 0))):
        return dict(writer_updates=writer, get_data_updates=get_data, get_data_error=None,
                    multi_tick={r: dict(updates=u) for r, u in multi})

    def test_applied_values_are_the_configured_updates_in_seconds(self):
        rl = dict(self.rl, writer_updates=1, get_data_updates=2)
        applied = configured_latency(rl, DT)
        self.assertEqual((applied['writer_updates'], applied['get_data_updates']), (1, 2))
        self.assertAlmostEqual(applied['writer_s'], DT)
        self.assertAlmostEqual(applied['get_data_s'], 2 * DT)
        self.assertEqual(applied['mode'], self.rl['mode'])

    def test_a_matching_measurement_has_no_mismatch(self):
        self.assertEqual(latency_mismatches(configured_latency(self.rl, DT), self.measured(0, 2)), [])

    def test_every_differing_path_is_reported(self):
        """The writer path, each multi-tick writer path (configured as the writer path) and get_data."""
        applied = configured_latency(self.rl, DT)
        out = latency_mismatches(applied, self.measured(2, 2, multi=(('20', 2), ('30', 0))))
        self.assertEqual(len(out), 2)
        self.assertIn('writer path measured 2 updates, configured 0', out[0])
        self.assertIn('multi-tick 20 Hz', out[1])
        self.assertEqual(len(latency_mismatches(applied, self.measured(0, 1))), 1)

    def test_an_unpinned_get_data_measurement_is_a_mismatch(self):
        """Measure mode confirms the configuration; a path it could not measure is not confirmed."""
        applied = configured_latency(self.rl, DT)
        out = latency_mismatches(applied, dict(self.measured(0, None), get_data_error='lags not on the grid'))
        self.assertEqual(len(out), 1)
        self.assertIn('nothing consistent', out[0])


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
