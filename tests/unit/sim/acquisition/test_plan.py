"""sim/acquisition/plan.py: the pass plan, epochs of a live session and the loop that drives one pass."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core import profiling
from portal_core.config import load_config
from sim.acquisition.plan import FLUSH_UPDATES, PassPlan, drive_pass, epoch_origin_ns, epoch_updates, rebase_scan
from tests.fixtures.profile_sessions import install_profiler
from tests.fixtures.repository import CFG


class PassPlanDirection(unittest.TestCase):
    """2026-12-16: the cart may travel along -X (x_start > x_end); speed_mps stays a magnitude."""

    def plan(self, x0, x1, motion='constant'):
        return PassPlan(cart_present=True, speed_mps=0.25, x_start=x0, x_end=x1, warmup_s=1.0, tail_s=0.3,
                        updates_hz=60.0, motion=motion, step_m=0.1)

    def test_reverse_mirrors_forward(self):
        fwd, rev = self.plan(-0.8, 0.8), self.plan(0.8, -0.8)
        self.assertEqual((fwd.direction, rev.direction), (1.0, -1.0))
        self.assertEqual((fwd.velocity_mps, rev.velocity_mps), (0.25, -0.25))
        self.assertAlmostEqual(rev.duration_move, 6.4)
        self.assertEqual((fwd.t_total, fwd.n_updates, fwd.window), (rev.t_total, rev.n_updates, rev.window))
        times = np.linspace(-0.5, rev.t_total + 0.5, 503)
        np.testing.assert_allclose(rev.cart_x_array(times), -fwd.cart_x_array(times), atol=1e-12)
        self.assertEqual((rev.cart_x(0.0), rev.cart_x(rev.t_total)), (0.8, -0.8))
        self.assertTrue(np.all(np.diff(rev.cart_x_array(times)) <= 0))

    def test_reverse_steps_stay_on_grid_and_stop_at_end(self):
        rev = self.plan(0.8, -0.8, motion='steps')
        xs = rev.cart_x_array(np.linspace(0.0, rev.t_total, 2001))
        np.testing.assert_allclose(np.round((0.8 - xs) / 0.1) * 0.1, 0.8 - xs, atol=1e-9)
        self.assertAlmostEqual(float(xs.min()), -0.8)
        self.assertTrue(np.all(np.diff(xs) <= 1e-12))


DT = 1 / 60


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
        tl = TL()

        def update():
            tl.t += plan.dt
        res = drive_pass(plan, tl, update, lambda x: x + 0.05, sim_now=lambda: tl.t,
                         wall_clock=iter(range(10 ** 6)).__next__)
        self.assertAlmostEqual(res.traj[0][1], plan.cart_x(plan.dt) + 0.05)

    def test_the_pose_follows_the_simulation_clock_not_the_timeline(self):
        """Physics time leads timeline time by 2 physics steps after play() (measured 2026-12-21), and RTX
        stamps every sample on physics time. A pose set from the timeline is therefore set for the wrong
        moment; drive_pass must read the clock it is given and never the timeline's own time."""
        plan = self.plan('constant')
        lead = 2 * plan.dt / 8                                     # two 480 Hz physics steps

        class TL:
            t = 0.0
            def play(self): pass
            def stop(self): pass
            def get_current_time(self):
                raise AssertionError('drive_pass read the timeline as a time')
        tl, sim = TL(), [lead]

        def update():
            sim[0] += plan.dt
        xs = []
        run = drive_pass(plan, tl, update, xs.append, sim_now=lambda: sim[0])
        np.testing.assert_allclose(xs, [plan.cart_x(lead + (k + 1) * plan.dt) for k in range(plan.n_updates)],
                                   atol=1e-12)
        self.assertAlmostEqual(run.traj[0][0], lead + plan.dt)


class EpochTests(unittest.TestCase):
    def test_origin_is_next_scan_boundary(self):
        self.assertEqual(epoch_origin_ns(0.0, 100_000_000), 0)
        self.assertEqual(epoch_origin_ns(7.8, 100_000_000), 7_800_000_000)
        self.assertEqual(epoch_origin_ns(7.8166666, 100_000_000), 7_900_000_000)

    def test_pass_after_a_reset_still_reaches_the_end_of_its_window(self):
        plan = PassPlan.from_config(CFG.as_dict()['capture'])
        period_ns = round(1e9 / CFG.sensors.lidar.rotation_hz)
        self.assertEqual(epoch_updates(plan, 0.0, epoch_origin_ns(0.0, period_ns)), plan.n_updates)   # first pass
        # Smoke 2026-12-12: reset at 3.8167 s -> origin 3.9 s; the pass must cover the window measured from 3.9.
        for sim_s in (3.8 + plan.dt, 7.75, 1.234):
            origin = epoch_origin_ns(sim_s, period_ns)
            n = epoch_updates(plan, sim_s, origin)
            end_rel = sim_s + n * plan.dt - origin * 1e-9               # pass-relative time after the last update
            self.assertGreaterEqual(end_rel, plan.n_updates * plan.dt - 1e-9, sim_s)
            self.assertLess(end_rel, plan.n_updates * plan.dt + plan.dt, sim_s)

    def test_rebase_keeps_raw_device_times(self):
        sc = dict(ts_ns=7_900_000_000, frame_start_ns=7_900_000_000, frame_end_ns=8_000_000_000, delivered_sim_s=8.05)
        rebase_scan(sc, 7_800_000_000)
        self.assertEqual((sc['ts_ns'], sc['raw_ts_ns'], sc['frame_end_ns']), (100_000_000, 7_900_000_000, 200_000_000))
        self.assertAlmostEqual(sc['delivered_sim_s'], 0.25)


class FakePublisher:
    def __init__(self, events):
        self.events, self.dropped, self.closed = events, 2, False
        events.append('open')

    def close(self):
        self.closed = True; self.events.append('close')


class FakeTimeline:
    """play()/stop() only: drive_pass never reads the timeline as a time. `t` is the fake simulation clock."""

    def __init__(self, dt):
        self.dt, self.t, self.playing, self.events = dt, 0.0, False, []

    def play(self):
        self.playing = True; self.events.append('play')

    def stop(self):
        self.playing = False; self.events.append('stop')

    def sim_now(self):
        return self.t


class DrivePassResources(unittest.TestCase):
    """Timeline and live publisher are released when an update, the wait or the setup raises."""

    def setUp(self):
        self.plan = PassPlan.from_config(load_config(environ={}).as_dict()['capture'])
        self.tl = FakeTimeline(self.plan.dt)
        self.carts = []

    def update_failing_at(self, k):
        calls = []

        def update():
            calls.append(1)
            if len(calls) == k:
                raise RuntimeError('update failed')
            self.tl.t += self.tl.dt
        return update

    def live(self):
        box = {}

        def open_live():
            box['pub'] = FakePublisher(self.tl.events)
            return box['pub']
        return box, open_live

    def test_normal_pass(self):
        box, open_live = self.live()
        clock = iter([10.0, 12.5]).__next__
        run = drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, sim_now=self.tl.sim_now,
                         open_live=open_live, prepare_live=lambda pub: self.tl.events.append('wait'), wall_clock=clock)
        self.assertEqual(self.tl.events, ['open', 'wait', 'play', 'stop', 'close'])
        self.assertEqual((run.updates, run.live_dropped, run.wall_s), (self.plan.n_updates, 2, 2.5))
        self.assertEqual(len(run.traj), self.plan.n_updates)
        self.assertEqual(self.carts[0], self.plan.cart_x(self.plan.dt))
        self.assertEqual([x for _, x in run.traj], self.carts)
        self.assertAlmostEqual(self.tl.t, (self.plan.n_updates + FLUSH_UPDATES) * self.plan.dt)

    def test_update_error_stops_timeline_and_closes_live_channel(self):
        for k in (1, 50, self.plan.n_updates + 2):                 # first update, mid-pass, during the flush
            self.tl = FakeTimeline(self.plan.dt)
            box, open_live = self.live()
            with self.assertRaisesRegex(RuntimeError, 'update failed'):
                drive_pass(self.plan, self.tl, self.update_failing_at(k), self.carts.append, sim_now=self.tl.sim_now,
                           open_live=open_live)
            self.assertFalse(self.tl.playing)
            self.assertEqual(self.tl.events[-2:], ['stop', 'close'])
            self.assertTrue(box['pub'].closed)

    def test_wait_error_closes_live_channel_without_playing(self):
        box, open_live = self.live()

        def prepare(pub):
            raise TimeoutError('no subscriber')
        with self.assertRaises(TimeoutError):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, sim_now=self.tl.sim_now,
                       open_live=open_live, prepare_live=prepare)
        self.assertEqual(self.tl.events, ['open', 'close'])

    def test_stop_error_still_closes_live_channel(self):
        box, open_live = self.live()

        def stop():
            raise RuntimeError('stop failed')
        self.tl.stop = stop
        with self.assertRaisesRegex(RuntimeError, 'stop failed'):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, sim_now=self.tl.sim_now,
                       open_live=open_live)
        self.assertTrue(box['pub'].closed)

    def test_before_close_runs_after_stop_and_before_the_live_channel_closes(self):
        """RGB drains while the channel is open, also when an update fails."""
        for k in (0, 50):
            self.tl = FakeTimeline(self.plan.dt)
            box, open_live = self.live()
            flush = lambda: self.tl.events.append('rgb_stop')  # noqa: E731
            if k:
                with self.assertRaisesRegex(RuntimeError, 'update failed'):
                    drive_pass(self.plan, self.tl, self.update_failing_at(k), self.carts.append,
                               sim_now=self.tl.sim_now, open_live=open_live, before_close=flush)
            else:
                drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, sim_now=self.tl.sim_now,
                           open_live=open_live, before_close=flush)
            self.assertEqual(self.tl.events[-3:], ['stop', 'rgb_stop', 'close'])

    def test_before_close_error_still_closes_live_channel(self):
        box, open_live = self.live()

        def flush():
            raise OSError('disk full')
        with self.assertRaisesRegex(OSError, 'disk full'):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, sim_now=self.tl.sim_now,
                       open_live=open_live, before_close=flush)
        self.assertTrue(box['pub'].closed)

    def test_rgb_acquisition_only_with_an_rgb_instrument(self):
        from sim.acquisition.plan import rgb_acquisition_enabled
        cfg = load_config(environ={}).as_dict()
        self.assertTrue(rgb_acquisition_enabled(cfg['capture'], cfg['sensors']))
        no_rgb = dict(cfg['sensors'], instances=[i for i in cfg['sensors']['instances'] if i['type'] != 'rgb'])
        self.assertFalse(rgb_acquisition_enabled(cfg['capture'], no_rgb))
        self.assertFalse(rgb_acquisition_enabled(dict(cfg['capture'], rgb_enabled=False), cfg['sensors']))


class DrivePassProfiling(unittest.TestCase):
    """drive_pass reports one profiler step per update and is unchanged when profiling is off."""

    def test_drive_pass_records_one_step_per_update(self):
        from sim.acquisition.plan import FLUSH_UPDATES, PassPlan, drive_pass

        class Timeline:
            def __init__(self):
                self.t = 0.0

            def play(self):
                pass

            def stop(self):
                pass

        plan = PassPlan(cart_present=True, speed_mps=0.25, x_start=0.8, x_end=-0.8, warmup_s=0.1, tail_s=0.0,
                        updates_hz=60.0)
        tl = Timeline()

        def update():
            tl.t += plan.dt
            with profiling.get().span('app_update', cat='sim'):
                pass
        p = install_profiler(self)
        run = drive_pass(plan, tl, update, lambda x: None, sim_now=lambda: tl.t)
        steps = [e for e in p.drain() if e[0] == 'X' and e[1] == 'step']
        self.assertEqual(len(steps), plan.n_updates + FLUSH_UPDATES)
        self.assertEqual(sum(1 for e in steps if (e[6] or {}).get('flush')), FLUSH_UPDATES)
        self.assertAlmostEqual(steps[0][6]['sim_t'], plan.dt)
        self.assertEqual([t for t, _ in run.traj], [e[6]['sim_t'] for e in steps[:plan.n_updates]])

    def test_drive_pass_unchanged_when_disabled(self):
        from sim.acquisition.plan import PassPlan, drive_pass

        class Timeline:
            t = 0.0

            def play(self):
                pass

            def stop(self):
                pass
        plan = PassPlan(cart_present=True, speed_mps=0.25, x_start=-0.8, x_end=0.8, warmup_s=0.1, tail_s=0.0,
                        updates_hz=60.0)
        tl = Timeline()
        xs = []
        run = drive_pass(plan, tl, lambda: setattr(tl, 't', tl.t + plan.dt), xs.append, sim_now=lambda: tl.t)
        self.assertIs(profiling.get(), profiling.NULL)
        self.assertEqual(len(run.traj), plan.n_updates)
        import numpy as np
        np.testing.assert_allclose(xs, [plan.cart_x((k + 1) * plan.dt) for k in range(plan.n_updates)], atol=1e-9)
