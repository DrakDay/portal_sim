"""portal_core/profiling/live_stats.py: rolling statistics for the performance page."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from portal_core import profiling
from portal_core.config.schema.runtime import ProfilingConfig
from portal_core.profiling import live_stats as pl
from tests.fixtures.profile_sessions import synthetic_session
from tests.fixtures.repository import CFG


class StepStack(unittest.TestCase):
    def test_render_is_app_update_minus_nested_callbacks(self):
        s = pl.step_stack(100.0, {'pose': 1.0, 'app_update': 80.0, 'lidar.callback': 10.0, 'thermal.callback': 15.0,
                                  'capture_check': 4.0, 'presentation.grab': 2.0})
        self.assertEqual(set(s), set(pl.STACK_KEYS))
        self.assertEqual((s['render'], s['lidar.callback'], s['thermal.callback'], s['rgb.callback']), (55.0, 10.0, 15.0, 0.0))
        self.assertAlmostEqual(s['other'], 13.0)
        self.assertAlmostEqual(sum(s.values()), 100.0)


MS = 1_000_000


PANEL = CFG.viewer.profile_panel


def X(name, t_ms, dur_ms, tid=1, cat='sim', **args):
    return ('X', name, cat, int(t_ms * MS), int(dur_ms * MS), tid, args or None)


def step(stats, t_ms, parts, dur_ms, sim_t, tid=1):
    """Children first (they end first, as recorded), then the step span itself."""
    for name, (t0, d) in parts.items():
        stats(X(name, t_ms + t0, d, tid=tid))
    stats(X('step', t_ms, dur_ms, tid=tid, sim_t=sim_t))


class Rolling(unittest.TestCase):
    def make(self, window_s=1.0):
        clock = [0]
        return pl.LiveStats(window_s, max_series_points=3, clock_ns=lambda: clock[0]), clock

    def test_window_breakdown_rtf_and_series(self):
        st, clock = self.make()
        for k in range(5):                                   # 5 updates of 100 ms, 1/60 sim s each
            step(st, k * 100, {'pose': (0, 1), 'app_update': (1, 80), 'lidar.callback': (5, 10)}, 100, (k + 1) / 60)
        st(X('lidar.returns', 50, 30, tid=2))                # worker: in spans, never in a step
        st(('C', 'scan.publish_to_gateway', 'latency', 60 * MS, 0, 3, {'ms': 4.0}))
        st(('C', 'gpu0', 'gpu', 70 * MS, 0, 4, {'memory_used_mib': 5000.0, 'util_pct': 50.0}))
        st(X('step', 480, 5, flush=True))                    # flush update: not part of the chart
        clock[0] = 500 * MS
        snap = st.snapshot()
        json.dumps(snap)
        s = snap['steps']
        self.assertEqual(s['count'], 5)
        self.assertEqual(s['ms']['p50'], 100.0)
        self.assertEqual(s['stack_mean_ms']['render'], 70.0)
        self.assertEqual(s['stack_mean_ms']['lidar.callback'], 10.0)
        self.assertAlmostEqual(s['stack_mean_ms']['other'], 19.0)
        self.assertAlmostEqual(s['rtf'], (4 / 60) / 0.4, places=3)
        self.assertEqual(len(s['series']['ms']), 3)          # max_series_points: newest kept
        self.assertEqual(s['series']['age_s'], [0.2, 0.1, 0.0])
        self.assertEqual(set(s['series']['stack']), set(pl.STACK_KEYS))
        self.assertEqual(snap['spans']['lidar.returns']['count'], 1)
        self.assertNotIn('step', snap['spans'])
        self.assertEqual(snap['latency']['scan.publish_to_gateway']['p95'], 4.0)
        self.assertEqual(snap['counters']['gpu0']['last'], {'memory_used_mib': 5000.0, 'util_pct': 50.0})
        self.assertEqual(snap['counters']['gpu0']['series']['memory_used_mib'], [5000.0])
        self.assertEqual(s['slowest']['parts']['app_update'], 80.0)

    def test_speed_is_of_the_phase_running_now(self):
        st, clock = self.make(window_s=10.0)
        for k in range(3):                                   # the pass: 100 ms per 1/60 s
            step(st, k * 100, {'app_update': (1, 80)}, 100, (k + 1) / 60)
        for k in range(3):                                   # then the robot, on its own clock: 200 ms per 1/60 s
            st(X('app_update', 1000 + k * 200 + 1, 150))
            st(X('step', 1000 + k * 200, 200, phase='mission', sim_t=40 + (k + 1) / 60))
        clock[0] = 1600 * MS
        s = st.snapshot()['steps']
        self.assertEqual((s['count'], s['phase']), (6, 'mission'))
        self.assertAlmostEqual(s['rtf'], (2 / 60) / 0.4, places=3)
        self.assertEqual(s['series']['phase'], ['mission'] * 3)   # max_series_points 3: the newest three

    def test_old_events_leave_the_window(self):
        st, clock = self.make(window_s=1.0)
        step(st, 0, {'app_update': (0, 10)}, 20, 0.1)
        st(X('lidar.returns', 0, 5, tid=2))
        clock[0] = 2_000 * MS
        snap = st.snapshot()
        self.assertIsNone(snap['steps'])
        self.assertEqual(snap['spans'], {})

    def test_listener_is_fed_by_the_profiler_and_errors_are_contained(self):
        p = profiling.Profiler('sim', capacity=100)
        st = pl.LiveStats(5.0, max_series_points=10, clock_ns=p.clock_ns)
        p.add_listener(st)
        p.add_listener(lambda ev: 1 / 0)
        with p.span('step', cat='sim', sim_t=0.1):
            with p.span('app_update', cat='sim'):
                pass
        self.assertEqual(p.listener_errors, 2)                # one per recorded event; nothing raised
        self.assertEqual(st.snapshot()['steps']['count'], 1)

    def test_throttled_snapshot(self):
        st, _ = self.make()
        t = [0.0]
        th = pl.ThrottledSnapshot(st, 1.0, clock=lambda: t[0])
        self.assertIsNotNone(th.maybe())
        t[0] = 0.5
        self.assertIsNone(th.maybe())
        t[0] = 1.0
        self.assertIsNotNone(th.maybe())

    def test_attach_once_per_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = profiling.ProfileSession('gateway', Path(tmp), ProfilingConfig(enabled=True, gpu_sample_hz=0,
                                                                               process_sample_hz=0),
                                         session='a', start_threads=False)
            live = pl.attach(s, PANEL)
            self.assertIs(pl.attach(s, PANEL), live)
            self.assertEqual(s.prof.listeners, [live])
            self.assertIsNone(pl.attach(None, PANEL))
            s.close()


class LatencySegments(unittest.TestCase):
    """端到端延迟（分段）, user 2026-12-16: one row per data path; per-message segments, estimated for old recordings."""

    @staticmethod
    def st(p50, p95, n=10):
        return dict(count=n, p50=p50, p95=p95, max=p95 + 1)

    def test_segment_samples_of_one_frame_and_one_scan(self):
        f = pl.segment_samples('rgb', dict(start=10.0, published=10.008, received=10.010, queued=10.012), 10.015)
        self.assertEqual({k: round(v, 6) for k, v in f.items()},
                         dict(sim=8.0, transport=2.0, gateway=2.0, push=3.0, total=15.0))
        s = pl.segment_samples('fusion', dict(start=5.0, published=5.0, received=5.010, queued=5.060), 5.061)
        self.assertNotIn('sim', s)                                      # scans start at their publish time
        self.assertAlmostEqual(s['gateway'], 50.0)
        self.assertAlmostEqual(sum(v for k, v in s.items() if k != 'total'), s['total'])
        self.assertEqual(pl.segment_samples('status', dict(start=1.0, published=1.0, received=None, queued=None), 1.5),
                         dict(total=500.0))

    def test_measured_rows(self):
        lat = {'seg.rgb.total': self.st(14.6, 34.5, 462), 'seg.rgb.sim': self.st(8.5, 20.0), 'seg.rgb.transport': self.st(1.5, 8.0),
               'seg.rgb.gateway': self.st(1.0, 3.0), 'seg.rgb.push': self.st(3.5, 9.0),
               'frame.rgb.render_to_sse': self.st(99, 99)}               # cumulative names are ignored when measured
        rows = pl.latency_segments(lat)
        self.assertEqual([r['path'] for r in rows], ['rgb'])
        r = rows[0]
        self.assertFalse(r['estimated'])
        self.assertEqual((r['count'], r['total']['p50'], r['total']['p95']), (462, 14.6, 34.5))
        self.assertEqual([s['key'] for s in r['segments']], list(pl.SEGMENT_KEYS))

    def test_estimated_rows_from_cumulative_delays(self):
        lat = {'frame.presentation.publish_to_gateway': self.st(1.5, 13.9), 'frame.presentation.render_to_gateway': self.st(17.0, 31.3),
               'frame.presentation.render_to_sse': self.st(18.6, 33.0, 83),
               'scan.publish_to_gateway': self.st(10.0, 24.1), 'scan.publish_to_fusion_result': self.st(55.4, 86.2),
               'fusion.scan_publish_to_sse': self.st(56.1, 87.8, 134), 'status.publish_to_gateway': self.st(2.0, 8.4),
               'status.publish_to_sse': self.st(2.5, 8.9)}
        rows = {r['path']: r for r in pl.latency_segments(lat)}
        self.assertEqual(set(rows), {'presentation', 'fusion', 'status'})          # paths without data are left out
        self.assertTrue(all(r['estimated'] for r in rows.values()))
        p = {s['key']: s['p50'] for s in rows['presentation']['segments']}
        self.assertEqual(p, dict(sim=15.5, transport=1.5, push=1.6))
        f = {s['key']: s['p50'] for s in rows['fusion']['segments']}
        self.assertEqual(f, dict(transport=10.0, gateway=45.4, push=0.7))
        self.assertEqual(rows['fusion']['count'], 134)

    def test_history_detail_and_live_payload_carry_segments(self):
        from portal_core.profiling import analysis as pa
        with tempfile.TemporaryDirectory() as tmp:
            d = pa.pass_detail(pa.load_session(synthetic_session(Path(tmp))), 'pass_0001')
            self.assertEqual(d['segments'], [])                              # the fixture has only scan->gateway
        self.assertEqual(set(PANEL.segment_colors), set(pl.SEGMENT_KEYS))
