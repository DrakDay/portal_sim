"""性能 page backend (F1 / F3, 2026-12-16): rolling statistics, gateway 'profile' events, 性能记录 launch option.
Deterministic: fake clocks, no timing assertions, no Isaac."""
from __future__ import annotations

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tests'))

from portal_core.profiling import live_stats as pl  # noqa: E402
from portal_core import profiling  # noqa: E402
from portal_core.config import ConfigError, load_config  # noqa: E402
from portal_core.config.schema.runtime import ProfilingConfig  # noqa: E402

CFG = load_config(environ={})
PANEL = CFG.viewer.profile_panel
MS = 1_000_000


def X(name, t_ms, dur_ms, tid=1, cat='sim', **args):
    return ('X', name, cat, int(t_ms * MS), int(dur_ms * MS), tid, args or None)


def step(stats, t_ms, parts, dur_ms, sim_t, tid=1):
    """Children first (they end first, as recorded), then the step span itself."""
    for name, (t0, d) in parts.items():
        stats(X(name, t_ms + t0, d, tid=tid))
    stats(X('step', t_ms, dur_ms, tid=tid, sim_t=sim_t))


class StepStack(unittest.TestCase):
    def test_render_is_app_update_minus_nested_callbacks(self):
        s = pl.step_stack(100.0, {'pose': 1.0, 'app_update': 80.0, 'lidar.callback': 10.0, 'thermal.callback': 15.0,
                                  'capture_check': 4.0, 'presentation.grab': 2.0})
        self.assertEqual(set(s), set(pl.STACK_KEYS))
        self.assertEqual((s['render'], s['lidar.callback'], s['thermal.callback'], s['rgb.callback']), (55.0, 10.0, 15.0, 0.0))
        self.assertAlmostEqual(s['other'], 13.0)
        self.assertAlmostEqual(sum(s.values()), 100.0)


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
        from test_profiling import synthetic_session
        with tempfile.TemporaryDirectory() as tmp:
            d = pa.pass_detail(pa.load_session(synthetic_session(Path(tmp))), 'pass_0001')
            self.assertEqual(d['segments'], [])                              # the fixture has only scan->gateway
        self.assertEqual(set(PANEL.segment_colors), set(pl.SEGMENT_KEYS))


class PanelConfig(unittest.TestCase):
    def test_stack_colours_must_name_every_part(self):
        self.assertEqual(set(PANEL.stack_colors), set(pl.STACK_KEYS))
        with self.assertRaisesRegex(ConfigError, 'viewer.profile_panel.stack_colors'):
            load_config(environ={}, overrides={'viewer': {'profile_panel': {'stack_colors': {'gpu_wait': '#000000'}}}})


class GatewayProfileEvents(unittest.TestCase):
    def gateway(self):
        from backend.app import Gateway
        from test_live_viewer import PRESETS, instruments
        return Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())

    def test_status_profile_block_is_relayed_not_forwarded(self):
        g = self.gateway()
        client = g.hub.connect()
        block = dict(window_s=5.0, steps=None, spans={}, latency={}, counters={}, process='sim', session='s1')
        g.on_message(dict(type='status', status=dict(state='running', profile=block), received_wall=time.time(),
                          published_wall=time.time()))
        status = next(p for e, p in iter(lambda: client.get(0), None) if e == 'status')
        self.assertNotIn('profile', status)
        payload = g.profile_payload()
        self.assertFalse(payload['recording'])                # this gateway does not profile; the simulator does
        self.assertIsNone(payload['gateway'])
        self.assertEqual(payload['sim']['session'], 's1')
        self.assertIn('received_age_s', payload['sim'])
        self.assertTrue(g.maybe_publish_profile(now=100.0))
        self.assertFalse(g.maybe_publish_profile(now=100.2))  # publish_hz
        events = [e for e, _ in iter(lambda: client.get(0), None)]
        self.assertEqual(events.count('profile'), 1)

    def test_nothing_published_without_profiling(self):
        g = self.gateway()
        self.assertIsNone(g.profile_payload())
        self.assertFalse(g.maybe_publish_profile())

    def test_stale_simulator_snapshot_is_dropped(self):
        g = self.gateway()
        g.sim_profile = (dict(process='sim'), 0.0)
        self.assertIsNone(g.profile_payload(now=PANEL.window_s + PANEL.stale_after_s + 1.0))

    def test_gateway_session_statistics(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = dict(PORTAL_SIM_PROFILING_ENABLED='1', PORTAL_SIM_PROFILING_SESSION='gw',
                       PORTAL_SIM_PROFILING_GPU_SAMPLE_HZ='0', PORTAL_SIM_PROFILING_PROCESS_SAMPLE_HZ='0',
                       PORTAL_SIM_PROFILING_OUTPUT_DIR=tmp)
            s = profiling.start_from_config('gateway', load_config(environ=env))
            try:
                g = self.gateway()
                pl.attach(s, PANEL)                           # backend/__main__.py attaches when the session starts
                profiling.get().latency('scan.publish_to_gateway', 3.0)
                payload = g.profile_payload()
                self.assertTrue(payload['recording'])
                self.assertEqual(payload['session'], 'gw')
                self.assertEqual(payload['gateway']['latency']['scan.publish_to_gateway']['count'], 1)
                self.assertEqual(payload['gateway']['segments'], [])          # no complete path in the window yet
                self.assertEqual(g.sim_status(), dict(enabled=False))      # no launcher in this gateway
            finally:
                s.close()


class LaunchOption(unittest.TestCase):
    def test_profile_option(self):
        from portal_core.simulator_cli import config_overrides, launch_schema, validate_launch_options
        from sim.capture import parse_args

        def loader(**kw):
            return load_config(environ={}, **kw)
        self.assertFalse(launch_schema(CFG)['profile']['default'])
        on = load_config(environ={}, overrides={'runtime': {'profiling': {'enabled': True}}})
        self.assertTrue(launch_schema(on)['profile']['default'])
        flags, norm = validate_launch_options(dict(profile=True), loader)
        self.assertEqual((flags, norm['profile']), (['--profile'], True))
        self.assertEqual(validate_launch_options(dict(profile=False), loader)[0], [])
        with self.assertRaises(ValueError):
            validate_launch_options(dict(profile='yes'), loader)
        self.assertEqual(config_overrides(parse_args(flags))['runtime'], {'profiling': {'enabled': True}})

    def test_launcher_environment_and_exit_hook(self):
        from test_sim_launcher import FakeProc, LauncherTests
        helper = LauncherTests('test_stop_sends_shutdown_first')
        proc = FakeProc([])
        seen, exited = [], []
        ln = helper.make(proc, env_for=lambda norm: (seen.append(norm), dict(A='1'))[1], on_exit=lambda: exited.append(1))
        try:
            ln.start(dict(profile=True))
            self.assertEqual(seen[0]['profile'], True)
            self.assertEqual(helper.calls[0][1]['env'], dict(A='1'))
            self.assertIn('--profile', helper.calls[0][0])
            proc.exit(0)
            for _ in range(200):
                if exited:
                    break
                time.sleep(0.01)
            self.assertEqual(exited, [1])
        finally:
            helper.doCleanups()


class ViewerPerfLogic(unittest.TestCase):
    """viewer/perf_logic.js under Node (optional dependency: skipped without node)."""

    def run_js(self, body: str):
        from test_fusion_view import run_node
        script = ("const P = require(process.argv[1]);\n" + body)
        return run_node(script, str(ROOT / 'frontend' / 'logic' / 'perf_logic.js'))

    def test_layout_and_classification(self):
        out = self.run_js(r"""
const keys = ['render', 'pose', 'other'];
const series = { age_s: [1.0, 0.1, 9.0], ms: [100, 50, 10], sim_t: [0.1, 0.2, 0.0],
                 stack: { render: [80, 40, 10], pose: [10, 0, 0], other: [10, 10, 0] } };
const bars = P.stackBars(series, keys, { windowS: 5, width: 500, height: 100, yMax: 200 });
console.log(JSON.stringify({
  bars, hit: P.hitBar(bars, 395), miss: P.hitBar(bars, 10),
  nice: [P.niceCeil(0), P.niceCeil(87), P.niceCeil(250), P.niceCeil(260), P.niceCeil(1.2)],
  lv: [P.level(300, 250), P.level(100, 250), P.level(null, 250), P.level(5, 0)],
  fresh: [P.freshness(null, 0, 3), P.freshness({}, 4, 3), P.freshness({}, 1, 3)],
  shares: P.shares({ render: 30, pose: 10, other: 0 }, keys),
}));
""")
        r = out                                                           # run_node returns the parsed JSON line
        bars = r['bars']
        self.assertEqual([b['i'] for b in bars], [0, 1])                   # the 9 s old update is outside the window
        b0 = bars[0]                                                      # ends 1 s ago, lasted 0.1 s, 100 px per s
        self.assertAlmostEqual(b0['x'], 390.0)
        self.assertAlmostEqual(b0['w'], 10.0)
        self.assertAlmostEqual(b0['h'], 50.0)
        self.assertEqual([s['key'] for s in b0['segs']], ['render', 'pose', 'other'])
        self.assertAlmostEqual(b0['segs'][0]['y'], 60.0)                  # stacked from the bottom
        self.assertAlmostEqual(b0['segs'][2]['y'] + b0['segs'][2]['h'], 55.0)
        self.assertEqual((r['hit'], r['miss']), (0, -1))
        self.assertEqual(r['nice'], [1, 100, 250, 500, 2])
        self.assertEqual(r['lv'], ['warn', 'ok', '', ''])
        self.assertEqual(r['fresh'], ['none', 'stale', 'live'])
        self.assertEqual([round(s['pct']) for s in r['shares']], [75, 25, 0])


class HistoryAnalysis(unittest.TestCase):
    """B2 (2026-12-16): full-pass series and windowed trace from saved chunks (profile_analysis)."""

    def test_pass_detail_series_and_trace(self):
        from portal_core.profiling import analysis as pa
        from test_profiling import synthetic_session
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            d = pa.pass_detail(s, 'pass_0001')
            json.dumps(d)
            self.assertEqual(d['t0_us'], 0.0)
            self.assertAlmostEqual(d['duration_s'], 0.42)
            ser = d['series']
            self.assertEqual(len(ser['ms']), 4)
            self.assertEqual(ser['t_s'], [0.11, 0.21, 0.31, 0.41])             # update end times after the pass start
            self.assertEqual(ser['stack']['render'], [70.0] * 4)              # app_update 80 minus lidar.callback 10
            self.assertEqual(ser['stack_mean_ms']['capture_check'], 2.0)
            self.assertEqual(d['summary']['sim']['steps'], 4)
            whole = pa.pass_detail(s, None)
            self.assertEqual(len(whole['series']['ms']), 5)
            tr = pa.windowed_trace(s, 'pass_0001')
            self.assertEqual(sum(1 for e in tr['traceEvents'] if e['name'] == 'step'), 4)
            self.assertEqual(tr['otherData']['pass_id'], 'pass_0001')
            with self.assertRaises(KeyError):
                pa.windowed_trace(s, 'pass_9999')


class History(unittest.TestCase):
    def setUp(self):
        from backend.profile_history import ProfileHistory
        from test_profiling import synthetic_session
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        synthetic_session(self.root)                                         # -> <root>/sess
        (self.root / 'empty_dir').mkdir()
        self.h = ProfileHistory(self.root, current_session=lambda: 'sess')

    def test_list_detail_compare_trace(self):
        L = self.h.list()
        self.assertEqual([s['session'] for s in L['sessions']], ['sess'])     # directories without chunks are skipped
        s = L['sessions'][0]
        self.assertTrue(s['recording'])
        self.assertEqual(s['processes'], ['gateway', 'sim'])
        self.assertEqual(s['passes'], [dict(pass_id='pass_0001', start_us=0.0, duration_s=0.42, complete=True)])
        d = self.h.detail('sess', 'pass_0001')
        self.assertEqual((d['session'], d['pass_id'], len(d['series']['ms'])), ('sess', 'pass_0001', 4))
        c = self.h.compare('sess', 'pass_0001', 'sess', None)
        self.assertEqual(c['a']['pass_id'], 'pass_0001')
        self.assertEqual(self.h.trace('sess', None)['otherData']['session'], 'sess')

    def test_names_are_validated_and_confined(self):
        for bad in ('../sess', 'a/b', '', 'x y', None):
            with self.assertRaises(ValueError):
                self.h.detail(bad, None)
        with self.assertRaises(FileNotFoundError):
            self.h.detail('nosuch', None)
        with self.assertRaises(FileNotFoundError):
            self.h.detail('empty_dir', None)

    def test_cache_reloads_a_growing_session(self):
        first = self.h.load('sess')
        self.assertIs(self.h.load('sess'), first)
        extra = dict(traceEvents=[dict(ph='i', name='pass_start', cat='sim', ts=2e6, pid=1, tid=10, s='t',
                                       args=dict(pass_id='pass_0002'))], otherData=dict(process='sim', pid=1))
        (self.root / 'sess' / f'sim-1-0002{profiling.TRACE_SUFFIX}').write_text(json.dumps(extra), encoding='utf-8')
        self.assertIsNot(self.h.load('sess'), first)
        self.assertIn('pass_0002', [p['pass_id'] for p in self.h.list()['sessions'][0]['passes']])

    def test_http_routes(self):
        import http.client
        import socket
        import threading

        from backend.app import Gateway
        from backend.api.server import make_server
        from test_live_viewer import PRESETS, instruments
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.profile_history = self.h
        with socket.socket() as sk:
            sk.bind(('127.0.0.1', 0))
            port = sk.getsockname()[1]
        server = make_server(g, '127.0.0.1', port, ROOT / 'frontend', {}, keepalive_s=0.05)
        threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def get(path):
            conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
            conn.request('GET', path)
            r = conn.getresponse()
            body, headers = r.read(), dict(r.getheaders())
            conn.close()
            return r.status, json.loads(body), headers
        st, body, _ = get('/api/profiles')
        self.assertEqual((st, body['sessions'][0]['session']), (200, 'sess'))
        st, body, _ = get('/api/profiles/detail?session=sess&pass=pass_0001')
        self.assertEqual((st, len(body['series']['ms'])), (200, 4))
        st, body, headers = get('/api/profiles/trace?session=sess&pass=pass_0001')
        self.assertEqual(st, 200)
        self.assertIn('sess_pass_0001.trace.json', headers['Content-Disposition'])
        self.assertEqual(get('/api/profiles/detail?session=nosuch')[0], 404)
        self.assertEqual(get('/api/profiles/detail?session=..%2Fx')[0], 400)
        self.assertEqual(get('/api/profiles/detail?session=sess&pass=pass_9999')[0], 400)
        self.assertEqual(get('/api/profiles/detail')[0], 400)                 # session missing
        st, body, _ = get('/api/profiles/compare?a=sess&a_pass=pass_0001&b=sess&b_pass=')
        self.assertEqual((st, body['b']['pass_id']), (200, None))


class ViewerHistoryLogic(unittest.TestCase):
    def test_range_layout_zoom_pan_ticks(self):
        from test_fusion_view import run_node
        r = run_node(r"""
const P = require(process.argv[1]);
const s = { t_s: [1.0, 2.0, 10.0], ms: [100, 500, 50], sim_t: [0, 0, 0], stack: { render: [100, 500, 50] } };
console.log(JSON.stringify({
  bars: P.stackBarsRange(s, ['render'], { x0: 0, x1: 5, width: 500, height: 100, yMax: 1000 }),
  zin: P.zoomRange([0, 10], 0.5, 0.5, 0, 10, 0.2), zmin: P.zoomRange([4, 6], 0.5, 0.01, 0, 10, 0.2),
  zout: P.zoomRange([2, 4], 0.0, 100, 0, 10, 0.2), edge: P.zoomRange([0, 10], 1.0, 0.5, 0, 10, 0.2),
  pan: P.panRange([2, 4], 100, 0, 10), panl: P.panRange([2, 4], -1, 0, 10),
  ticks: P.ticks(0, 60, 8), small: P.ticks(1.0, 1.5, 5),
}));
""", str(ROOT / 'frontend' / 'logic' / 'perf_logic.js'))
        self.assertEqual([b['i'] for b in r['bars']], [0, 1])               # the update ending at 10 s is outside
        self.assertAlmostEqual(r['bars'][0]['x'], 90.0)
        self.assertAlmostEqual(r['bars'][0]['w'], 10.0)
        self.assertAlmostEqual(r['bars'][1]['x'], 150.0)                    # 1.5 s .. 2.0 s
        self.assertEqual(r['zin'], [2.5, 7.5])
        self.assertAlmostEqual(r['zmin'][1] - r['zmin'][0], 0.2)
        self.assertEqual(r['zout'], [0, 10])
        self.assertEqual(r['edge'], [5, 10])
        self.assertEqual((r['pan'], r['panl']), ([8, 10], [1, 3]))
        self.assertEqual(r['ticks'], [0, 10, 20, 30, 40, 50, 60])
        self.assertEqual(r['small'], [1.0, 1.1, 1.2, 1.3, 1.4, 1.5])


class ViewerPageWiring(unittest.TestCase):
    def test_page_and_option_exist(self):
        html = (ROOT / 'frontend' / 'index.html').read_text(encoding='utf-8')
        for needle in ('data-page="perf"', 'id="page-perf"', 'id="perf-chart"', 'id="opt-profile"',
                       '/frontend/logic/perf_logic.js', '/frontend/pages/perf_page.js',
                       'id="perf-mode"', 'id="hist-list"', 'id="hist-chart"', 'id="hist-compare"', 'id="hist-trace"'):
            self.assertIn(needle, html)
        self.assertIn("on('profile'", (ROOT / 'frontend' / 'app.js').read_text(encoding='utf-8'))   # the event is wired
        js = (ROOT / 'frontend' / 'pages' / 'perf_page.js').read_text(encoding='utf-8')            # the page that shows it
        css = (ROOT / 'frontend' / 'style.css').read_text(encoding='utf-8')
        # both charts must be sized by their wrapper: a canvas sized by its device-pixel backing store grows on every
        # redraw on a scaled display (user report 2026-12-16, history chart covering the tables)
        self.assertRegex(css, r'#perf-chart,\s*#hist-chart\s*\{[^}]*position:\s*absolute[^}]*width:\s*100%[^}]*height:\s*100%')
        for key in pl.STACK_KEYS:                      # every part has a display label
            self.assertIn(f"'{key}'" if '.' in key else f'{key}:', js)


if __name__ == '__main__':
    unittest.main()
