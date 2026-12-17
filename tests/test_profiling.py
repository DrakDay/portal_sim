"""Profiler (portal_core/profiling/recorder.py, profile_analysis.py): deterministic, no timing assertions (ENGINEERING_STANDARDS §6)."""
from __future__ import annotations

import io
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tests'))          # shared gateway fixtures of test_live_viewer

from portal_core.profiling import analysis as pa  # noqa: E402
from portal_core import profiling  # noqa: E402
from portal_core.config import ConfigError, load_config  # noqa: E402
from portal_core.config.schema.runtime import ProfilingConfig  # noqa: E402


class FakeClock:
    def __init__(self, t=1_000_000):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, ns):
        self.t += ns


def make_prof(capacity=100, process='sim', pid=7):
    clock = FakeClock()
    p = profiling.Profiler(process, capacity=capacity, clock_ns=clock, wall_ns=lambda: 1_700_000_000_000_000_000, pid=pid)
    return p, clock


class Disabled(unittest.TestCase):
    def test_default_profiler_is_null_and_records_nothing(self):
        self.assertIs(profiling.get(), profiling.NULL)
        p = profiling.get()
        self.assertFalse(p.enabled)
        with p.span('x', a=1) as s:
            s.set(b=2)
        p.interval('q', 0)
        p.latency('l', 3.0)
        p.latency_since_wall('l', 1.0)
        p.counter('c', dict(v=1))
        p.mark('m')
        self.assertIs(p.span('y'), p.span('z'))               # one shared no-op object, no allocation per call

    def test_config_default_off_and_start_returns_none(self):
        cfg = load_config(environ={})
        self.assertFalse(cfg.runtime.profiling.enabled)
        self.assertIsNone(profiling.start_from_config('sim', cfg))
        self.assertIs(profiling.get(), profiling.NULL)
        self.assertIsNone(profiling.child_environment({'A': '1'}, None))


class Recording(unittest.TestCase):
    def test_nested_spans_and_error_path(self):
        p, clock = make_prof()
        with p.span('step', cat='sim', sim_t=1.0) as outer:
            clock.advance(1000)
            with p.span('app_update'):
                clock.advance(5000)
            outer.set(updates=1)
            clock.advance(500)
        with self.assertRaises(ValueError):
            with p.span('boom'):
                clock.advance(10)
                raise ValueError('x')
        ev = p.drain()
        self.assertEqual([(e[0], e[1]) for e in ev], [('X', 'app_update'), ('X', 'step'), ('X', 'boom')])
        self.assertEqual(ev[0][4], 5000)
        self.assertEqual(ev[1][4], 6500)
        self.assertEqual(ev[1][6], dict(sim_t=1.0, updates=1))
        self.assertEqual(ev[2][6], dict(error='ValueError'))
        self.assertEqual(p.drain(), [])

    def test_ring_drops_oldest_and_counts(self):
        p, clock = make_prof(capacity=3)
        for i in range(5):
            p.mark(f'm{i}')
        self.assertEqual(p.dropped, 2)
        self.assertEqual(p.recorded, 5)
        self.assertEqual([e[1] for e in p.drain()], ['m2', 'm3', 'm4'])

    def test_interval_latency_counter(self):
        p, clock = make_prof()
        t0 = p.now_ns()
        clock.advance(2_000_000)
        p.interval('fusion.queue_wait', t0, kind='scan')
        p.latency('scan.publish_to_gateway', 4.5)
        p.latency_since_wall('frame.render_to_gateway', 100.0, now_wall_s=100.25)
        p.latency_since_wall('missing', None)
        p.counter('gpu0', dict(memory_used_mib=5000, util_pct=80), cat='gpu')
        ev = p.drain()
        self.assertEqual(ev[0][:2], ('X', 'fusion.queue_wait'))
        self.assertEqual(ev[0][4], 2_000_000)
        self.assertEqual(ev[1][6], {'ms': 4.5})
        self.assertAlmostEqual(ev[2][6]['ms'], 250.0)
        self.assertEqual(len(ev), 4)
        self.assertEqual(ev[3][6], dict(memory_used_mib=5000.0, util_pct=80.0))

    def test_trace_events_absolute_microseconds(self):
        p, clock = make_prof()
        clock.advance(3_000)
        with p.span('a'):
            clock.advance(1_500)
        p.mark('pass_start', cat='sim', pass_id='pass_0001')
        tr = p.trace_events(p.drain())
        json.dumps(tr)
        meta = [e for e in tr if e['ph'] == 'M']
        self.assertEqual(meta[0], dict(ph='M', name='process_name', pid=7, tid=0, args=dict(name='sim')))
        self.assertEqual(meta[1]['name'], 'thread_name')
        x = next(e for e in tr if e['ph'] == 'X')
        self.assertAlmostEqual(x['ts'], 1_700_000_000_000_000 + 3.0)
        self.assertAlmostEqual(x['dur'], 1.5)
        i = next(e for e in tr if e['ph'] == 'i')
        self.assertEqual((i['s'], i['cat'], i['args']), ('t', 'sim', dict(pass_id='pass_0001')))

    def test_threads_recorded_with_names(self):
        p, _ = make_prof()
        t = threading.Thread(target=lambda: p.mark('w'), name='worker-x')
        t.start()
        t.join()
        self.assertIn('worker-x', p.threads.values())


class Samplers(unittest.TestCase):
    def test_parse_nvidia_smi_line(self):
        self.assertEqual(profiling.parse_nvidia_smi_line('0, 5123, 16303, 87\n'),
                         dict(index=0, memory_used_mib=5123.0, memory_total_mib=16303.0, util_pct=87.0))
        self.assertIsNone(profiling.parse_nvidia_smi_line('[N/A], 1, 2, 3'))
        self.assertIsNone(profiling.parse_nvidia_smi_line('garbage'))

    def test_gpu_sampler_missing_command_degrades(self):
        p, _ = make_prof()

        def popen(*a, **k):
            raise FileNotFoundError('nvidia-smi')
        s = profiling.GpuSampler(p, 'nvidia-smi', 2.0, popen=popen)
        self.assertTrue(s.status.startswith('unavailable: FileNotFoundError'))
        s.close()
        self.assertEqual(p.drain(), [])

    def test_gpu_sampler_reads_lines(self):
        p, _ = make_prof()
        seen = {}

        class Proc:
            stdout = io.StringIO('0, 100, 16000, 5\nbad\n0, 200, 16000, 50\n')

            def poll(self):
                return 0

        def popen(cmd, **k):
            seen['cmd'] = cmd
            return Proc()
        s = profiling.GpuSampler(p, 'nvidia-smi', 4.0, popen=popen)
        s.thread.join(5)
        self.assertEqual(seen['cmd'][-2:], ['-lms', '250'])
        vals = [e[6]['memory_used_mib'] for e in p.drain()]
        self.assertEqual(vals, [100.0, 200.0])
        s.close()

    def test_gpu_sampler_off_at_zero_hz(self):
        p, _ = make_prof()
        s = profiling.GpuSampler(p, 'nvidia-smi', 0, popen=lambda *a, **k: self.fail('must not start'))
        self.assertEqual(s.status, 'off')


class Session(unittest.TestCase):
    def settings(self, **kw):
        return ProfilingConfig(**dict(dict(enabled=True, gpu_sample_hz=0, process_sample_hz=0), **kw))

    def test_flush_chunks_and_close(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = profiling.ProfileSession('gateway', Path(tmp), self.settings(), session='s1', start_threads=False)
            prev = profiling.install(s.prof)
            try:
                self.assertIsNone(s.flush())                  # nothing recorded: nothing written
                with profiling.get().span('gw.message', kind='scan'):
                    pass
                path = s.flush()
                self.assertEqual(path.name, f'gateway-{s.prof.pid}-0001.trace.json')
                data = json.loads(path.read_text(encoding='utf-8'))
                od = data['otherData']
                self.assertEqual((od['format'], od['process'], od['session'], od['chunk'], od['dropped']),
                                 (profiling.FORMAT, 'gateway', 's1', 1, 0))
                self.assertGreater(od['span_overhead_ns'], 0)
                self.assertEqual([e['name'] for e in data['traceEvents'] if e['ph'] == 'X'], ['gw.message'])
                profiling.get().mark('late')
                s.close()
                s.close()                                    # idempotent
                self.assertTrue((Path(tmp) / 's1' / f'gateway-{s.prof.pid}-0002.trace.json').is_file())
                self.assertIs(profiling.get(), profiling.NULL)
            finally:
                profiling.install(prev)

    def test_invalid_session_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                profiling.ProfileSession('sim', Path(tmp), self.settings(), session='../x', start_threads=False)

    def test_child_environment(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = profiling.ProfileSession('gateway', Path(tmp), self.settings(), session='abc', start_threads=False)
            env = profiling.child_environment({'KEEP': 'x'}, s)
            self.assertEqual(env, dict(KEEP='x', PORTAL_SIM_PROFILING_ENABLED='1', PORTAL_SIM_PROFILING_SESSION='abc'))
            s.close()

    def test_start_from_config_with_environment(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = dict(PORTAL_SIM_PROFILING_ENABLED='1', PORTAL_SIM_PROFILING_SESSION='envsess',
                       PORTAL_SIM_PROFILING_GPU_SAMPLE_HZ='0', PORTAL_SIM_PROFILING_PROCESS_SAMPLE_HZ='0',
                       PORTAL_SIM_PROFILING_OUTPUT_DIR=tmp)
            cfg = load_config(environ=env)
            s = profiling.start_from_config('sim', cfg)
            try:
                self.assertIs(profiling.get(), s.prof)
                self.assertEqual(s.dir, Path(tmp) / 'envsess')
                with self.assertRaises(RuntimeError):
                    profiling.start_from_config('sim', cfg)
            finally:
                s.close()
            self.assertIs(profiling.get(), profiling.NULL)


class EnvironmentParsing(unittest.TestCase):
    def test_bool_and_optional_runtime_keys(self):
        for raw, want in (('1', True), ('true', True), ('ON', True), ('0', False), ('false', False), ('off', False)):
            self.assertIs(load_config(environ={'PORTAL_SIM_PROFILING_ENABLED': raw}).runtime.profiling.enabled, want, raw)
        with self.assertRaisesRegex(ConfigError, 'runtime.profiling.enabled'):
            load_config(environ={'PORTAL_SIM_PROFILING_ENABLED': 'maybe'})
        self.assertEqual(load_config(environ={'PORTAL_SIM_PROFILING_SESSION': 'abc'}).runtime.profiling.session, 'abc')
        self.assertEqual(load_config(environ={'PORTAL_SIM_LIVE_PORT': '9001'}).runtime.live.port, 9001)


# ---- gateway instrumentation (P2) -----------------------------------------------------------------------------------
class GatewayProfiling(unittest.TestCase):
    """Profiler on: gateway spans, queue waits, latency names and the SSE writer; off: payloads unchanged."""

    def make_gateway(self):
        from unittest.mock import patch

        import backend.fusion_worker as fw
        from backend.app import Gateway
        from test_live_viewer import CFG, PRESETS, instruments

        class FakeFusion:
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            def process(self, scan):
                return dict(stream=scan['stream'], t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'],
                            points=10, foreground=3, v_scan=-0.25, v_est=-0.25, accumulated=3, proc_s=0.001,
                            latency_s=0.001)

            def cart_cloud(self):
                import numpy as np
                return np.zeros((0, 4))

        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        patcher = patch.object(fw, 'OnlineLidarFusion', FakeFusion)
        patcher.start()
        self.addCleanup(patcher.stop)
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(),
                    fusion_factory=lambda cb: fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None,
                                                              cloud_every_scans=1, cloud_max_points=10, on_result=cb))
        self.addCleanup(g.fusion.close)
        return g

    def feed(self, g, wall):
        from test_live_viewer import A1, META, scan_msg
        g.on_message(dict(type='meta', meta=META, epoch=1, acq=A1))
        g.on_message(scan_msg('lidar_left', 1.0, wall))        # published 2 ms before received
        g.on_message(dict(type='frame', acq=A1, entry=dict(stream='presentation', epoch=1, generation='g1', seq=1,
                                                           sim_t=1.0, rendered_wall=wall - 0.050), jpeg=b'\xff\xd8',
                          received_wall=wall, published_wall=wall - 0.010))

    def test_disabled_leaves_payloads_and_headers_unchanged(self):
        import time as _t

        from test_live_viewer import wait_until
        g = self.make_gateway()
        client = g.hub.connect()
        self.feed(g, _t.time())
        self.assertTrue(wait_until(lambda: g.snapshot().get('fusion') is not None))
        fusion = g.snapshot()['fusion']
        self.assertNotIn('_origin_wall', fusion)
        while (item := client.get_entry(0)) is not None:
            self.assertEqual(set(item[2]) - {'_key'}, {'type', 'event'})

    def test_enabled_records_gateway_path(self):
        import time as _t

        from test_live_viewer import wait_until
        p = profiling.Profiler('gateway', capacity=10_000)
        prev = profiling.install(p)
        self.addCleanup(profiling.install, prev)
        g = self.make_gateway()
        client = g.hub.connect()
        wall = _t.time()
        self.feed(g, wall)
        self.assertTrue(wait_until(lambda: g.snapshot().get('fusion') is not None))
        self.assertNotIn('_origin_wall', g.snapshot()['fusion'])          # popped before reaching browsers
        headers = {}
        while (item := client.get_entry(0)) is not None:
            headers.setdefault(item[0], item[2])
        self.assertEqual(headers['scan']['origin']['name'], 'scan.publish_to_sse')
        fo = headers['frame']['origin']
        self.assertEqual((fo['name'], fo['path'], fo['start'], fo['published'], fo['received']),
                         ('frame.presentation.render_to_sse', 'presentation', wall - 0.050, wall - 0.010, wall))
        self.assertGreaterEqual(fo['queued'], wall - 1.0)
        self.assertEqual((headers['fusion']['origin']['name'], headers['fusion']['origin']['path']),
                         ('fusion.scan_publish_to_sse', 'fusion'))
        self.assertEqual(headers['fusion']['origin']['received'], wall)          # the scan's gateway arrival
        self.assertIn('t_push_ns', headers['scan'])
        ev = p.drain()
        spans = {e[1] for e in ev if e[0] == 'X'}
        self.assertTrue({'gw.message.scan', 'gw.message.frame', 'gw.lock_wait', 'fusion.queue_wait.scan',
                         'fusion.queue_wait.meta', 'fusion.process'} <= spans, spans)
        lat = {e[1]: e[6]['ms'] for e in ev if e[0] == 'C' and e[2] == profiling.LATENCY}
        self.assertAlmostEqual(lat['scan.publish_to_gateway'], 2.0, places=3)
        self.assertAlmostEqual(lat['frame.presentation.render_to_gateway'], 50.0, places=3)
        self.assertAlmostEqual(lat['frame.presentation.publish_to_gateway'], 10.0, places=3)
        self.assertIn('scan.publish_to_fusion_result', lat)

    def test_sse_writer_records_write_queue_and_latency(self):
        import http.client
        import socket

        from backend.api.server import make_server
        from test_live_viewer import CFG
        p = profiling.Profiler('gateway', capacity=10_000)
        prev = profiling.install(p)
        self.addCleanup(profiling.install, prev)
        g = self.make_gateway()
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        server = make_server(g, '127.0.0.1', port, ROOT / 'frontend', {}, keepalive_s=0.05)
        t = threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True)
        t.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/api/events')
        resp = conn.getresponse()
        resp.readline()                                        # event: snapshot
        from test_live_viewer import wait_until
        self.assertTrue(wait_until(lambda: len(g.hub.clients) == 1))
        import time as _t
        t0 = _t.time()
        with g.lock:
            g._publish([('status', dict(state='idle'))],
                       dict(tag='status.publish', start=t0 - 0.020, published=t0 - 0.020, received=t0 - 0.015,
                            paths={'status': 'status'}))
        seen = b''
        deadline = _t.monotonic() + 5
        while b'event: status' not in seen and _t.monotonic() < deadline:
            seen += resp.readline()
        conn.close()
        self.assertIn(b'event: status', seen)
        self.assertTrue(wait_until(lambda: any(e[1] == 'status.publish_to_sse' for e in list(p.events))))
        ev = list(p.events)
        self.assertTrue(any(e[0] == 'X' and e[1] == 'sse.write.status' and e[6]['bytes'] > 0 for e in ev))
        self.assertTrue(any(e[0] == 'X' and e[1] == 'sse.queue.status' for e in ev))
        ms = next(e[6]['ms'] for e in ev if e[1] == 'status.publish_to_sse')
        self.assertGreaterEqual(ms, 19.9)                       # lower bound only: the stamp is 20 ms old when pushed
        self.assertTrue(wait_until(lambda: any(e[1] == 'seg.status.total' for e in list(p.events))))
        seg = {e[1]: e[6]['ms'] for e in list(p.events) if e[1].startswith('seg.status.')}
        self.assertEqual(set(seg), {'seg.status.transport', 'seg.status.gateway', 'seg.status.push', 'seg.status.total'})
        self.assertAlmostEqual(seg['seg.status.transport'], 5.0, places=3)        # received - published
        self.assertAlmostEqual(seg['seg.status.transport'] + seg['seg.status.gateway'] + seg['seg.status.push'],
                               seg['seg.status.total'], places=6)                 # the segments add up to the total
        self.assertIsNotNone(CFG)


# ---- simulator-side pure parts (P3) ---------------------------------------------------------------------------------
class SimProfiling(unittest.TestCase):
    def install(self):
        p = profiling.Profiler('sim', capacity=100_000)
        prev = profiling.install(p)
        self.addCleanup(profiling.install, prev)
        return p

    def test_drive_pass_records_one_step_per_update(self):
        from sim.acquisition.plan import FLUSH_UPDATES, PassPlan, drive_pass

        class Timeline:
            def __init__(self):
                self.t = 0.0

            def play(self):
                pass

            def stop(self):
                pass

            def get_current_time(self):
                return self.t

        plan = PassPlan(cart_present=True, speed_mps=0.25, x_start=0.8, x_end=-0.8, warmup_s=0.1, tail_s=0.0,
                        updates_hz=60.0)
        tl = Timeline()

        def update():
            tl.t += plan.dt
            with profiling.get().span('app_update', cat='sim'):
                pass
        p = self.install()
        run = drive_pass(plan, tl, update, lambda x: None)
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

            def get_current_time(self):
                return self.t
        plan = PassPlan(cart_present=True, speed_mps=0.25, x_start=-0.8, x_end=0.8, warmup_s=0.1, tail_s=0.0,
                        updates_hz=60.0)
        tl = Timeline()
        xs = []
        run = drive_pass(plan, tl, lambda: setattr(tl, 't', tl.t + plan.dt), xs.append)
        self.assertIs(profiling.get(), profiling.NULL)
        self.assertEqual(len(run.traj), plan.n_updates)
        import numpy as np
        np.testing.assert_allclose(xs, [plan.cart_x((k + 1) * plan.dt) for k in range(plan.n_updates)], atol=1e-9)

    def test_image_stream_spans(self):
        import numpy as np

        from portal_core.sensors.image_stream import JpegPublisher, PngSink
        p = self.install()
        published = []

        class Pub:
            def publish_frame(self, entry, jpeg):
                published.append((entry, len(jpeg)))
        j = JpegPublisher(Pub(), quality=80, capacity=0)               # inline encode
        j.submit(np.zeros((8, 8, 3), np.uint8), dict(stream='rgb_top'))
        self.assertEqual(len(published), 1)

        class Writer:
            frame_index = {'rgb_top': [dict(file='f.png')]}

            def write_rgb_frame(self, stream, rgb, entry, compress_level, executor):
                return executor.submit(lambda: 10)
        sink = PngSink(threads=1, max_pending=2)
        sink.submit(Writer(), 'rgb_top', np.zeros((2, 2, 3), np.uint8), {}, 1)
        sink.close()
        names = [(e[1], (e[6] or {}).get('stream')) for e in p.drain() if e[0] == 'X']
        self.assertIn(('rgb.jpeg_encode', 'rgb_top'), names)
        self.assertIn(('rgb.png_backpressure', 'rgb_top'), names)

    def test_profile_flag_maps_to_runtime_override(self):
        import argparse

        from portal_core.simulator_cli import config_overrides
        ns = argparse.Namespace(empty=False, gpu_device=None, output_root=None, lidar_bodies=None, profile=True)
        self.assertEqual(config_overrides(ns), {'runtime': {'profiling': {'enabled': True}}})
        ns.profile = False
        self.assertEqual(config_overrides(ns), {})
        cfg = load_config(environ={}, overrides={'runtime': {'profiling': {'enabled': True}}})
        self.assertTrue(cfg.runtime.profiling.enabled)


# ---- analysis -------------------------------------------------------------------------------------------------------
US = 1e3   # one ms in trace microseconds


def chunk(process, pid, events, **other):
    meta = [dict(ph='M', name='process_name', pid=pid, tid=0, args=dict(name=process))]
    return dict(traceEvents=meta + events, otherData=dict(format=profiling.FORMAT, process=process, pid=pid,
                                                           recorded=len(events), dropped=0, **other))


def X(name, ts_ms, dur_ms, pid=1, tid=10, cat='default', **args):
    e = dict(ph='X', name=name, cat=cat, ts=ts_ms * US, dur=dur_ms * US, pid=pid, tid=tid)
    if args:
        e['args'] = args
    return e


def synthetic_session(tmp: Path) -> Path:
    d = tmp / 'sess'
    d.mkdir()
    sim = [dict(ph='i', name='pass_start', cat='sim', ts=0.0, pid=1, tid=10, s='t', args=dict(pass_id='pass_0001'))]
    for k in range(4):                                         # 4 steps of 100 ms: pose 1, app_update 80 (lidar cb 10 inside)
        t = 10 + k * 100
        sim += [X('step', t, 100, cat='sim', sim_t=(k + 1) / 60), X('pose', t, 1), X('app_update', t + 1, 80),
                X('lidar.callback', t + 5, 10), X('capture_check', t + 81, 2)]
    sim += [X('lidar.returns', 50, 30, tid=11)]                # worker thread: not part of any step
    sim += [dict(ph='i', name='pass_end', cat='sim', ts=420 * US, pid=1, tid=10, s='t', args=dict(pass_id='pass_0001'))]
    sim += [X('step', 1000, 50, cat='sim', sim_t=0.1)]          # after the pass window
    gw = [X('fusion.process', 60, 12, pid=2, tid=20), X('fusion.process', 160, 8, pid=2, tid=20),
          dict(ph='C', name='scan.publish_to_gateway', cat='latency', ts=55 * US, pid=2, tid=21, args=dict(ms=2.0)),
          dict(ph='C', name='scan.publish_to_gateway', cat='latency', ts=155 * US, pid=2, tid=21, args=dict(ms=4.0)),
          dict(ph='C', name='gpu0', cat='gpu', ts=100 * US, pid=2, tid=22, args=dict(memory_used_mib=5000.0, util_pct=40.0)),
          dict(ph='C', name='gpu0', cat='gpu', ts=200 * US, pid=2, tid=22, args=dict(memory_used_mib=6000.0, util_pct=60.0))]
    (d / f'sim-1-0001{profiling.TRACE_SUFFIX}').write_text(json.dumps(chunk('sim', 1, sim, span_overhead_ns=500.0)), encoding='utf-8')
    (d / f'gateway-2-0001{profiling.TRACE_SUFFIX}').write_text(json.dumps(chunk('gateway', 2, gw)), encoding='utf-8')
    return d


class Analysis(unittest.TestCase):
    def test_summary_of_a_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            self.assertEqual({m['process'] for m in s['processes'].values()}, {'sim', 'gateway'})
            self.assertEqual(pa.pass_windows(s['events']), {'pass_0001': (0.0, 420 * US)})
            r = pa.summarise(s, pass_id='pass_0001')
            self.assertEqual(r['spans']['sim']['step']['count'], 4)           # the step after pass_end is excluded
            self.assertEqual(r['spans']['gateway']['fusion.process'], dict(count=2, total=20.0, mean=10.0, p50=10.0,
                                                                           p95=11.8, p99=11.96, max=12.0))
            self.assertEqual(r['latency']['gateway']['scan.publish_to_gateway']['p50'], 3.0)
            self.assertEqual(r['counters']['gateway']['gpu0']['memory_used_mib'], dict(count=2, min=5000.0, mean=5500.0, max=6000.0))
            sim = r['sim']
            self.assertEqual(sim['steps'], 4)
            self.assertEqual(sim['mean_ms_per_step'], {'app_update': 80.0, 'capture_check': 2.0, 'lidar.callback': 10.0, 'pose': 1.0})
            self.assertNotIn('lidar.returns', sim['mean_ms_per_step'])          # other thread
            self.assertAlmostEqual(sim['unaccounted_ms_per_step'], 17.0)        # 100 - (1 + 80 + 2); nested callback not summed
            self.assertAlmostEqual(sim['sim_s'], 3 / 60, places=4)
            self.assertAlmostEqual(sim['rtf_wall'], (3 / 60) / 0.4, places=3)
            self.assertAlmostEqual(sim['rtf_steps'], (3 / 60) / (0.4 * 3 / 4), places=3)
            self.assertEqual(len(sim['slowest']), 4)
            whole = pa.summarise(s)
            self.assertEqual(whole['spans']['sim']['step']['count'], 5)
            with self.assertRaises(KeyError):
                pa.summarise(s, pass_id='pass_9999')

    def test_markdown_merge_compare_and_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = pa.load_session(synthetic_session(Path(tmp)))
            r = pa.summarise(s, pass_id='pass_0001')
            check = pa.loop_timing_check(r, dict(app_update_ms_per_update=80.8, updates=4))
            self.assertAlmostEqual(check['relative_difference'], 0.0099, places=4)
            md = pa.markdown(r, check=check)
            for section in ('## Processes', '## Simulator loop', '## End-to-end latency', '## Spans', '## Counters',
                            '## Cross-check with the manifest', 'RTF'):
                self.assertIn(section, md)
            merged = pa.merged_trace(s)
            json.dumps(merged)
            self.assertEqual(sum(e['ph'] == 'M' for e in merged['traceEvents']), 2)
            c = pa.compare(r, pa.summarise(s))
            self.assertEqual(c['gpu_memory_peak_mib'], {'gpu0': dict(a=6000.0, b=6000.0)})
            row = next(x for x in c['rows'] if x['name'] == 'step')
            self.assertEqual((row['a_count'], row['b_count']), (4, 5))
            self.assertIn('Δ', pa.compare_markdown(c))
            self.assertIsNone(pa.loop_timing_check(dict(sim=None), {}))

    def test_empty_directory_fails_loudly(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                pa.load_session(Path(tmp))


if __name__ == '__main__':
    unittest.main()
