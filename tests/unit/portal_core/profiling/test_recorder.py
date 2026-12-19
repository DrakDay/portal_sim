"""portal_core/profiling/recorder.py: spans, counters, samplers and sessions. Fake clocks, no timing assertions."""
from __future__ import annotations

import io
import json
import tempfile
import threading
import unittest
from pathlib import Path

from portal_core import profiling
from portal_core.config import load_config
from portal_core.config.schema.runtime import ProfilingConfig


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

    def test_config_default_is_on(self):
        """[CHOICE 2026-12-19 user] profiling records by default, so every live run is measured."""
        self.assertTrue(load_config(environ={}).runtime.profiling.enabled)

    def test_disabled_start_returns_none(self):
        cfg = load_config(environ={}, overrides={'runtime': {'profiling': {'enabled': False}}})
        self.assertFalse(cfg.runtime.profiling.enabled)
        self.assertIsNone(profiling.start_from_config('sim', cfg))
        self.assertIs(profiling.get(), profiling.NULL)
        self.assertIsNone(profiling.child_environment({'A': '1'}, None))

    def test_environment_variable_turns_it_off(self):
        """The viewer's 性能记录 switch off and --no-profile both reach the simulator this way."""
        cfg = load_config(environ={'PORTAL_SIM_PROFILING_ENABLED': '0'})
        self.assertFalse(cfg.runtime.profiling.enabled)
        self.assertIsNone(profiling.start_from_config('sim', cfg))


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
