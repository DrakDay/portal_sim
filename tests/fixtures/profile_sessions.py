"""A saved profiler session with known spans, and a recording profiler for one test."""
from __future__ import annotations

import json
import unittest
from pathlib import Path

from portal_core import profiling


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


def install_profiler(test: unittest.TestCase):
    """A recording profiler for the duration of one test; the previous profiler is restored afterwards."""
    p = profiling.Profiler('sim', capacity=100_000)
    prev = profiling.install(p)
    test.addCleanup(profiling.install, prev)
    return p
