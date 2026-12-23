"""Rolling-window profiler statistics for the viewer's 性能 page. Pure: numpy, no Isaac.

A LiveStats is a Profiler listener (Profiler.add_listener): it sees every recorded event on the recording thread and
keeps the last window_s of
  * simulator updates: one 'step' span (cat 'sim') per timeline update, the robot's included (args phase 'mission'),
    with its parts, taken from the spans recorded on the same thread inside the step and folded into STACK_KEYS (render = app_update minus the writer callbacks nested in
    it; other = step time no span covers),
  * every other span (worker threads included), every latency sample (cat 'latency') and every counter.
snapshot() turns that into JSON-ready statistics. The simulator puts it in its status messages (viewer.profile_panel
publish_hz), and the gateway adds its own and pushes 'profile' events. The viewer only draws them.
"""
from __future__ import annotations

import threading
import time
from collections import defaultdict, deque

import numpy as np

STEP, STEP_CAT = 'step', 'sim'
CALLBACKS = ('lidar.callback', 'rgb.callback', 'thermal.callback')     # writer callbacks run inside app_update
TOP_LEVEL = ('pose', 'app_update', 'capture_check', 'presentation.grab')
STACK_KEYS = ('render', *CALLBACKS, 'capture_check', 'pose', 'presentation.grab', 'other')


# ---- end-to-end delay segments (性能 page 端到端延迟, user 2026-12-16: one row per data path, split into segments) ----
# The gateway records, for every message written to a browser, 'seg.<path>.<segment>' and 'seg.<path>.total' (ms) from
# the stamps the message carries: sim = published - rendered (frames: encoding in the simulator), transport = received -
# published, gateway = put in the browser queue - received (queueing, fusion, processing), push = written - put in queue.
LATENCY_PATHS = ('presentation', 'rgb', 'thermal', 'fusion', 'fusion_cloud', 'scan', 'status')
SEGMENT_KEYS = ('sim', 'transport', 'gateway', 'push')
SEGMENT_PREFIX = 'seg.'
# Recordings made before segments were measured have only cumulative delays; their segments are estimated by
# subtracting p50 / p95 of those (estimated=True). path -> (total, [(segment, minuend, subtrahend)]); None = 0.
_LEGACY = {
    **{k: (f'frame.{k}.render_to_sse', [('sim', f'frame.{k}.render_to_gateway', f'frame.{k}.publish_to_gateway'),
                                         ('transport', f'frame.{k}.publish_to_gateway', None),
                                         ('push', f'frame.{k}.render_to_sse', f'frame.{k}.render_to_gateway')])
       for k in ('presentation', 'rgb', 'thermal')},
    'fusion': ('fusion.scan_publish_to_sse', [('transport', 'scan.publish_to_gateway', None),
                                               ('gateway', 'scan.publish_to_fusion_result', 'scan.publish_to_gateway'),
                                               ('push', 'fusion.scan_publish_to_sse', 'scan.publish_to_fusion_result')]),
    'fusion_cloud': ('fusion.scan_publish_to_sse.fusion_cloud', [
        ('transport', 'scan.publish_to_gateway', None),
        ('gateway', 'fusion.scan_publish_to_sse.fusion_cloud', 'scan.publish_to_gateway')]),
    'scan': ('scan.publish_to_sse', [('transport', 'scan.publish_to_gateway', None),
                                     ('gateway', 'scan.publish_to_sse', 'scan.publish_to_gateway')]),
    'status': ('status.publish_to_sse', [('transport', 'status.publish_to_gateway', None),
                                         ('push', 'status.publish_to_sse', 'status.publish_to_gateway')]),
}


def latency_segments(latency: dict) -> list[dict]:
    """Rows of the segmented delay table from latency statistics {name: {count, p50, p95, max, ...}} (one process).

    Measured rows use 'seg.<path>.*'; otherwise the row is estimated from the cumulative names (older recordings).
    Row: path, estimated, count (messages), total {p50, p95, max}, segments [{key, p50, p95}] in SEGMENT_KEYS order."""
    rows = []
    for path in LATENCY_PATHS:
        total = latency.get(f'{SEGMENT_PREFIX}{path}.total')
        if total and total.get('count'):
            segs = [dict(key=k, p50=st['p50'], p95=st['p95']) for k in SEGMENT_KEYS
                    if (st := latency.get(f'{SEGMENT_PREFIX}{path}.{k}')) and st.get('count')]
            rows.append(dict(path=path, estimated=False, count=total['count'],
                             total=dict(p50=total['p50'], p95=total['p95'], max=total['max']), segments=segs))
            continue
        name, parts = _LEGACY[path]
        tot = latency.get(name)
        if not tot or not tot.get('count'):
            continue
        segs = []
        for key, a, b in parts:
            sa, sb = latency.get(a), latency.get(b) if b else None
            if not sa or not sa.get('count') or (b and (not sb or not sb.get('count'))):
                continue
            segs.append(dict(key=key, p50=round(max(0.0, sa['p50'] - (sb['p50'] if sb else 0.0)), 3),
                             p95=round(max(0.0, sa['p95'] - (sb['p95'] if sb else 0.0)), 3)))
        rows.append(dict(path=path, estimated=True, count=tot['count'],
                         total=dict(p50=tot['p50'], p95=tot['p95'], max=tot['max']),
                         segments=sorted(segs, key=lambda s: SEGMENT_KEYS.index(s['key']))))
    return rows


def segment_samples(path: str, stamps: dict, now_wall: float) -> dict:
    """Segment durations (ms) of one message: stamps start / published / received / queued (wall s; None = unknown)."""
    start, pub, rec, queued = (stamps.get(k) for k in ('start', 'published', 'received', 'queued'))
    out = {}
    if path in ('presentation', 'rgb', 'thermal') and pub is not None and start is not None:
        out['sim'] = (pub - start) * 1e3
    if rec is not None and pub is not None:
        out['transport'] = (rec - pub) * 1e3
    if queued is not None and rec is not None:
        out['gateway'] = (queued - rec) * 1e3
    if queued is not None:
        out['push'] = (now_wall - queued) * 1e3
    if start is not None:
        out['total'] = (now_wall - start) * 1e3
    return out


def step_stack(step_ms: float, parts: dict) -> dict:
    """Split one update (ms) into STACK_KEYS from the inclusive times of the spans inside it."""
    cb = {k: float(parts.get(k, 0.0)) for k in CALLBACKS}
    app = float(parts.get('app_update', 0.0))
    out = dict(render=max(0.0, app - sum(cb.values())), **cb)
    for k in ('capture_check', 'pose', 'presentation.grab'):
        out[k] = float(parts.get(k, 0.0))
    out['other'] = max(0.0, step_ms - sum(float(parts.get(k, 0.0)) for k in TOP_LEVEL))
    return {k: round(out[k], 3) for k in STACK_KEYS}


def _stats(values) -> dict:
    a = np.asarray(values, float)
    if not a.size:
        return dict(count=0)
    p50, p95 = np.percentile(a, [50, 95])
    return dict(count=int(a.size), mean=round(float(a.mean()), 3), p50=round(float(p50), 3), p95=round(float(p95), 3),
                max=round(float(a.max()), 3))


class LiveStats:
    """Thread-safe rolling window of profiler events. clock_ns must be the profiler's clock (perf domain)."""

    def __init__(self, window_s: float, *, max_series_points: int, clock_ns=time.perf_counter_ns, max_pending: int = 512):
        if window_s <= 0:
            raise ValueError('LiveStats: window_s must be positive')
        self.window_ns = int(window_s * 1e9)
        self.window_s, self.max_series = float(window_s), int(max_series_points)
        self.clock_ns = clock_ns
        self.lock = threading.Lock()
        self.pending: dict[int, deque] = {}          # tid -> spans recorded since that thread's last step
        self.max_pending = max_pending
        self.steps: deque = deque()                  # (t_end_ns, seq, ms, sim_t, stack, parts, phase)
        self.spans: dict[str, deque] = defaultdict(deque)       # name -> (t_end_ns, ms)
        self.latency: dict[str, deque] = defaultdict(deque)     # name -> (t_ns, ms)
        self.counters: dict[str, deque] = defaultdict(deque)    # name -> (t_ns, {series: value})
        self.seq = 0

    # ---- listener ------------------------------------------------------------------------------------------------
    def __call__(self, ev: tuple) -> None:
        ph, name, cat, t_ns, dur_ns, tid, args = ev
        with self.lock:
            if ph == 'X':
                end = t_ns + dur_ns
                if name == STEP and cat == STEP_CAT:
                    parts = defaultdict(float)
                    for n, t0, d in self.pending.pop(tid, ()):
                        if t0 >= t_ns:
                            parts[n] += d / 1e6
                    ms = dur_ns / 1e6
                    a = args or {}
                    if not a.get('flush'):
                        self.seq += 1
                        self.steps.append((end, self.seq, ms, a.get('sim_t'), step_stack(ms, parts), dict(parts),
                                           a.get('phase') or 'pass'))
                    self.spans[STEP].append((end, ms))
                else:
                    q = self.pending.get(tid)
                    if q is None:
                        q = self.pending[tid] = deque(maxlen=self.max_pending)
                    q.append((name, t_ns, dur_ns))
                    self.spans[name].append((end, dur_ns / 1e6))
            elif ph == 'C':
                if cat == 'latency':
                    self.latency[name].append((t_ns, float(args['ms'])))
                else:
                    self.counters[name].append((t_ns, dict(args)))
            self._trim(t_ns)

    def _trim(self, now_ns: int) -> None:
        cut = now_ns - self.window_ns
        while self.steps and self.steps[0][0] < cut:
            self.steps.popleft()
        for d in (self.spans, self.latency, self.counters):
            for q in d.values():
                while q and q[0][0] < cut:
                    q.popleft()

    # ---- snapshot ------------------------------------------------------------------------------------------------
    def snapshot(self, now_ns: int | None = None) -> dict:
        now = self.clock_ns() if now_ns is None else now_ns
        with self.lock:
            self._trim(now)
            steps = list(self.steps)
            spans = {k: [v for _, v in q] for k, q in self.spans.items() if q}
            latency = {k: [v for _, v in q] for k, q in self.latency.items() if q}
            counters = {k: list(q) for k, q in self.counters.items() if q}
        age = lambda t: round((now - t) / 1e9, 3)  # noqa: E731
        out = dict(window_s=self.window_s, wall=time.time(), steps=None,
                   spans={k: _stats(v) for k, v in sorted(spans.items()) if k != STEP},
                   latency={k: _stats(v) for k, v in sorted(latency.items())}, counters={})
        for k, rows in sorted(counters.items()):
            keys = sorted({s for _, vals in rows for s in vals})
            out['counters'][k] = dict(last=rows[-1][1], series=dict(
                age_s=[age(t) for t, _ in rows], **{s: [vals.get(s) for _, vals in rows] for s in keys}))
        if steps:
            ms = [s[2] for s in steps]
            # The speed of what runs now: the pass and the robot's mission keep their sim time on different clocks, and
            # a window across the switch would also count the pause between them.
            phase = steps[-1][6]
            sims = [(s[0], s[3]) for s in steps if s[3] is not None and s[6] == phase]
            rtf = None
            if len(sims) >= 2 and sims[-1][0] > sims[0][0]:
                rtf = round((sims[-1][1] - sims[0][1]) / ((sims[-1][0] - sims[0][0]) / 1e9), 4)
            worst = max(steps, key=lambda s: s[2])
            shown = steps[-self.max_series:]
            out['steps'] = dict(
                count=len(steps), ms=_stats(ms), rtf=rtf, phase=phase,
                stack_mean_ms={k: round(sum(s[4][k] for s in steps) / len(steps), 3) for k in STACK_KEYS},
                slowest=dict(age_s=age(worst[0]), ms=round(worst[2], 3), sim_t=worst[3], stack=worst[4],
                             parts={k: round(v, 3) for k, v in sorted(worst[5].items(), key=lambda kv: -kv[1])}),
                series=dict(age_s=[age(s[0]) for s in shown], ms=[round(s[2], 3) for s in shown],
                            sim_t=[s[3] for s in shown], phase=[s[6] for s in shown],
                            stack={k: [s[4][k] for s in shown] for k in STACK_KEYS}))
        return out


class ThrottledSnapshot:
    """snapshot() at most every 1/hz s (the simulator calls it from its status at viewer.status_hz); returns the new
    snapshot when refreshed, else None (the gateway keeps the latest)."""

    def __init__(self, stats: LiveStats, hz: float, clock=time.monotonic):
        self.stats, self.period, self.clock = stats, 1.0 / hz, clock
        self.last: float | None = None

    def maybe(self) -> dict | None:
        now = self.clock()
        if self.last is not None and now - self.last < self.period:
            return None
        self.last = now
        return self.stats.snapshot()


def attach(session, panel) -> LiveStats | None:
    """The LiveStats of a profiling session (viewer.profile_panel), created and registered on first use."""
    if session is None:
        return None
    live = getattr(session, 'live', None)
    if live is None:
        live = session.live = LiveStats(panel.window_s, max_series_points=panel.max_series_points,
                                        clock_ns=session.prof.clock_ns)
        session.prof.add_listener(live)
    return live
