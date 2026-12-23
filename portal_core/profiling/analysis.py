"""Analysis of profiler sessions (portal_core/profiling/recorder.py chunks). Pure: json + numpy, no Isaac; used by
tools/profile_report.py and the tests.

Conventions the instrumented code follows (SENSOR_FUSION "Profiler"):
  * the simulator records one span 'step' (cat 'sim') per timeline update on its loop thread, args sim_t (seconds
    after the update) and phase: 'mission' while the robot is out, absent for the pass; spans on the same thread inside
    a step are its breakdown (inclusive: 'app_update' contains the writer callbacks that ran inside it);
  * pass boundaries are marks 'pass_start' / 'pass_end' (cat 'sim') with args pass_id. The robot sent after a pass
    belongs to it: the pass's window runs on to the last mission step before anything else happens;
  * cross-process delays are counters of cat 'latency' with args {'ms': value}.
"""
from __future__ import annotations

import bisect
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from portal_core.profiling import LATENCY, TRACE_SUFFIX

STEP = 'step'
# Recordings made before 2026-12-23 name a mission update 'mission_step' and carry no sim_t on it.
MISSION_STEP_BEFORE_2026_12_23 = 'mission_step'
PASS, MISSION = 'pass', 'mission'
PASS_START, PASS_END = 'pass_start', 'pass_end'


def step_phase(e: dict) -> str | None:
    """PASS or MISSION for a simulator update span, None for any other event."""
    if e.get('ph') != 'X' or e.get('cat') != 'sim':
        return None
    if e['name'] == MISSION_STEP_BEFORE_2026_12_23:
        return MISSION
    if e['name'] == STEP:
        return MISSION if (e.get('args') or {}).get('phase') == MISSION else PASS
    return None


def load_session(directory: Path) -> dict:
    """All chunks of a session directory: events (merged, sorted by ts) and per-process chunk metadata."""
    directory = Path(directory)
    files = sorted(directory.glob(f'*{TRACE_SUFFIX}'))
    if not files:
        raise FileNotFoundError(f'{directory}: no *{TRACE_SUFFIX} chunks')
    events, meta, procs = [], {}, {}
    for f in files:
        data = json.loads(f.read_text(encoding='utf-8'))
        od = data.get('otherData') or {}
        pid = od.get('pid')
        m = meta.setdefault(pid, dict(process=od.get('process'), pid=pid, chunks=0, recorded=0, dropped=0))
        m['chunks'] += 1
        m['recorded'], m['dropped'] = max(m['recorded'], od.get('recorded', 0)), max(m['dropped'], od.get('dropped', 0))
        for k in ('span_overhead_ns', 'gpu_sampler', 'process_sampler', 'platform', 'python', 'cpu_count', 'argv'):
            if k in od:
                m[k] = od[k]
        for e in data['traceEvents']:
            if e.get('ph') == 'M':
                if e['name'] == 'process_name':
                    procs[e['pid']] = e['args']['name']
                continue
            events.append(e)
    events.sort(key=lambda e: e['ts'])
    for pid, name in procs.items():
        meta.setdefault(pid, dict(process=name, pid=pid, chunks=0, recorded=0, dropped=0))['process'] = name
    return dict(session=directory.name, events=events, processes=meta, files=[f.name for f in files])


def process_name(session: dict, pid) -> str:
    m = session['processes'].get(pid)
    return (m or {}).get('process') or str(pid)


def pass_windows(events: list[dict]) -> dict[str, tuple[float, float | None]]:
    """pass_id -> (start ts, end ts or None if the pass had not ended when the session stopped), in Unix µs.

    A robot sent after the pass is part of it: the end moves on over the mission steps that follow the pass_end, up to
    the next pass_start or pass update. Events must be in time order (load_session sorts them)."""
    out: dict[str, list] = {}
    open_after = None                                    # the pass whose mission may still follow
    for e in events:
        if e.get('ph') == 'i' and e.get('cat') == 'sim' and e['name'] in (PASS_START, PASS_END):
            pid = (e.get('args') or {}).get('pass_id')
            if pid is None:
                continue
            w = out.setdefault(pid, [None, None])
            w[0 if e['name'] == PASS_START else 1] = e['ts']
            open_after = pid if e['name'] == PASS_END else None
            continue
        phase = step_phase(e)
        if open_after is not None and phase == MISSION:
            out[open_after][1] = max(out[open_after][1], e['ts'] + e['dur'])
        elif phase == PASS:
            open_after = None
    return {k: (v[0], v[1]) for k, v in out.items() if v[0] is not None}


def window_events(events: list[dict], window: tuple[float, float | None] | None) -> list[dict]:
    """Events whose start lies in [t0, t1] (t1 None = to the end)."""
    if window is None:
        return events
    t0, t1 = window
    return [e for e in events if e['ts'] >= t0 and (t1 is None or e['ts'] <= t1)]


def stats(values) -> dict:
    a = np.asarray(list(values), float)
    if not a.size:
        return dict(count=0)
    return dict(count=int(a.size), total=round(float(a.sum()), 3), mean=round(float(a.mean()), 3),
                p50=round(float(np.percentile(a, 50)), 3), p95=round(float(np.percentile(a, 95)), 3),
                p99=round(float(np.percentile(a, 99)), 3), max=round(float(a.max()), 3))


def span_stats(session: dict, events: list[dict]) -> dict[str, dict[str, dict]]:
    """process -> span name -> stats of durations (ms)."""
    acc: dict = defaultdict(lambda: defaultdict(list))
    for e in events:
        if e.get('ph') == 'X':
            acc[process_name(session, e['pid'])][e['name']].append(e['dur'] / 1e3)
    return {p: {n: stats(v) for n, v in sorted(d.items())} for p, d in sorted(acc.items())}


def latency_stats(session: dict, events: list[dict]) -> dict[str, dict[str, dict]]:
    """process -> latency name -> stats (ms)."""
    acc: dict = defaultdict(lambda: defaultdict(list))
    for e in events:
        if e.get('ph') == 'C' and e.get('cat') == LATENCY:
            acc[process_name(session, e['pid'])][e['name']].append(e['args']['ms'])
    return {p: {n: stats(v) for n, v in sorted(d.items())} for p, d in sorted(acc.items())}


def counter_stats(session: dict, events: list[dict]) -> dict[str, dict[str, dict[str, dict]]]:
    """process -> counter name -> series -> min / mean / max (latency samples excluded)."""
    acc: dict = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))
    for e in events:
        if e.get('ph') == 'C' and e.get('cat') != LATENCY:
            for k, v in (e.get('args') or {}).items():
                acc[process_name(session, e['pid'])][e['name']][k].append(float(v))
    return {p: {n: {k: dict(count=len(v), min=round(min(v), 3), mean=round(float(np.mean(v)), 3), max=round(max(v), 3))
                    for k, v in sorted(s.items())} for n, s in sorted(d.items())} for p, d in sorted(acc.items())}


def step_rows(events: list[dict]) -> list[dict]:
    """One row per simulator update (time order): ts (µs), dur_ms, sim_t, flush, phase (PASS or MISSION), and children =
    inclusive ms per span name recorded on the same thread inside the step."""
    steps = sorted((e for e in events if step_phase(e)), key=lambda e: e['ts'])
    if not steps:
        return []
    by_thread = defaultdict(list)
    for e in events:
        if e.get('ph') == 'X' and not step_phase(e):
            by_thread[(e['pid'], e['tid'])].append(e)
    starts = {}
    for key, lst in by_thread.items():
        lst.sort(key=lambda e: e['ts'])
        starts[key] = [e['ts'] for e in lst]
    rows = []
    for s in steps:
        t0, t1 = s['ts'], s['ts'] + s['dur']
        children = defaultdict(float)
        key = (s['pid'], s['tid'])
        lst = by_thread.get(key, [])
        for c in lst[bisect.bisect_left(starts.get(key, []), t0):]:
            if c['ts'] > t1:
                break
            if c['ts'] >= t0 and c['ts'] + c['dur'] <= t1 + 1e-3:
                children[c['name']] += c['dur'] / 1e3
        a = s.get('args') or {}
        rows.append(dict(ts=s['ts'], dur_ms=s['dur'] / 1e3, sim_t=a.get('sim_t'), flush=bool(a.get('flush')),
                         phase=step_phase(s), children=dict(children)))
    return rows


def step_series(rows: list[dict], t0_us: float) -> dict:
    """Per-update series for the viewer's history chart: end time (s after t0_us), duration, sim time and the
    live_stats.STACK_KEYS parts of every non-flush update (same split as the live 性能 page)."""
    from portal_core.profiling.live_stats import STACK_KEYS, step_stack
    rows = [r for r in rows if not r['flush']]
    stacks = [step_stack(r['dur_ms'], r['children']) for r in rows]
    return dict(t_s=[round((r['ts'] + r['dur_ms'] * 1e3 - t0_us) / 1e6, 6) for r in rows],
                ms=[round(r['dur_ms'], 3) for r in rows], sim_t=[r['sim_t'] for r in rows], phase=[r['phase'] for r in rows],
                stack={k: [s[k] for s in stacks] for k in STACK_KEYS},
                stack_mean_ms={k: round(sum(s[k] for s in stacks) / len(stacks), 3) if stacks else 0.0 for k in STACK_KEYS})


def pass_detail(session: dict, pass_id: str | None = None, *, slowest: int = 10) -> dict:
    """Summary plus the full per-update series of one pass (or of the whole session), for the history view."""
    summary = summarise(session, pass_id=pass_id, slowest=slowest)
    ev = window_events(session['events'], tuple(summary['window_us']) if summary['window_us'] else None)
    t0 = summary['window_us'][0] if summary['window_us'] else (ev[0]['ts'] if ev else 0.0)
    t_end = (summary['window_us'][1] if summary['window_us'] and summary['window_us'][1] is not None
             else max((e['ts'] + e.get('dur', 0) for e in ev), default=t0))
    from portal_core.profiling.live_stats import latency_segments
    merged = {}
    for d in summary['latency'].values():                # the gateway records them; one process in practice
        merged.update(d)
    return dict(summary=summary, t0_us=t0, duration_s=round((t_end - t0) / 1e6, 3),
                series=step_series(step_rows(ev), t0), segments=latency_segments(merged))


def windowed_trace(session: dict, pass_id: str | None = None) -> dict:
    """merged_trace restricted to one pass window (metadata kept)."""
    tr = merged_trace(session)
    if pass_id is None:
        return tr
    windows = pass_windows(session['events'])
    if pass_id not in windows:
        raise KeyError(f'{pass_id}: no pass_start mark in session {session["session"]}')
    meta = [e for e in tr['traceEvents'] if e.get('ph') == 'M']
    tr['traceEvents'] = meta + window_events(session['events'], windows[pass_id])
    tr['otherData'] = dict(tr['otherData'], pass_id=pass_id)
    return tr


def step_breakdown(rows: list[dict], *, slowest: int = 10) -> dict | None:
    """Simulator per-update breakdown of step_rows of one phase: the updates and the spans nested in them.

    Returns None when there is no row. rtf_wall = sim time advanced / wall from the first step start to the last
    step end (pacing, control and pauses included); rtf_steps = sim time / summed step wall (loop work only). Both are
    None when the rows carry no sim_t (a mission recorded before 2026-12-23)."""
    if not rows:
        return None
    steps = rows
    n = len(rows)
    names = sorted({k for r in rows for k in r['children']})
    mean = {k: round(sum(r['children'].get(k, 0.0) for r in rows) / n, 3) for k in names}
    sims = [r['sim_t'] for r in rows if r['sim_t'] is not None]
    wall_span_s = (steps[-1]['ts'] + steps[-1]['dur_ms'] * 1e3 - steps[0]['ts']) / 1e6
    step_wall_s = sum(r['dur_ms'] for r in rows) / 1e3
    sim_adv = (max(sims) - min(sims)) if len(sims) >= 2 else None
    # sim time advanced between the first and the last step equals (n - 1) updates; scale the wall accordingly
    per = (n - 1) / n if n > 1 else 1.0
    top = sorted(rows, key=lambda r: -r['dur_ms'])[:slowest]
    return dict(steps=n, step_ms=stats(r['dur_ms'] for r in rows), mean_ms_per_step=mean,
                unaccounted_ms_per_step=round(stats(r['dur_ms'] for r in rows)['mean'] - sum(
                    v for k, v in mean.items() if k in TOP_LEVEL_STEP_CHILDREN), 3),
                sim_s=None if sim_adv is None else round(sim_adv, 4),
                rtf_wall=None if not sim_adv or wall_span_s <= 0 else round(sim_adv / wall_span_s, 4),
                rtf_steps=None if not sim_adv or step_wall_s <= 0 else round(sim_adv / (step_wall_s * per), 4),
                slowest=[dict(ts=r['ts'], dur_ms=round(r['dur_ms'], 3), sim_t=r['sim_t'],
                              children={k: round(v, 3) for k, v in sorted(r['children'].items(), key=lambda kv: -kv[1])})
                         for r in top])


# Spans the simulator loop records directly inside 'step' (not nested in another one); their sum vs the step duration
# gives the unaccounted loop time. Nested spans (writer callbacks inside app_update) are reported but not summed.
TOP_LEVEL_STEP_CHILDREN = ('pose', 'app_update', 'capture_check', 'presentation.grab')


def summarise(session: dict, *, pass_id: str | None = None, slowest: int = 10) -> dict:
    windows = pass_windows(session['events'])
    window = None
    if pass_id is not None:
        if pass_id not in windows:
            raise KeyError(f'{pass_id}: no pass_start mark in session {session["session"]} (passes: {sorted(windows)})')
        window = windows[pass_id]
    ev = window_events(session['events'], window)
    rows = step_rows(ev)
    return dict(session=session['session'], pass_id=pass_id,
                window_us=None if window is None else list(window), passes={k: list(v) for k, v in windows.items()},
                processes=list(session['processes'].values()), events=len(ev),
                spans=span_stats(session, ev), latency=latency_stats(session, ev), counters=counter_stats(session, ev),
                sim=step_breakdown([r for r in rows if r['phase'] == PASS], slowest=slowest),
                mission=step_breakdown([r for r in rows if r['phase'] == MISSION], slowest=slowest))


def merged_trace(session: dict) -> dict:
    """One Chrome trace of every process of the session (metadata rebuilt from the chunk headers)."""
    meta = [dict(ph='M', name='process_name', pid=pid, tid=0, args=dict(name=m['process']))
            for pid, m in session['processes'].items() if pid is not None]
    return dict(traceEvents=meta + session['events'], displayTimeUnit='ms',
                otherData=dict(session=session['session'], files=session['files']))


def loop_timing_check(summary: dict, loop_timing: dict) -> dict | None:
    """Profiler mean app_update per step vs the manifest's capture_diagnostics.loop_timing of the same pass."""
    sim = summary.get('sim')
    if not sim or not loop_timing or 'app_update' not in sim['mean_ms_per_step']:
        return None
    prof = sim['mean_ms_per_step']['app_update']
    man = loop_timing.get('app_update_ms_per_update')
    if not man:
        return None
    return dict(profiler_app_update_ms=prof, manifest_app_update_ms=man,
                relative_difference=round(abs(prof - man) / man, 4), profiler_steps=sim['steps'],
                manifest_updates=loop_timing.get('updates'))


# ---- comparison and Markdown -----------------------------------------------------------------------------------------
def _fmt(v, nd=2) -> str:
    return '—' if v is None else (f'{v:.{nd}f}' if isinstance(v, float) else str(v))


def _delta(a, b) -> str:
    if a is None or b is None:
        return '—'
    d = b - a
    rel = f' ({d / a * 100:+.0f} %)' if a else ''
    return f'{d:+.2f}{rel}'


def compare(a: dict, b: dict) -> dict:
    """Side-by-side of two summaries: span p50/p95, latency p50/p95, sim RTF and step time, GPU memory peak."""
    rows = []
    for kind in ('spans', 'latency'):
        procs = sorted(set(a[kind]) | set(b[kind]))
        for p in procs:
            names = sorted(set(a[kind].get(p, {})) | set(b[kind].get(p, {})))
            for n in names:
                sa, sb = a[kind].get(p, {}).get(n, {}), b[kind].get(p, {}).get(n, {})
                rows.append(dict(kind=kind, process=p, name=n, a_count=sa.get('count', 0), b_count=sb.get('count', 0),
                                 a_p50=sa.get('p50'), b_p50=sb.get('p50'), a_p95=sa.get('p95'), b_p95=sb.get('p95')))
    sim = {}
    for k in ('rtf_wall', 'rtf_steps'):
        sim[k] = ((a.get('sim') or {}).get(k), (b.get('sim') or {}).get(k))
    sim['step_ms_p50'] = (((a.get('sim') or {}).get('step_ms') or {}).get('p50'), ((b.get('sim') or {}).get('step_ms') or {}).get('p50'))
    sim['step_ms_p95'] = (((a.get('sim') or {}).get('step_ms') or {}).get('p95'), ((b.get('sim') or {}).get('step_ms') or {}).get('p95'))
    gpu = {}
    for label, s in (('a', a), ('b', b)):
        for p, cs in s['counters'].items():
            for n, series in cs.items():
                if n.startswith('gpu') and 'memory_used_mib' in series:
                    gpu.setdefault(n, {})[label] = series['memory_used_mib']['max']
    return dict(a=dict(session=a['session'], pass_id=a['pass_id']), b=dict(session=b['session'], pass_id=b['pass_id']),
                rows=rows, sim=sim, gpu_memory_peak_mib=gpu)


def _loop_markdown(title: str, sim: dict | None) -> list[str]:
    if not sim:
        return []
    out = ['', f'## {title}', '',
           f"- steps {sim['steps']}, sim time {_fmt(sim['sim_s'], 3)} s; **RTF {_fmt(sim['rtf_wall'], 3)}** "
           f"(wall incl. pacing / control), {_fmt(sim['rtf_steps'], 3)} (loop work only)",
           f"- step ms: p50 {_fmt(sim['step_ms'].get('p50'))}, p95 {_fmt(sim['step_ms'].get('p95'))}, "
           f"max {_fmt(sim['step_ms'].get('max'))}; unaccounted {_fmt(sim['unaccounted_ms_per_step'])} ms per step", '',
           '| span (inclusive) | mean ms per step |', '|---|---|']
    out += [f'| {k} | {_fmt(v, 3)} |' for k, v in sorted(sim['mean_ms_per_step'].items(), key=lambda kv: -kv[1])]
    out += ['', f"### Slowest {len(sim['slowest'])} updates", '', '| sim t (s) | step ms | largest parts |', '|---|---|---|']
    for r in sim['slowest']:
        parts = ', '.join(f'{k} {v:.1f}' for k, v in list(r['children'].items())[:4])
        out.append(f"| {_fmt(r['sim_t'], 3)} | {_fmt(r['dur_ms'], 1)} | {parts} |")
    return out


def markdown(summary: dict, *, check: dict | None = None) -> str:
    s = summary
    title = f"{s['session']}" + (f" · {s['pass_id']}" if s['pass_id'] else ' · whole session')
    out = [f'# Profile {title}', '',
           'Measured on this machine; machine-specific (not Orin/Thor figures). Times in ms.', '']
    out += ['## Processes', '', '| process | pid | chunks | events recorded | dropped | span overhead (ns) | GPU sampler | process sampler |',
            '|---|---|---|---|---|---|---|---|']
    for m in s['processes']:
        out.append(f"| {m.get('process')} | {m.get('pid')} | {m.get('chunks')} | {m.get('recorded')} | {m.get('dropped')} | "
                   f"{_fmt(m.get('span_overhead_ns'), 0)} | {m.get('gpu_sampler', '—')} | {m.get('process_sampler', '—')} |")
    out += _loop_markdown('Simulator loop (per timeline update)', s.get('sim'))
    out += _loop_markdown('Robot mission (per timeline update while the robot is out)', s.get('mission'))
    if check:
        out += ['', '## Cross-check with the manifest', '',
                f"app_update per update: profiler {check['profiler_app_update_ms']:.3f} ms vs manifest loop_timing "
                f"{check['manifest_app_update_ms']:.3f} ms (difference {check['relative_difference'] * 100:.2f} %; "
                f"{check['profiler_steps']} profiled steps, {check['manifest_updates']} manifest updates)"]
    if any(s['latency'].values()):
        out += ['', '## End-to-end latency (wall clock, same machine)', '',
                '| process | path | n | p50 | p95 | p99 | max |', '|---|---|---|---|---|---|---|']
        for p, d in s['latency'].items():
            for n, st in d.items():
                out.append(f"| {p} | {n} | {st['count']} | {_fmt(st.get('p50'))} | {_fmt(st.get('p95'))} | "
                           f"{_fmt(st.get('p99'))} | {_fmt(st.get('max'))} |")
    out += ['', '## Spans', '', '| process | span | n | p50 | p95 | max | total |', '|---|---|---|---|---|---|---|']
    for p, d in s['spans'].items():
        for n, st in sorted(d.items(), key=lambda kv: -kv[1].get('total', 0)):
            out.append(f"| {p} | {n} | {st['count']} | {_fmt(st.get('p50'))} | {_fmt(st.get('p95'))} | "
                       f"{_fmt(st.get('max'))} | {_fmt(st.get('total'), 1)} |")
    if any(s['counters'].values()):
        out += ['', '## Counters', '', '| process | counter | series | min | mean | max |', '|---|---|---|---|---|---|']
        for p, d in s['counters'].items():
            for n, series in d.items():
                for k, st in series.items():
                    out.append(f"| {p} | {n} | {k} | {_fmt(st['min'], 1)} | {_fmt(st['mean'], 1)} | {_fmt(st['max'], 1)} |")
    return '\n'.join(out) + '\n'


def compare_markdown(c: dict) -> str:
    a, b = c['a'], c['b']
    out = [f"# Profile comparison: A {a['session']} {a['pass_id'] or ''} vs B {b['session']} {b['pass_id'] or ''}", '',
           'Like-for-like only (same pass settings); machine-specific. Δ = B − A.', '',
           '| metric | A | B | Δ |', '|---|---|---|---|']
    for k, (va, vb) in c['sim'].items():
        out.append(f'| sim {k} | {_fmt(va, 3)} | {_fmt(vb, 3)} | {_delta(va, vb)} |')
    for n, d in sorted(c['gpu_memory_peak_mib'].items()):
        out.append(f"| {n} memory peak MiB | {_fmt(d.get('a'), 0)} | {_fmt(d.get('b'), 0)} | {_delta(d.get('a'), d.get('b'))} |")
    out += ['', '| kind | process | name | n A / B | p50 A | p50 B | Δ p50 | p95 A | p95 B | Δ p95 |',
            '|---|---|---|---|---|---|---|---|---|---|']
    for r in c['rows']:
        out.append(f"| {r['kind']} | {r['process']} | {r['name']} | {r['a_count']} / {r['b_count']} | {_fmt(r['a_p50'])} | "
                   f"{_fmt(r['b_p50'])} | {_delta(r['a_p50'], r['b_p50'])} | {_fmt(r['a_p95'])} | {_fmt(r['b_p95'])} | "
                   f"{_delta(r['a_p95'], r['b_p95'])} |")
    return '\n'.join(out) + '\n'
