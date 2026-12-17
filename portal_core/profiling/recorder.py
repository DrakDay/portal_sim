"""Opt-in timeline profiler shared by sim/ and backend/ (runtime.profiling; default off). Pure stdlib, no Isaac.

One Profiler per process records
  * spans      named wall-time intervals (Chrome trace 'X'), nested per thread: `with prof.span('app_update'):`
  * intervals  spans whose start was taken elsewhere (queue waits): prof.interval('fusion.queue_wait', t0_ns)
  * latencies  cross-process delays in ms computed from wall-clock stamps carried by the messages (Chrome 'C',
               cat 'latency'), e.g. simulator publish -> gateway receive
  * counters   gauges (GPU memory, process CPU / RSS, queue depths; Chrome 'C')
  * marks      instants (pass start / end; Chrome 'i')
into a bounded in-memory ring (oldest dropped and counted). A ProfileSession flushes the ring to
<output_dir>/<session>/<process>-<pid>-<seq>.trace.json every flush_interval_s and at close, so a killed process loses
at most one interval. Timestamps are perf_counter_ns anchored once to time.time_ns, written as absolute Unix
microseconds: traces of processes on the same machine line up without a clock exchange. Perfetto
(ui.perfetto.dev) and chrome://tracing open each chunk; tools/profile_report.py merges a session and summarises it.

Disabled (the default) the module-level profiler is a NullProfiler: span() returns one shared no-op object, nothing is
recorded, no thread or file is created. Importing this module has no side effects.
"""
from __future__ import annotations

import atexit
import json
import logging
import os
import platform
import re
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

logger = logging.getLogger(__name__)

TRACE_SUFFIX = '.trace.json'
FORMAT = 'portal_sim.profile/1'
LATENCY = 'latency'                 # counter category of cross-process delay samples (ms)
SESSION_NAME = re.compile(r'[A-Za-z0-9_-]+')


class _NullSpan:
    __slots__ = ()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def set(self, **args) -> None:
        pass


_NULL_SPAN = _NullSpan()


class NullProfiler:
    """Profiling off: every call is a no-op (same interface as Profiler)."""

    enabled = False

    def span(self, name: str, cat: str = '', **args):
        return _NULL_SPAN

    def now_ns(self) -> int:
        return 0

    def interval(self, name: str, t0_ns: int, t1_ns: int | None = None, cat: str = '', **args) -> None:
        pass

    def latency(self, name: str, ms: float, cat: str = LATENCY) -> None:
        pass

    def latency_since_wall(self, name: str, wall_s, now_wall_s: float | None = None) -> None:
        pass

    def counter(self, name: str, values: dict, cat: str = '') -> None:
        pass

    def mark(self, name: str, cat: str = '', **args) -> None:
        pass


NULL = NullProfiler()


class _Span:
    __slots__ = ('p', 'name', 'cat', 'args', 't0')

    def __init__(self, p, name, cat, args):
        self.p, self.name, self.cat, self.args = p, name, cat, args

    def __enter__(self):
        self.t0 = self.p.clock_ns()
        return self

    def __exit__(self, exc_type, exc, tb):
        t1 = self.p.clock_ns()
        if exc_type is not None:
            self.args = dict(self.args or {}, error=exc_type.__name__)
        self.p._record('X', self.name, self.cat, self.t0, t1 - self.t0, self.args)
        return False

    def set(self, **args) -> None:
        """Attach arguments known only inside the span (counts, sizes)."""
        self.args = dict(self.args or {}, **args)


class Profiler:
    """Thread-safe event recorder of one process. clock_ns / wall_ns are injectable for deterministic tests."""

    enabled = True

    def __init__(self, process: str, *, capacity: int, clock_ns=time.perf_counter_ns, wall_ns=time.time_ns,
                 pid: int | None = None):
        if capacity < 1:
            raise ValueError('Profiler: capacity must be >= 1')
        self.process, self.capacity = process, int(capacity)
        self.clock_ns, self.wall_ns = clock_ns, wall_ns
        self.pid = os.getpid() if pid is None else int(pid)
        self.perf0, self.wall0 = clock_ns(), wall_ns()      # one anchor: perf domain -> Unix time
        self.events: deque = deque()
        self.lock = threading.Lock()
        self.dropped = 0
        self.recorded = 0
        self.threads: dict[int, str] = {}
        self.listeners: list = []
        self.listener_errors = 0

    def add_listener(self, fn) -> None:
        """fn(event tuple) is called on the recording thread after each event (portal_core/profiling/live_stats.py LiveStats).
        It must be cheap; an exception is counted (listener_errors) and never reaches the profiled code."""
        self.listeners = [*self.listeners, fn]

    # ---- recording -----------------------------------------------------------------------------------------------
    def _record(self, ph: str, name: str, cat: str, t_ns: int, dur_ns: int, args) -> None:
        tid = threading.get_ident()
        if tid not in self.threads:
            self.threads[tid] = threading.current_thread().name
        ev = (ph, name, cat, t_ns, dur_ns, tid, args)
        with self.lock:
            if len(self.events) >= self.capacity:
                self.events.popleft()
                self.dropped += 1
            self.events.append(ev)
            self.recorded += 1
        for fn in self.listeners:
            try:
                fn(ev)
            except Exception:  # noqa: BLE001 - a display listener must never disturb the profiled process
                self.listener_errors += 1

    def now_ns(self) -> int:
        return self.clock_ns()

    def span(self, name: str, cat: str = '', **args) -> _Span:
        return _Span(self, name, cat, args or None)

    def interval(self, name: str, t0_ns: int, t1_ns: int | None = None, cat: str = '', **args) -> None:
        """A span whose start (now_ns() earlier, possibly on another thread) is known; recorded on this thread."""
        t1 = self.clock_ns() if t1_ns is None else t1_ns
        self._record('X', name, cat, int(t0_ns), max(0, int(t1) - int(t0_ns)), args or None)

    def latency(self, name: str, ms: float, cat: str = LATENCY) -> None:
        self._record('C', name, cat, self.clock_ns(), 0, {'ms': float(ms)})

    def latency_since_wall(self, name: str, wall_s, now_wall_s: float | None = None) -> None:
        """Delay from a wall-clock stamp (time.time() of another process on this machine) to now; None is ignored."""
        if wall_s is None:
            return
        now = time.time() if now_wall_s is None else now_wall_s
        self.latency(name, (now - float(wall_s)) * 1e3)

    def counter(self, name: str, values: dict, cat: str = '') -> None:
        self._record('C', name, cat, self.clock_ns(), 0, {k: float(v) for k, v in values.items()})

    def mark(self, name: str, cat: str = '', **args) -> None:
        self._record('i', name, cat, self.clock_ns(), 0, args or None)

    # ---- output --------------------------------------------------------------------------------------------------
    def drain(self) -> list[tuple]:
        with self.lock:
            out = list(self.events)
            self.events.clear()
        return out

    def ts_us(self, t_ns: int) -> float:
        """Perf-domain nanoseconds -> absolute Unix microseconds (the trace time axis)."""
        return (self.wall0 + (t_ns - self.perf0)) / 1e3

    def trace_events(self, events: list[tuple]) -> list[dict]:
        out = [dict(ph='M', name='process_name', pid=self.pid, tid=0, args=dict(name=self.process))]
        out += [dict(ph='M', name='thread_name', pid=self.pid, tid=tid, args=dict(name=name))
                for tid, name in sorted(self.threads.items())]
        for ph, name, cat, t_ns, dur_ns, tid, args in events:
            e = dict(ph=ph, name=name, cat=cat or 'default', ts=self.ts_us(t_ns), pid=self.pid, tid=tid)
            if ph == 'X':
                e['dur'] = dur_ns / 1e3
            elif ph == 'i':
                e['s'] = 't'
            if args:
                e['args'] = args
            out.append(e)
        return out


def measure_span_overhead_ns(n: int = 2000) -> float:
    """Mean cost of one recorded span on this machine (measured, recorded in every chunk; never assumed)."""
    p = Profiler('overhead', capacity=n + 1)
    t0 = time.perf_counter_ns()
    for _ in range(n):
        with p.span('x'):
            pass
    return (time.perf_counter_ns() - t0) / n


def parse_nvidia_smi_line(line: str) -> dict | None:
    """'0, 5123, 16303, 87' (index, memory.used MiB, memory.total MiB, utilization.gpu %) -> dict, or None."""
    parts = [p.strip() for p in line.split(',')]
    if len(parts) != 4:
        return None
    try:
        index, used, total, util = int(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
    except ValueError:
        return None
    return dict(index=index, memory_used_mib=used, memory_total_mib=total, util_pct=util)


class _Sampler:
    def __init__(self):
        self.status: str = 'off'
        self.stop = threading.Event()
        self.thread: threading.Thread | None = None

    def close(self) -> None:
        self.stop.set()
        if self.thread is not None:
            self.thread.join(2.0)


class GpuSampler(_Sampler):
    """One long-running `<command> --query-gpu=... -lms <period>` child; each output line becomes a counter."""

    QUERY = '--query-gpu=index,memory.used,memory.total,utilization.gpu'

    def __init__(self, prof: Profiler, command: str, hz: float, popen=subprocess.Popen):
        super().__init__()
        self.prof, self.proc = prof, None
        if hz <= 0:
            return
        period_ms = max(1, int(round(1e3 / hz)))
        try:
            self.proc = popen([command, self.QUERY, '--format=csv,noheader,nounits', '-lms', str(period_ms)],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL, text=True,
                              encoding='utf-8', errors='replace')
        except OSError as exc:
            self.status = f'unavailable: {type(exc).__name__}: {exc}'
            logger.info('profiling: GPU sampler %s', self.status)
            return
        self.status = f'{command} every {period_ms} ms'
        self.thread = threading.Thread(target=self._run, daemon=True, name='profile-gpu')
        self.thread.start()

    def _run(self) -> None:
        for line in self.proc.stdout:
            if self.stop.is_set():
                break
            s = parse_nvidia_smi_line(line)
            if s is not None:
                self.prof.counter(f"gpu{s['index']}", dict(memory_used_mib=s['memory_used_mib'], util_pct=s['util_pct']),
                                  cat='gpu')
        if not self.stop.is_set():
            self.status += ' (ended)'

    def close(self) -> None:
        self.stop.set()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
        super().close()


class ProcessSampler(_Sampler):
    """CPU % (of one core) and resident memory of this process via psutil, when installed."""

    def __init__(self, prof: Profiler, hz: float):
        super().__init__()
        if hz <= 0:
            return
        try:
            import psutil
        except ImportError:
            self.status = 'unavailable: psutil not installed'
            return
        self.prof, self.period, self.p = prof, 1.0 / hz, psutil.Process()
        self.p.cpu_percent(None)
        self.status = f'psutil every {self.period:.3g} s'
        self.thread = threading.Thread(target=self._run, daemon=True, name='profile-process')
        self.thread.start()

    def _run(self) -> None:
        while not self.stop.wait(self.period):
            try:
                self.prof.counter('process', dict(cpu_pct=self.p.cpu_percent(None),
                                                  rss_mib=self.p.memory_info().rss / 2 ** 20,
                                                  threads=self.p.num_threads()), cat='process')
            except Exception as exc:  # noqa: BLE001 - a sampling failure must never touch the profiled process
                self.status = f'failed: {type(exc).__name__}: {exc}'
                return


class ProfileSession:
    """Profiler + periodic chunk writer + samplers of one process. close() is idempotent and registered at exit."""

    def __init__(self, process: str, out_dir: Path, settings, *, session: str, popen=subprocess.Popen,
                 start_threads: bool = True):
        if not SESSION_NAME.fullmatch(session):
            raise ValueError(f'runtime.profiling.session: invalid name {session!r} (letters, digits, _ and - only)')
        self.process, self.session, self.settings = process, session, settings
        self.dir = Path(out_dir) / session
        self.dir.mkdir(parents=True, exist_ok=True)
        self.prof = Profiler(process, capacity=settings.capacity_events)
        self.overhead_ns = measure_span_overhead_ns()
        self.seq = 0
        self.closed = False
        self.write_lock = threading.Lock()
        self.stop = threading.Event()
        self.gpu = GpuSampler(self.prof, settings.gpu_command, settings.gpu_sample_hz if start_threads else 0, popen=popen)
        self.proc_sampler = ProcessSampler(self.prof, settings.process_sample_hz if start_threads else 0)
        self.flusher = None
        if start_threads:
            self.flusher = threading.Thread(target=self._flush_loop, daemon=True, name='profile-flush')
            self.flusher.start()
        atexit.register(self.close)

    def _flush_loop(self) -> None:
        while not self.stop.wait(self.settings.flush_interval_s):
            try:
                self.flush()
            except Exception:  # noqa: BLE001 - profiling must never stop the profiled process
                logger.exception('profiling: chunk write failed')

    def other_data(self) -> dict:
        return dict(format=FORMAT, process=self.process, pid=self.prof.pid, session=self.session, chunk=self.seq,
                    wall0_ns=self.prof.wall0, recorded=self.prof.recorded, dropped=self.prof.dropped,
                    listener_errors=self.prof.listener_errors,
                    capacity_events=self.prof.capacity, span_overhead_ns=round(self.overhead_ns, 1),
                    gpu_sampler=self.gpu.status, process_sampler=self.proc_sampler.status,
                    platform=platform.platform(), python=sys.version.split()[0], cpu_count=os.cpu_count(),
                    argv=list(sys.argv), written_utc=datetime.now(timezone.utc).isoformat(timespec='seconds'))

    def flush(self) -> Path | None:
        """Write the events recorded since the last flush as the next chunk (none recorded: nothing written)."""
        with self.write_lock:
            events = self.prof.drain()
            if not events:
                return None
            self.seq += 1
            path = self.dir / f'{self.process}-{self.prof.pid}-{self.seq:04d}{TRACE_SUFFIX}'
            data = dict(traceEvents=self.prof.trace_events(events), displayTimeUnit='ms', otherData=self.other_data())
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(data), encoding='utf-8')
            os.replace(tmp, path)
            return path

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.stop.set()
        self.gpu.close()
        self.proc_sampler.close()
        if self.flusher is not None:
            self.flusher.join(2.0)
        try:
            self.flush()
        except Exception:  # noqa: BLE001
            logger.exception('profiling: final chunk write failed')
        if _current is self.prof:
            install(NULL)
        logger.info('profiling: %s wrote %d chunk(s) to %s (%d events, %d dropped)', self.process, self.seq, self.dir,
                    self.prof.recorded, self.prof.dropped)


_current: Profiler | NullProfiler = NULL
_session: ProfileSession | None = None


def get() -> Profiler | NullProfiler:
    """The process profiler (NullProfiler unless a session was started)."""
    return _current


def install(prof: Profiler | NullProfiler) -> Profiler | NullProfiler:
    """Replace the process profiler; returns the previous one (tests)."""
    global _current
    previous, _current = _current, prof
    return previous


def default_session_name() -> str:
    return datetime.now().strftime('%Y%m%d_%H%M%S')


def start(process: str, settings, out_root: Path, *, session: str | None = None, **kw) -> ProfileSession | None:
    """Start profiling this process when settings.enabled (runtime.profiling); returns None otherwise.

    out_root: settings.output_dir already resolved through ResourceRoots.writable."""
    global _session
    if not settings.enabled:
        return None
    if _session is not None and not _session.closed:
        raise RuntimeError('profiling already started in this process')
    name = session or settings.session or default_session_name()
    _session = ProfileSession(process, out_root, settings, session=name, **kw)
    install(_session.prof)
    logger.info('profiling: %s -> %s (span overhead %.0f ns, GPU %s, process %s)', process, _session.dir,
                _session.overhead_ns, _session.gpu.status, _session.proc_sampler.status)
    return _session


def current_session() -> ProfileSession | None:
    return _session if _session is not None and not _session.closed else None


def start_from_config(process: str, config, *, session: str | None = None, **kw) -> ProfileSession | None:
    """start() with runtime.profiling of a loaded Config; the output directory goes through ResourceRoots.writable."""
    settings = config.runtime.profiling
    if not settings.enabled:
        return None
    return start(process, settings, config.resources.writable(settings.output_dir), session=session, **kw)


def child_environment(environ, session: ProfileSession | None) -> dict | None:
    """Environment for a child process (the simulator the gateway launches) that profiles into the same session;
    None when this process is not profiling (the child inherits the environment unchanged)."""
    if session is None:
        return None
    return dict(environ, PORTAL_SIM_PROFILING_ENABLED='1', PORTAL_SIM_PROFILING_SESSION=session.session)
