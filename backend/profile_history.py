"""Saved profiler sessions for the viewer's 性能 page history (2026-12-16, user: B2). Read-only on
runtime.profiling.output_dir: lists sessions and their passes, and serves one pass's statistics, the comparison of two
passes and the merged trace, all computed by portal_core/profiling/analysis.py (the viewer only draws them).

Session names are validated (profiling.SESSION_NAME) and resolved strictly inside the profiles directory. Loaded
sessions are cached by their chunk files' names, sizes and modification times, so a session still being recorded is
reloaded when it grows. The list keeps its row of every session under the same key: reading them all takes seconds.
"""
from __future__ import annotations

import logging
import threading
from pathlib import Path

from portal_core.profiling import analysis as pa
from portal_core.profiling import SESSION_NAME, TRACE_SUFFIX

logger = logging.getLogger(__name__)


class ProfileHistory:
    def __init__(self, root: Path, *, current_session=lambda: None, max_cached: int = 4):
        """current_session() -> name of the session this gateway records now (marked in the list), or None."""
        self.root = Path(root)
        self.current_session = current_session
        self.max_cached = max_cached
        self.lock = threading.Lock()
        self.cache: dict[str, tuple[tuple, dict]] = {}
        self.list_lock = threading.Lock()                # one reader fills the rows, the next request finds them
        self.rows: dict[str, tuple[tuple, dict]] = {}

    def _dir(self, name: str) -> Path:
        if not isinstance(name, str) or not SESSION_NAME.fullmatch(name):
            raise ValueError(f'invalid session name {name!r}')
        d = (self.root / name).resolve()
        if d.parent != self.root.resolve() or not d.is_dir():
            raise FileNotFoundError(f'{name}: no such profiler session')
        return d

    @staticmethod
    def _signature(d: Path) -> tuple:
        return tuple(sorted((f.name, f.stat().st_size, f.stat().st_mtime_ns) for f in d.glob(f'*{TRACE_SUFFIX}')))

    def load(self, name: str) -> dict:
        d = self._dir(name)
        sig = self._signature(d)
        if not sig:
            raise FileNotFoundError(f'{name}: no trace chunks')
        with self.lock:
            hit = self.cache.get(name)
            if hit is not None and hit[0] == sig:
                return hit[1]
        session = pa.load_session(d)
        with self.lock:
            self.cache[name] = (sig, session)
            while len(self.cache) > self.max_cached:
                self.cache.pop(next(iter(self.cache)))
        return session

    def list(self) -> dict:
        """Sessions, newest first, with their processes and passes (pass_id, start, duration)."""
        if not self.root.is_dir():
            return dict(root=str(self.root), sessions=[])
        dirs = [d for d in self.root.iterdir() if d.is_dir() and SESSION_NAME.fullmatch(d.name)
                and any(d.glob(f'*{TRACE_SUFFIX}'))]
        with self.list_lock:
            rows = [self._row(d) for d in sorted(dirs, key=lambda p: p.stat().st_mtime, reverse=True)]
        return dict(root=str(self.root), sessions=[dict(r, recording=r['session'] == self.current_session()) for r in rows])

    def _row(self, d: Path) -> dict:
        sig = self._signature(d)
        hit = self.rows.get(d.name)
        if hit is not None and hit[0] == sig:
            return hit[1]
        try:
            # Not through load(): the list would push the sessions being looked at out of its small cache.
            s = pa.load_session(d)
            ev = s['events']
            t0 = ev[0]['ts'] if ev else None
            t1 = max((e['ts'] + e.get('dur', 0) for e in ev), default=t0)
            passes = [dict(pass_id=p, start_us=w[0], duration_s=None if w[1] is None else round((w[1] - w[0]) / 1e6, 2),
                           complete=w[1] is not None)
                      for p, w in sorted(pa.pass_windows(ev).items(), key=lambda kv: kv[1][0])]
            row = dict(session=d.name, start_us=t0, duration_s=None if t0 is None else round((t1 - t0) / 1e6, 1),
                       processes=sorted({m.get('process') for m in s['processes'].values() if m.get('process')}), passes=passes)
        except (OSError, ValueError) as exc:              # a broken chunk must not hide the other sessions
            row = dict(session=d.name, error=f'{type(exc).__name__}: {exc}', passes=[], processes=[])
        self.rows[d.name] = (sig, row)
        return row

    def detail(self, name: str, pass_id: str | None) -> dict:
        return dict(session=name, pass_id=pass_id, **pa.pass_detail(self.load(name), pass_id))

    def compare(self, a: str, a_pass: str | None, b: str, b_pass: str | None) -> dict:
        sa = pa.summarise(self.load(a), pass_id=a_pass)
        sb = pa.summarise(self.load(b), pass_id=b_pass)
        return pa.compare(sa, sb)

    def trace(self, name: str, pass_id: str | None) -> dict:
        return pa.windowed_trace(self.load(name), pass_id)
