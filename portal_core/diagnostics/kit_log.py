"""Kit's own log: write it beside the run, and summarise what it says on the way out.

Kit writes a detailed log of its own, separate from this project's logging. By default it lands in
~/.nvidia-omniverse/logs/Kit/<app>/<version>/kit_<timestamp>.log -- nowhere near the run output -- and
nothing here read it until 2026-12-20. That is the channel that carries a 3DGS asset failing to load, a
VRAM ceiling, an RTX fallback and PhysX's complaints about the stage, so a problem visible only there
cost a full 20-minute mission to notice, if it was noticed at all.

Two functions:
  * `kit_log_args(path)` -- command-line arguments that point Kit's log at `path`, so it is written
    beside whatever the run produced instead of into the user profile.
  * `scan_kit_log(path)` -- counts and excerpts by category, to print when a run finishes.

Line format, from the real logs (Isaac Sim 6.2, verified 2026-12-20):

    2026-12-19T08:43:17Z [Info] [carb] Logging to file: ...
    2026-12-19T08:44:07Z [49,790ms] [Error] [carb.scripting-python.plugin] OrchestratorError: ...

The level is a bracketed word; the elapsed-milliseconds field is present on most lines but not the first
few, so it is not relied on.

Why categories rather than "every warning": an ordinary healthy startup carries ~23 warnings -- an
unrecognised gamepad, `pxr.Semantics is deprecated`, a missing snippets folder. A report listing all of
them is a report nobody reads. The categories here are the ones that mean something for THIS project,
and the counts are reported separately from the excerpts so a rise is visible even when the text is
boilerplate.
"""
from __future__ import annotations

import re
from collections import Counter
from pathlib import Path

# A log line: timestamp, optional elapsed field, [Level], [source] message.
LINE = re.compile(r'^(?P<stamp>\S+)\s+(?:\[[\d,]+ms\]\s+)?\[(?P<level>[A-Za-z]+)\]\s+'
                  r'(?:\[(?P<source>[^\]]*)\]\s*)?(?P<message>.*)$')

# Categories, in report order. Each is (name, pattern, minimum level to count).
# 'Warning' means warnings and errors. Only `error` and `gaussian_loaded` look below Warning, because
# only they carry information when Kit considers them routine.
#
# The patterns match the MESSAGE, not the source field. Matching the source caught every
# extension-startup line that merely mentions `isaacsim.replicator...`, which reported `gaussian: 30` on
# a healthy run (measured against this machine's real logs, 2026-12-20) -- a count that large is one
# nobody reads. For the same reason `vram` does not match "device memory": Kit's startup line
# "CUDA available (1 device, 16276 MiB device memory)" is good news, and it was 2 of the 2 hits.
CATEGORIES: tuple[tuple[str, str, str], ...] = (
    ('error', r'', 'Error'),                      # every error, whatever it is about
    # Problems with the 3DGS background, not its ordinary loading (which `splats` below records).
    ('gaussian', r'gaussian|nurec|3dgs|splat|particle field', 'Warning'),
    ('vram', r'\bvram\b|out of memory|\boom\b|allocation failed|failed to allocate', 'Warning'),
    ('rtx_fallback', r'fallback|falling back|not supported|unsupported', 'Warning'),
    ('hydra', r'hydra', 'Warning'),
    ('physx', r'rigidbodyenabled|physx|articulation', 'Warning'),
    ('usd', r'\busd\b|usdrt', 'Warning'),
)

LEVELS = ('Verbose', 'Info', 'Warning', 'Error', 'Fatal')
# The 3DGS splat count Kit reports when the background asset loads:
#   [rtx.scenedb] Gaussian prim loaded: /World/Environment/room/Splats, count=994957
SPLAT_LOADED = re.compile(r'Gaussian prim loaded:\s*(?P<prim>\S+?),\s*count=(?P<count>\d+)')


def kit_log_args(log_path: Path) -> list[str]:
    """Kit command-line arguments that write its log to `log_path`.

    Passed through SimulationApp's `extra_args`. The directory is created here: Kit silently keeps its
    default location if the path cannot be opened, which would look exactly like a run that logged
    nothing.
    """
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    return [f'--/log/file={log_path.as_posix()}', '--/log/enabled=true',
            '--/log/outputStreamLevel=Warning']


def _level_at_least(level: str, minimum: str) -> bool:
    try:
        return LEVELS.index(level) >= LEVELS.index(minimum)
    except ValueError:
        return False


def scan_kit_log(log_path: Path, *, excerpts: int = 5) -> dict:
    """Summarise a Kit log: level counts, per-category counts and excerpts, and the 3DGS splat load.

    Returns a mapping that is JSON-ready, so it can be printed and also written into a run's
    diagnostics. A missing file is reported as `available: False` rather than raised: a probe that
    crashed before Kit opened its log should still be able to report everything else it found.
    """
    log_path = Path(log_path)
    out: dict = {'path': str(log_path), 'available': False, 'lines': 0,
                 'levels': {}, 'categories': {}, 'splats': []}
    if not log_path.is_file():
        return out
    out['available'] = True
    levels: Counter[str] = Counter()
    counts: Counter[str] = Counter()
    samples: dict[str, list[str]] = {name: [] for name, _, _ in CATEGORIES}
    patterns = [(name, re.compile(pattern, re.IGNORECASE) if pattern else None, minimum)
                for name, pattern, minimum in CATEGORIES]
    # errors='replace': Kit writes asset paths and driver strings that are not always valid UTF-8, and a
    # decoding error must not hide the log's contents.
    with log_path.open('r', encoding='utf-8', errors='replace') as handle:
        for raw in handle:
            line = raw.rstrip('\n')
            out['lines'] += 1
            match = LINE.match(line)
            if match is None:
                continue
            level, message = match['level'], match['message'] or ''
            levels[level] += 1
            splat = SPLAT_LOADED.search(message)
            if splat is not None:
                out['splats'].append({'prim': splat['prim'], 'count': int(splat['count'])})
            for name, pattern, minimum in patterns:
                if not _level_at_least(level, minimum):
                    continue
                if pattern is not None and not pattern.search(message):
                    continue
                counts[name] += 1
                if len(samples[name]) < excerpts:
                    samples[name].append(line.strip())
    out['levels'] = dict(sorted(levels.items()))
    out['categories'] = {name: {'count': counts[name], 'excerpts': samples[name]}
                         for name, _, _ in CATEGORIES if counts[name]}
    return out


def format_kit_log_summary(summary: dict, *, excerpts: int = 2) -> str:
    """One short block for a run's final output. Says plainly when there is nothing to report."""
    if not summary.get('available'):
        return f"kit.log: not written ({summary.get('path', 'unknown path')})"
    lines = [f"kit.log: {summary['lines']} lines, "
             + ', '.join(f'{k} {v}' for k, v in summary['levels'].items())]
    for splat in summary.get('splats', []):
        lines.append(f"  3DGS loaded: {splat['prim']} count={splat['count']}")
    categories = summary.get('categories') or {}
    if not categories:
        lines.append('  nothing in the watched categories')
    for name, found in categories.items():
        lines.append(f"  {name}: {found['count']}")
        for excerpt in found['excerpts'][:excerpts]:
            lines.append(f"      {excerpt[:200]}")
    return '\n'.join(lines)
