"""Which recorded passes can be replayed: reading runs_root, without opening a replay.

Lived in `backend/sources/replay.py` until Commit 4.1 (2026-12-20). It never belonged to ReplaySource:
`/api/runs` lists passes while the gateway is live and has no replay at all, and this reads only the
manifest -- a pass that fails to open is skipped, not raised over.

Observation keys only. A manifest also records the plan, the defect labels and the truth poses; none of
that reaches a browser (tests/architecture/test_truth_isolation.py).
"""
from __future__ import annotations

from pathlib import Path

from portal_core import Run


def stream_kinds(manifest: dict) -> dict[str, int]:
    """How many streams of each kind a pass recorded, for the run list's one-line summary."""
    kinds: dict[str, int] = {}
    for info in (manifest.get('streams') or {}).values():
        k = info.get('kind') if isinstance(info, dict) else None
        if k:
            kinds[k] = kinds.get(k, 0) + 1
    return kinds


def run_summary(run: Run) -> dict:
    """One recorded pass as the run list shows it."""
    diag = run.manifest.get('capture_diagnostics') or {}
    return dict(pass_id=run.pass_id, created_utc=run.manifest.get('created_utc'),
                streams=stream_kinds(run.manifest),
                completed=diag.get('completed', True) is not False, end_reason=diag.get('end_reason'))


def discover_runs(runs_root) -> list[dict]:
    """Recorded passes under runs_root with a manifest, newest first. Observation manifest keys only (no plan, labels or
    truth): pass_id, created_utc, stream count per kind, completed flag."""
    out = []
    for d in sorted(Path(runs_root).glob('*/manifest.json')):
        try:
            run = Run(d.parent)
        except (OSError, ValueError, KeyError):
            continue
        out.append(run_summary(run))
    out.sort(key=lambda r: (r['created_utc'] or '', r['pass_id']), reverse=True)
    return out
