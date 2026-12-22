"""M4: Alert JSON (fusion/decision.py) against the injected faults. This module reads generation truth (manifest plan).

A pass contributes its expected defects (manifest `plan.defects` and `plan.sound_defects`, generation-only, mapped by
evaluation.alert_accuracy.alert_types to the alert type, location axle_<axle>_<side>) and the defects of its final
alert (tools/run_fusion.py replay output alert.json). A predicted defect matching an expected (type, location) is a
true positive, other predictions are false positives (every defect of a healthy pass), unmatched expectations are false
negatives. Precision, recall and F1 are summed over the passes given.

  python evaluation/alert_accuracy.py pass_0010 [pass_...] [--fusion-dir fusion_online_replay_x0] [--output-root DIR]
Writes <output root>/alert_accuracy/report.json and prints a table. Pure functions below are unit-tested.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def expected_defects(plan_defects: list[dict], alert_types: dict[str, str]) -> list[tuple[str, str]]:
    """(alert type, location) of each injected fault."""
    out = []
    for d in plan_defects or []:
        if d['type'] not in alert_types:
            raise ValueError(f"evaluation.alert_accuracy.alert_types: no alert type for injected fault {d['type']!r}")
        out.append((alert_types[d['type']], f"axle_{int(d['axle'])}_{d['side']}"))
    return out


def match_pass(expected: list[tuple[str, str]], alert: dict) -> dict:
    """TP / FP / FN of one pass at (type, location) granularity."""
    predicted = [(d['type'], d['location']) for d in alert['defects']]
    exp = set(expected)
    tp = sorted(set(predicted) & exp)
    fp = sorted(p for p in predicted if p not in exp)
    fn = sorted(exp - set(predicted))
    return dict(tp=tp, fp=fp, fn=fn)


def prf(tp: int, fp: int, fn: int) -> dict:
    """Precision, recall, F1 (None when undefined)."""
    p = tp / (tp + fp) if tp + fp else None
    r = tp / (tp + fn) if tp + fn else None
    f1 = 2 * p * r / (p + r) if p is not None and r is not None and p + r > 0 else None
    return dict(tp=tp, fp=fp, fn=fn, precision=p, recall=r, f1=f1)


def summarise(passes: list[dict]) -> dict:
    tp = sum(len(p['tp']) for p in passes)
    fp = sum(len(p['fp']) for p in passes)
    fn = sum(len(p['fn']) for p in passes)
    by_type = {}
    for p in passes:
        for kind, items in (('tp', p['tp']), ('fp', p['fp']), ('fn', p['fn'])):
            for t, _ in items:
                by_type.setdefault(t, dict(tp=0, fp=0, fn=0))[kind] += 1
    return dict(total=prf(tp, fp, fn), by_type={t: prf(**c) for t, c in sorted(by_type.items())},
                passes=len(passes), healthy_passes=sum(1 for p in passes if not p['expected']),
                healthy_passes_with_alerts=sum(1 for p in passes if not p['expected'] and p['fp']))


def injected_defects(plan: dict | None) -> list[dict]:
    """Every fault the pass was recorded with, thermal and sound."""
    plan = plan or {}
    return [*(plan.get('defects') or []), *(plan.get('sound_defects') or [])]


def evaluate_pass(run_dir: Path, fusion_dir: Path, alert_types: dict[str, str]) -> dict:
    manifest = json.loads((run_dir / 'manifest.json').read_text(encoding='utf-8'))
    alert = json.loads((fusion_dir / 'alert.json').read_text(encoding='utf-8'))
    if alert['pass_id'] != manifest['pass_id']:
        raise ValueError(f'{fusion_dir}: alert pass_id {alert["pass_id"]} != recording {manifest["pass_id"]}')
    expected = expected_defects(injected_defects(manifest.get('plan')), alert_types)
    return dict(pass_id=manifest['pass_id'], expected=expected, alert=alert, **match_pass(expected, alert))


def markdown(report: dict) -> str:
    t = report['summary']['total']
    f = lambda v: '—' if v is None else f'{v:.3f}'      # noqa: E731
    lines = ['| pass | expected | predicted | TP | FP | FN |', '|---|---|---|---|---|---|']
    for p in report['per_pass']:
        pred = ', '.join(f"{d['type']}@{d['location']} ({d['confidence']:.2f})" for d in p['alert']['defects']) or '—'
        exp = ', '.join(f'{a}@{b}' for a, b in p['expected']) or 'healthy'
        lines.append(f"| {p['pass_id']} | {exp} | {pred} | {len(p['tp'])} | {len(p['fp'])} | {len(p['fn'])} |")
    lines.append(f"\nTotal: precision {f(t['precision'])}, recall {f(t['recall'])}, F1 {f(t['f1'])} "
                 f"(TP {t['tp']}, FP {t['fp']}, FN {t['fn']}; {report['summary']['passes']} passes)")
    return '\n'.join(lines)


def main(argv=None) -> int:
    from portal_core.config import load_config
    from portal_core.config.cli import add_output_root, output_root_overrides
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('passes', nargs='+', help='recorded passes under runtime.runs_root')
    ap.add_argument('--fusion-dir', default='fusion_online_replay_x0',
                    help='tools/run_fusion.py output directory name under <output root>/<pass_id>/')
    add_output_root(ap)
    a = ap.parse_args(argv)
    cfg = load_config(overrides=output_root_overrides(a.output_root))
    res = cfg.resources
    alert_types = dict(cfg.evaluation.alert_accuracy.alert_types)
    per_pass = []
    for name in a.passes:
        run_dir = res.run_input(name)
        pass_id = json.loads((run_dir / 'manifest.json').read_text(encoding='utf-8'))['pass_id']
        per_pass.append(evaluate_pass(run_dir, res.result_dir(pass_id, a.fusion_dir), alert_types))
    report = dict(summary=summarise(per_pass), per_pass=per_pass, fusion_dir=a.fusion_dir)
    out = res.writable(res.output / 'alert_accuracy')
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    print(markdown(report))
    return 0


if __name__ == '__main__':
    sys.exit(main())
