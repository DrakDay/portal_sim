"""Regression check of render-state time stamps (evaluation/render_latency.py) on recorded passes.

Record a step-motion pass (python sim/capture.py --motion steps) and a static one (--empty or a stationary plan), then:
    python tools/check_render_latency.py runs/pass_XXXX [runs/pass_YYYY ...] [--json out.json]
Exit code 1 when a stream's cart position does not match truth at its stamped time within
evaluation.render_latency_check.tolerance_s.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation.render_latency import check_run  # noqa: E402
from portal_core.config import load_config  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('passes', nargs='+', type=Path)
    ap.add_argument('--json', type=Path, help='write the full report here')
    args = ap.parse_args(argv)
    cfg = load_config()
    rlc = cfg.as_dict()['evaluation']['render_latency_check']
    reports = [check_run(p, rlc, cfg.hit_classes) for p in args.passes]
    for rep in reports:
        print(f"{rep['pass_dir']}: {'moving' if rep['moving'] else 'static'} ({rep['truth_jumps']} truth jumps), "
              f"tolerance {1e3 * rep['tolerance_s']:.1f} ms -> {'OK' if rep['ok'] else 'FAIL'}")
        for s, r in rep['streams'].items():
            if r.get('checkable') is False:
                span = r['note']
            elif 'offset_min_s' in r:
                span = f"offset [{1e3 * r['offset_min_s']:.0f}, {1e3 * r['offset_max_s']:.0f}] ms, nearest 0: {1e3 * r['offset_nearest_zero_s']:.0f} ms"
            else:
                span = 'no cart samples'
            extra = f", static offset-independent {r['offset_independent']}" if not rep['moving'] else ''
            print(f"  {s:14s} {r['kind']:5s} n={r['samples']:4d} {span}{extra} -> {'n/a' if r['ok'] is None else 'OK' if r['ok'] else 'FAIL'}")
    if args.json:
        args.json.write_text(json.dumps(reports, indent=2), encoding='utf-8')
    return 0 if all(r['ok'] for r in reports) else 1


if __name__ == '__main__':
    sys.exit(main())
