"""Summarise a profiler session (runtime.profiling; portal_core/profiling/recorder.py) and optionally compare two.

  python tools/profile_report.py <session> [--pass pass_0024] [--compare <session> [--compare-pass pass_0025]]

<session> is a directory or a session name under runtime.profiling.output_dir (default wip/data/profiles). Writes
<session>/report[_<pass>]/ (or --out): summary.json, report.md and merged.trace.json (all processes in one trace; open
it in ui.perfetto.dev or chrome://tracing). With --pass the window is that pass (sim marks pass_start / pass_end) and
the simulator's app_update per update is cross-checked against the pass manifest (capture_diagnostics.loop_timing).
With --compare also compare.json / compare.md (B - A). Read-only on recordings; no Isaac Sim.
Numbers are measurements of this machine (not Orin/Thor); compare like-for-like runs only.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core.profiling import analysis as pa  # noqa: E402
from portal_core.config import load_config  # noqa: E402

logger = logging.getLogger('profile_report')


def session_dir(value: str, config) -> Path:
    p = Path(value)
    if p.is_dir():
        return p
    base = config.resources.writable(config.runtime.profiling.output_dir)
    if (base / value).is_dir():
        return base / value
    raise FileNotFoundError(f'{value}: not a directory and not a session under {base}')


def manifest_loop_timing(config, pass_id: str) -> dict | None:
    path = config.resources.run_input(pass_id) / 'manifest.json'
    if not path.is_file():
        logger.info('%s: no manifest at %s; cross-check skipped', pass_id, path)
        return None
    return json.loads(path.read_text(encoding='utf-8')).get('capture_diagnostics', {}).get('loop_timing')


def report(directory: Path, pass_id: str | None, config, out: Path | None = None) -> tuple[dict, Path]:
    session = pa.load_session(directory)
    summary = pa.summarise(session, pass_id=pass_id)
    check = None
    if pass_id is not None:
        lt = manifest_loop_timing(config, pass_id)
        check = pa.loop_timing_check(summary, lt) if lt else None
        summary['loop_timing_check'] = check
    out = out or directory / (f'report_{pass_id}' if pass_id else 'report')
    out.mkdir(parents=True, exist_ok=True)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    (out / 'report.md').write_text(pa.markdown(summary, check=check), encoding='utf-8')
    (out / 'merged.trace.json').write_text(json.dumps(pa.merged_trace(session)), encoding='utf-8')
    return summary, out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session', help='session directory or name under runtime.profiling.output_dir')
    ap.add_argument('--pass', dest='pass_id', help='restrict to one simulator pass (and cross-check its manifest)')
    ap.add_argument('--compare', help='second session (B); comparison is B - A')
    ap.add_argument('--compare-pass', help='pass of the second session (default: same as --pass)')
    ap.add_argument('--out', help='output directory (default: <session>/report[_<pass>])')
    a = ap.parse_args(argv)
    config = load_config()
    a_dir = session_dir(a.session, config)
    summary, out = report(a_dir, a.pass_id, config, Path(a.out) if a.out else None)
    print(f'report: {out / "report.md"}')
    sim = summary.get('sim')
    if sim:
        print(f"sim: {sim['steps']} steps, RTF {sim['rtf_wall']} (loop work {sim['rtf_steps']}), "
              f"step p50 {sim['step_ms'].get('p50')} ms p95 {sim['step_ms'].get('p95')} ms")
    mission = summary.get('mission')
    if mission:
        print(f"robot mission: {mission['steps']} steps, RTF {mission['rtf_wall']}, "
              f"step p50 {mission['step_ms'].get('p50')} ms p95 {mission['step_ms'].get('p95')} ms")
    if summary.get('loop_timing_check'):
        c = summary['loop_timing_check']
        print(f"cross-check app_update: profiler {c['profiler_app_update_ms']} ms vs manifest {c['manifest_app_update_ms']} ms "
              f"({c['relative_difference'] * 100:.2f} %)")
    if a.compare:
        b_dir = session_dir(a.compare, config)
        b_pass = a.compare_pass or a.pass_id
        b_summary, _ = report(b_dir, b_pass, config)
        c = pa.compare(summary, b_summary)
        (out / 'compare.json').write_text(json.dumps(c, indent=1), encoding='utf-8')
        (out / 'compare.md').write_text(pa.compare_markdown(c), encoding='utf-8')
        print(f'compare: {out / "compare.md"}')
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(name)s: %(message)s')
    sys.exit(main())
