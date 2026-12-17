"""Record the D9 thermal fault batch (M3 T6): one sim/capture.py process per pass, hard timeout, resumable.

    & "$env:ISAAC_SIM_DIR\\python.bat" tools/thermal_batch.py --output <dir> [--rgb off] [--timeout-s 900] [--plan-only]

The plan (synth/thermal_fault_batch.py, temperatures.yaml batch/faults, base seed runtime.seed) is written to
<dir>/batch_plan.json first; each entry gets the pass id it was recorded as, its runtime seed, wall time and exit
code. Passes already recorded (manifest present) are skipped, so an interrupted batch continues where it stopped.
The output directory must not be a configured runs root (batches are large; keep them out of shared runs/).
Evaluate with: python evaluation/thermal_accuracy.py --batch <dir> ...
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from portal_core.config import load_config  # noqa: E402
from portal_core.simulator_cli import format_defect  # noqa: E402
from synth.thermal_fault_batch import plan_batch  # noqa: E402


def kill_tree(pid: int) -> None:
    if os.name == 'nt':
        subprocess.run(['taskkill', '/PID', str(pid), '/T', '/F'], capture_output=True, timeout=30)
    else:
        os.killpg(pid, 9)


def run_pass(entry: dict, out: Path, rgb: str, timeout_s: float, log_dir: Path) -> dict:
    before = {p.name for p in out.glob('pass_*')}
    cmd = [sys.executable, str(ROOT / 'sim' / 'capture.py'), '--output-root', str(out), '--rgb', rgb]
    if entry['defect'] is not None:
        cmd += ['--defect', format_defect(entry['defect'])]
    env = dict(os.environ, PORTAL_SIM_SEED=str(entry['seed']))
    log = log_dir / f"batch_{entry['index']:03d}.log"
    t0 = time.monotonic()
    with log.open('w', encoding='utf-8') as fh:
        p = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=fh, stderr=subprocess.STDOUT)
        try:
            code = p.wait(timeout=timeout_s)
            timed_out = False
        except subprocess.TimeoutExpired:
            kill_tree(p.pid)
            code, timed_out = p.wait(timeout=60), True
    new = sorted(p.name for p in out.glob('pass_*') if p.name not in before)
    pass_id = new[-1] if new else None
    ok = pass_id is not None and (out / pass_id / 'manifest.json').is_file() and not timed_out and code == 0
    return dict(pass_id=pass_id, exit_code=code, timed_out=timed_out, wall_s=round(time.monotonic() - t0, 1),
                recorded=ok, log=str(log))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--output', required=True, type=Path, help='batch directory (not a configured runs root)')
    ap.add_argument('--rgb', choices=['on', 'off'], default='off',
                    help='RGB instruments in the batch passes (off: LiDAR + thermal only; thermal evaluation needs no RGB)')
    ap.add_argument('--timeout-s', type=float, default=900.0, help='hard limit per pass (process tree killed)')
    ap.add_argument('--plan-only', action='store_true')
    a = ap.parse_args(argv)
    cfg = load_config()
    out = a.output.resolve()
    roots = {cfg.resources.runs.resolve(), cfg.resources.output.resolve()}
    if out in roots:
        raise SystemExit(f'{out} is a configured runs root; record batches elsewhere')
    out.mkdir(parents=True, exist_ok=True)
    plan_path = out / 'batch_plan.json'
    tp = cfg.as_dict()['temperatures']
    base_seed = int(cfg.runtime.seed)
    entries = plan_batch(tp['batch'], tp['faults'], base_seed)
    if plan_path.is_file():
        old = json.loads(plan_path.read_text(encoding='utf-8'))
        if [(e['defect'], e['seed']) for e in old['entries']] != [(e['defect'], e['seed']) for e in entries]:
            raise SystemExit(f'{plan_path} was planned with a different config or seed; use a new --output')
        entries = old['entries']
    plan = dict(base_seed=base_seed, rgb=a.rgb, batch=tp['batch'], faults=tp['faults'],
                config_sha16=cfg.hashes('temperatures'), entries=entries)
    plan_path.write_text(json.dumps(plan, indent=1), encoding='utf-8')
    print(f'[batch] {len(entries)} passes planned -> {plan_path}', flush=True)
    if a.plan_only:
        return 0
    log_dir = out / 'logs'
    log_dir.mkdir(exist_ok=True)
    for e in entries:
        if e.get('recorded') and e.get('pass_id') and (out / e['pass_id'] / 'manifest.json').is_file():
            continue
        e.update(run_pass(e, out, a.rgb, a.timeout_s, log_dir))
        plan_path.write_text(json.dumps(plan, indent=1), encoding='utf-8')
        print(f"[batch] {e['index']:02d} {e['scenario']:11s} {e['defect'] and format_defect(e['defect'])} seed {e['seed']} "
              f"-> {e['pass_id']} ({'ok' if e['recorded'] else 'FAILED'}, {e['wall_s']} s)", flush=True)
    failed = [e['index'] for e in entries if not e.get('recorded')]
    print(f'[batch] done: {len(entries) - len(failed)} recorded, failed {failed}', flush=True)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
