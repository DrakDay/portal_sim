"""Command-line entry point of the offline KISS-ICP / small_gicp / OnlineLidarFusion comparison benchmark.

The benchmark itself lives in evaluation/icp/ since the 2026-12-20 split (se3, frames, runners, metrics, plots,
report). This module keeps the command unchanged and re-exports the names it published before the split, so
`python evaluation/icp_benchmark.py ...` and `from evaluation.icp_benchmark import project_se3` both still work.

    python evaluation/icp_benchmark.py --cart pass_0005 --empty pass_0004 [--methods a,b] [--no-plots]
"""
from __future__ import annotations

import argparse
import json
import logging
import platform
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from portal_core.config.cli import add_output_root, output_root_overrides                  # noqa: E402
from evaluation.icp import (build_perturbed_scans, deskew_points_se3,                      # noqa: E402,F401
                            evaluate_run_against_truth, extract_foreground_frames,
                            format_markdown_report, generate_plots, invert_se3,
                            load_truth_cart_bbox, load_truth_trajectory, package_versions,
                            pose_to_cart_state, project_se3, run_kiss_icp, run_method,
                            run_ours_numpy, run_pass_suite, run_small_gicp, se3_exp, se3_log,
                            truth_at, verify_foreground_purity)
from portal_core.config import load_config, load_experiment_yaml                           # noqa: E402

logger = logging.getLogger(__name__)

# Re-exported for the callers and tests that imported them from this module before the 2026-12-20 split.
__all__ = ['build_perturbed_scans', 'deskew_points_se3', 'evaluate_run_against_truth',
           'extract_foreground_frames', 'format_markdown_report', 'generate_plots', 'invert_se3',
           'load_truth_cart_bbox', 'load_truth_trajectory', 'main', 'package_versions',
           'pose_to_cart_state', 'project_se3', 'run_kiss_icp', 'run_method', 'run_ours_numpy',
           'run_pass_suite', 'run_small_gicp', 'se3_exp', 'se3_log', 'truth_at',
           'verify_foreground_purity']


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cart', action='append', required=True, help='recorded cart pass(es), e.g. pass_0005 (repeatable)')
    ap.add_argument('--empty', required=True, help='empty-track pass for static background, e.g. pass_0004')
    ap.add_argument('--experiment', default='experiments/icp_comparison.yaml', help='experiment plan YAML')
    add_output_root(ap)
    ap.add_argument('--plots-dir', help='optional directory to also write comparison PNG plots')
    ap.add_argument('--stress-pass', default='pass_0005', help='pass ID on which to run the stress suite (empty = none)')
    ap.add_argument('--no-plots', action='store_true', help='skip matplotlib plot generation')
    ap.add_argument('--methods', help='comma-separated subset of method names to run')
    a = ap.parse_args(argv)

    app_cfg = load_config(overrides=output_root_overrides(a.output_root))
    exp_path = Path(a.experiment)
    if not exp_path.is_absolute():
        exp_path = ROOT / exp_path
    exp_cfg = load_experiment_yaml(exp_path)
    m_filter = {s.strip() for s in a.methods.split(',') if s.strip()} if a.methods else None

    passes_out = {}
    for cart_pass in a.cart:
        run_stress = bool(a.stress_pass) and (Path(cart_pass).name == a.stress_pass)
        res = run_pass_suite(cart_pass, a.empty, exp_cfg, app_cfg, run_stress=run_stress, method_filter=m_filter)
        passes_out[res['cart_pass']] = res

    full_report = dict(
        experiment_file=exp_path.relative_to(ROOT).as_posix() if exp_path.is_relative_to(ROOT) else str(exp_path),
        environment=dict(
            platform=f'{platform.system()} {platform.release()} ({platform.machine()})',
            python=platform.python_version(),
            packages=package_versions(),
        ),
        passes=passes_out,
    )

    out_dir = app_cfg.resources.result_dir('evaluation_icp')
    out_dir.mkdir(parents=True, exist_ok=True)
    md = format_markdown_report(full_report)
    app_cfg.resources.writable(out_dir / 'report.json').write_text(json.dumps(full_report, indent=1), encoding='utf-8')
    app_cfg.resources.writable(out_dir / 'report.md').write_text(md, encoding='utf-8')
    logger.info('Wrote ICP comparison report to %s', out_dir)

    if not a.no_plots:
        plot_targets = [out_dir]
        if a.plots_dir:
            plot_targets.append(Path(a.plots_dir))
        for pdir in plot_targets:
            saved = generate_plots(full_report, pdir)
            logger.info('Saved %d plot(s) to %s', len(saved), pdir)
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s', stream=sys.stdout)
    sys.exit(main())
