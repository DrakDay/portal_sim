"""Offline comparison benchmark: KISS-ICP and small_gicp (GICP / PLANE_ICP / VGICP) vs OnlineLidarFusion.

This package is the benchmark; evaluation/icp_benchmark.py stays as its command-line entry point and re-exports
the names it published before the 2026-12-20 split, so existing commands and imports keep working:

    se3.py      pure SE(3) algebra (inverse, log/exp, polar projection, deskew)
    frames.py   deterministic stress perturbations and uniform foreground frames
    runners.py  the three method runners and their dispatcher
    metrics.py  truth readers and accuracy metrics (the only part that reads truth)
    plots.py    matplotlib comparison figures
    report.py   the markdown report

run_pass_suite below is the orchestration that ties them together for one recorded cart pass.
"""
from __future__ import annotations

import importlib.metadata
import json
import logging

from evaluation.icp.frames import build_perturbed_scans, extract_foreground_frames
from evaluation.icp.metrics import (evaluate_run_against_truth, load_truth_cart_bbox, load_truth_trajectory,
                                    truth_at, verify_foreground_purity)
from evaluation.icp.plots import generate_plots
from evaluation.icp.report import format_markdown_report
from evaluation.icp.runners import run_kiss_icp, run_method, run_ours_numpy, run_small_gicp
from evaluation.icp.se3 import (deskew_points_se3, invert_se3, pose_to_cart_state, project_se3, se3_exp,
                                se3_log)
from fusion.lidar.background import Background
from portal_core import Run
from portal_core.config.views import fusion_portal_config

logger = logging.getLogger(__name__)

__all__ = [
    'build_perturbed_scans', 'deskew_points_se3', 'evaluate_run_against_truth', 'extract_foreground_frames',
    'format_markdown_report', 'generate_plots', 'invert_se3', 'load_truth_cart_bbox', 'load_truth_trajectory',
    'package_versions', 'pose_to_cart_state', 'project_se3', 'run_kiss_icp', 'run_method', 'run_ours_numpy',
    'run_pass_suite', 'run_small_gicp', 'se3_exp', 'se3_log', 'truth_at', 'verify_foreground_purity',
]


def run_pass_suite(
    cart_pass: str,
    empty_pass: str,
    exp_cfg: dict,
    app_cfg,
    *,
    run_stress: bool,
    method_filter: set[str] | None = None,
) -> dict:
    """Evaluate all configured methods (and optional stress suite) on one recorded cart pass."""
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fusion_cfg = cfg['sensors']['lidar'], cfg['fusion']
    fc = fusion_cfg['lidar_online']
    portal_cfg = fusion_portal_config(cfg['portal'])

    cart_dir = resources.run_input(cart_pass)
    empty_dir = resources.run_input(empty_pass)
    run, empty = Run(cart_dir), Run(empty_dir)
    bg = Background.from_empty_run(empty, lidar_cfg, fc['background_voxel_m'], fc['background_dilate_voxels'],
                                   resources=resources)
    full_manifest = json.loads((cart_dir / 'manifest.json').read_text(encoding='utf-8'))
    plan = full_manifest['plan']
    motion_window = tuple(float(v) for v in plan['motion_window_s'])
    truth_t, truth_x = load_truth_trajectory(cart_dir)
    # The repository root comes from the resolved config, not from a parents[] hop off this file's
    # location: evaluation/icp/ is one level deeper than evaluation/ was before the 2026-12-20 split.
    truth_bbox = load_truth_cart_bbox(resources.repo, cfg['scene']['output'])
    purity = verify_foreground_purity(cart_dir, run, empty, app_cfg)

    scans = build_perturbed_scans(run, None, int(exp_cfg['seed']))
    fg_cache: dict[str, list[dict]] = {}
    methods_by_name = {m['name']: m for m in exp_cfg['methods']}

    results = {}
    for spec in exp_cfg['methods']:
        name = spec['name']
        if method_filter is not None and name not in method_filter:
            continue
        logger.info('[%s] Running method %s ...', run.pass_id, name)
        samples, cloud, pp = run_method(spec, scans, run.manifest, lidar_cfg, fusion_cfg, portal_cfg, bg, exp_cfg, fg_cache)
        ev = evaluate_run_against_truth(
            samples, cloud,
            truth_t=truth_t, truth_x=truth_x, motion_window_s=motion_window,
            truth_bbox=truth_bbox, extent_percentiles=tuple(fc['extent_percentiles']),
            motion_margin_s=float(app_cfg.evaluation.motion_margin_s),
            entry_window_s=float(exp_cfg['entry_window_s']),
            exit_window_s=float(exp_cfg['exit_window_s']),
            stop_tail_margin_s=float(exp_cfg['stop_tail_margin_s']),
            budget_s=float(fc['latency_budget_s']),
            per_period_proc_s=pp,
        )
        ev['spec'] = spec
        results[name] = ev

    stress_results = {}
    if run_stress:
        stress_names = [n for n in exp_cfg['stress_methods'] if method_filter is None or n in method_filter]
        for s_spec in exp_cfg['stress_cases']:
            s_name = s_spec['name']
            logger.info('[%s] Running stress case %s ...', run.pass_id, s_name)
            p_scans = build_perturbed_scans(run, s_spec, int(exp_cfg['seed']))
            p_cache: dict[str, list[dict]] = {}
            stress_results[s_name] = dict(description=s_spec['description'], methods={})
            for m_name in stress_names:
                spec = methods_by_name[m_name]
                samples, cloud, pp = run_method(
                    spec, p_scans, run.manifest, lidar_cfg, fusion_cfg, portal_cfg, bg, exp_cfg, p_cache,
                )
                ev = evaluate_run_against_truth(
                    samples, cloud,
                    truth_t=truth_t, truth_x=truth_x, motion_window_s=motion_window,
                    truth_bbox=truth_bbox, extent_percentiles=tuple(fc['extent_percentiles']),
                    motion_margin_s=float(app_cfg.evaluation.motion_margin_s),
                    entry_window_s=float(exp_cfg['entry_window_s']),
                    exit_window_s=float(exp_cfg['exit_window_s']),
                    stop_tail_margin_s=float(exp_cfg['stop_tail_margin_s']),
                    budget_s=float(fc['latency_budget_s']),
                    per_period_proc_s=pp,
                )
                # Strip per-frame time series from stress results to keep JSON compact
                ev.pop('series', None)
                stress_results[s_name]['methods'][m_name] = ev

    return dict(
        cart_pass=run.pass_id,
        empty_pass=empty.pass_id,
        plan=plan,
        foreground_purity=purity,
        methods=results,
        stress=stress_results,
    )


def _pkg_version(name: str) -> str | None:
    try:
        return importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError:
        return None


def package_versions(names=('numpy', 'PyYAML', 'kiss-icp', 'small-gicp', 'matplotlib')) -> dict:
    """Installed version of each named distribution, None where it is absent (recorded in the report)."""
    return {name: _pkg_version(name) for name in names}
