"""How far can device timing be from perfect before online fusion gives a different answer?

Replays one recorded pass through the unchanged fusion after perturbing it the way real devices do: wrong clocks,
jittered stamps, lost samples, late and reordered delivery (experiments/timing_robustness.yaml). Two times are kept
apart, as in AMIP section 10: the acquisition stamp a sample carries, and when it is delivered. Clock errors and stamp
jitter change the first, late delivery only the second. The recorded content never changes, so an exposure really taken
at another moment is not modelled.

Reported per case: the final alert against the injected fault, how many accumulated scans found a thermal frame, the
hotspot (voxels, temperature rise, shift from the unperturbed run), the fused speed error against truth, and the cart
dimensions' change from the unperturbed run. RGB is not fed: it does not take part in the alert.

  python evaluation/timing_robustness.py <pass> [--case NAME ...] [--variant NAME ...] [--output-root DIR]
Writes <output root>/<pass_id>/timing_robustness/report.json and report.md. Evidence type: replay of a recording.
"""
from __future__ import annotations

import argparse
import copy
import json
import logging
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation.alert_accuracy import expected_defects, match_pass  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402
from fusion.replay import drive_fusion  # noqa: E402
from portal_core.config.views import fusion_portal_config  # noqa: E402
from portal_core.runs.replay import MODALITY_SCAN, replay_items  # noqa: E402

DEFAULT_EXPERIMENT = 'experiments/timing_robustness.yaml'
RANDOM_EFFECTS = ('jitter_ms', 'drop', 'delay_jitter_ms')
EFFECTS = (*RANDOM_EFFECTS, 'offset_ms', 'gap_s', 'delay_ms', 'hold_s')
CASE_KEYS = {'name', 'group', *EFFECTS}

logger = logging.getLogger(__name__)


def check_case(case: dict, modality: dict[str, str]) -> None:
    """Reject a misspelt effect or target: either would silently run as an unperturbed case."""
    unknown = set(case) - CASE_KEYS
    if unknown:
        raise ValueError(f"case {case.get('name')!r}: unknown keys {sorted(unknown)}")
    targets = set(modality) | set(modality.values())
    for effect in EFFECTS:
        bad = set(case.get(effect) or {}) - targets
        if bad:
            raise ValueError(f"case {case['name']!r}: {effect} targets {sorted(bad)}, not in {sorted(targets)}")


def _amount(case: dict, effect: str, stream: str, kind: str) -> float:
    by_target = case.get(effect) or {}
    return float(by_target.get(stream, 0.0)) + float(by_target.get(kind, 0.0))


def _windows(case: dict, effect: str, stream: str, kind: str) -> list:
    by_target = case.get(effect) or {}
    return [by_target[t] for t in (stream, kind) if t in by_target]


def perturb(items: list[tuple], case: dict, modality: dict[str, str], seed: int) -> list[dict]:
    """The samples of a pass in delivery order under one case.

    items: replay_items() tuples (t, is_scan, stream, entry). Returns dicts of stream, is_scan, the recorded entry,
    stamp_shift_s (to add to every acquisition time the sample carries) and deliver_t. Each stream draws from its own
    generator, so perturbing one stream never changes the draws of another.
    """
    streams = sorted({i[2] for i in items})
    rng = {s: np.random.default_rng([seed, k]) for k, s in enumerate(streams)}
    out = []
    for t, is_scan, stream, entry in items:
        kind, r = modality[stream], rng[stream]
        # Drawn for every sample, used or not: a lost sample must not shift the draws of the ones after it.
        lost, noise, wait = r.random(), r.normal(), r.random()
        if lost < _amount(case, 'drop', stream, kind):
            continue
        if any(a <= t < b for a, b in _windows(case, 'gap_s', stream, kind)):
            continue
        shift = (_amount(case, 'offset_ms', stream, kind) + noise * _amount(case, 'jitter_ms', stream, kind)) * 1e-3
        deliver = t + (_amount(case, 'delay_ms', stream, kind)
                       + wait * _amount(case, 'delay_jitter_ms', stream, kind)) * 1e-3
        for a, b, release in _windows(case, 'hold_s', stream, kind):
            if a <= t < b:
                deliver = max(deliver, release)
        out.append(dict(stream=stream, is_scan=is_scan, entry=entry, stamp_shift_s=shift, deliver_t=deliver, t=t))
    # Same tie order as replay_items (frames before scans), then capture order.
    return sorted(out, key=lambda s: (s['deliver_t'], s['is_scan'], s['stream'], s['t']))


class SampleCache:
    """Decoded samples of one pass, so every case after the first skips the disk."""

    def __init__(self, run):
        self.run = run
        self._data: dict = {}

    def get(self, stream: str, entry: dict, is_scan: int) -> np.ndarray:
        key = (stream, entry['t_start'] if is_scan == MODALITY_SCAN else entry['sim_t'])
        if key not in self._data:
            load = self.run.load_scan if is_scan == MODALITY_SCAN else self.run.load_thermal_c
            self._data[key] = load(stream, entry)
        return self._data[key]


def deliveries(samples: list[dict], cache: SampleCache, calibration: dict):
    """Perturbed samples shaped as fusion.replay.drive_fusion expects them."""
    for s in samples:
        shift, entry, now = s['stamp_shift_s'], s['entry'], time.time()
        data = cache.get(s['stream'], entry, s['is_scan'])
        if s['is_scan'] == MODALITY_SCAN:
            points = data
            if shift:
                points = data.copy()
                points['t'] += shift
            yield dict(stream=s['stream'], points=points, received_wall=now, published_wall=now,
                       entry=dict(entry, t_start=entry['t_start'] + shift, t_end=entry['t_end'] + shift))
        else:
            yield dict(kind='frame', stream=s['stream'], temp_c=data,
                       entry=dict(entry, sim_t=entry['sim_t'] + shift, camera=calibration[s['stream']]))


def with_overrides(fusion_cfg: dict, overrides: dict) -> dict:
    """A copy of the fusion section with dotted keys replaced; a key that does not exist is an error."""
    cfg = copy.deepcopy(fusion_cfg)
    for dotted, value in overrides.items():
        *parents, leaf = dotted.split('.')
        node = cfg
        for p in parents:
            node = node[p]
        if leaf not in node:
            raise KeyError(f'fusion override {dotted!r}: no such setting')
        node[leaf] = value
    return cfg


def speed_rmse(results: list[dict], trajectory: tuple[np.ndarray, np.ndarray], margin_s: float) -> float | None:
    """RMSE of v_est against the true along-track speed, over scans well inside the motion."""
    t, x = trajectory
    v = np.gradient(x, t)
    moving = t[np.abs(v) > 1e-3]
    if not len(moving):
        return None
    lo, hi = moving[0] + margin_s, moving[-1] - margin_s
    err = [r['v_est'] - np.interp(r['t_end'], t, v) for r in results
           if r['v_est'] is not None and lo <= r['t_end'] <= hi]
    return float(np.sqrt(np.mean(np.square(err)))) if err else None


def run_case(run, samples: list[dict], cache: SampleCache, app_cfg, fusion_cfg: dict, expected, trajectory) -> dict:
    """Fuse one perturbed delivery and measure the outcome."""
    cfg = app_cfg.as_dict()
    fusion = OnlineLidarFusion(run.manifest, cfg['sensors']['lidar'], fusion_cfg, fusion_portal_config(cfg['portal']),
                               None, compute_device=app_cfg.runtime.gpu_device)
    try:
        drive_fusion(fusion, deliveries(samples, cache, run.manifest['calibration']))
        _, thermal = fusion.thermal_cart_cloud()
        hotspots = thermal['layer']['hotspots']
        alert, _ = fusion.alert(hotspots, max((r['t_end'] for r in fusion.results), default=0.0))
        accumulated = [r for r in fusion.results if r['scan_accumulated']]
        no_frame = sum(1 for r in accumulated
                       if not any(o is not None for o in ((r['thermal'] or {}).get('frame_offset_s') or {}).values()))
        fed = sum(1 for s in samples if s['is_scan'] != MODALITY_SCAN)
        hot = max(hotspots, key=lambda h: h['n_voxels'], default=None)
        dims = fusion.cart_dimensions()
        return dict(match_pass(expected, alert),
                    scans=len(fusion.results), scans_accumulated=len(accumulated), scans_without_thermal=no_frame,
                    frames_delivered=fed, frames_refused=fed - thermal['summary']['frames_received'],
                    thermal_coverage=thermal['summary']['coverage'],
                    hotspot=None if hot is None else dict(n_voxels=hot['n_voxels'], delta_c=hot['delta_c'],
                                                          part=hot['part'], centroid_rel_m=hot['centroid_rel_m']),
                    speed_rmse_mps=speed_rmse(fusion.results, trajectory,
                                              app_cfg.evaluation.motion_margin_s),
                    dimensions=None if dims is None else {k: float(dims[k]) for k in ('length_m', 'width_m', 'height_m')})
    finally:
        fusion.close()


def summarise(case: dict, variant: str, runs: list[dict], baseline: dict) -> dict:
    """One table row: the worst value over the seeds, against the unperturbed run of the current settings."""
    base_hot, base_dims = baseline['hotspot'], baseline['dimensions']
    hots = [r['hotspot'] for r in runs]
    found = [h for h in hots if h is not None]
    shift = [1e3 * float(np.linalg.norm(np.subtract(h['centroid_rel_m'], base_hot['centroid_rel_m'])))
             for h in found] if base_hot else []
    length = [1e3 * (r['dimensions']['length_m'] - base_dims['length_m']) for r in runs if r['dimensions'] and base_dims]
    speed = [r['speed_rmse_mps'] for r in runs if r['speed_rmse_mps'] is not None]
    return dict(case=case['name'], group=case['group'], variant=variant, runs=len(runs),
                alerts_correct=sum(1 for r in runs if not r['fn'] and not r['fp']),
                missed=sum(1 for r in runs if r['fn']), false_alerts=sum(len(r['fp']) for r in runs),
                scans_accumulated=min(r['scans_accumulated'] for r in runs),
                without_thermal_share=max(r['scans_without_thermal'] / max(r['scans_accumulated'], 1) for r in runs),
                frames_refused=max(r['frames_refused'] for r in runs),
                thermal_coverage=min(r['thermal_coverage'] for r in runs),
                hotspot_voxels=min((h['n_voxels'] if h else 0) for h in hots),
                hotspot_delta_c=min((h['delta_c'] for h in found), default=None),
                hotspot_shift_mm=max(shift, default=None),
                length_change_mm=max(length, key=abs, default=None),
                speed_rmse_mps=max(speed, default=None))


def markdown(rows: list[dict], pass_id: str) -> str:
    def f(v, spec):
        return '—' if v is None else format(v, spec)
    lines = [f'Timing robustness of {pass_id} (replay of a simulated recording; worst value over seeds).', '',
             '| group | case | variant | correct alerts | false | scans fused | without thermal | frames refused '
             '| thermal coverage | hotspot voxels | rise °C | hotspot shift mm | length change mm | speed RMSE m/s |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['group']} | {r['case']} | {r['variant']} | {r['alerts_correct']}/{r['runs']} | "
                     f"{r['false_alerts']} | {r['scans_accumulated']} | {r['without_thermal_share']:.0%} | "
                     f"{r['frames_refused']} | {r['thermal_coverage']:.3f} | {r['hotspot_voxels']} | "
                     f"{f(r['hotspot_delta_c'], '.1f')} | {f(r['hotspot_shift_mm'], '.1f')} | "
                     f"{f(r['length_change_mm'], '+.1f')} | {f(r['speed_rmse_mps'], '.4f')} |")
    return '\n'.join(lines) + '\n'


def main(argv=None) -> int:
    from portal_core.config import load_config
    from portal_core.config.cli import add_output_root, output_root_overrides
    from portal_core.config.loader import load_experiment_yaml
    from portal_core.runs.reader import Run
    from portal_core.runs.truth import load_cart_trajectory
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', help='recorded pass with LiDAR, thermal and truth')
    ap.add_argument('--experiment', default=DEFAULT_EXPERIMENT, help='experiment plan YAML')
    ap.add_argument('--case', action='append', help='case name (repeatable; the baseline always runs)')
    ap.add_argument('--variant', action='append', help='variant name (repeatable; the first one always runs its baseline)')
    add_output_root(ap)
    a = ap.parse_args(argv)
    app = load_config(overrides=output_root_overrides(a.output_root))
    res = app.resources
    plan_path = Path(a.experiment)
    plan = load_experiment_yaml(plan_path if plan_path.is_absolute() else ROOT / plan_path)
    run_dir = res.run_input(a.run)
    run = Run(run_dir)
    modality = {**{s: 'lidar' for s in run.lidar_streams}, **{s: 'thermal' for s in run.thermal_streams},
                **{s: 'rgb' for s in run.rgb_streams}}
    for case in plan['cases']:
        check_case(case, modality)
    if plan['cases'][0]['name'] != 'baseline' or set(plan['cases'][0]) & set(EFFECTS):
        raise ValueError(f'{plan_path}: the first case must be the unperturbed "baseline"')
    # Run hides the generation-only plan from observers; evaluation reads it from the file, as alert_accuracy does.
    plan_truth = json.loads((run_dir / 'manifest.json').read_text(encoding='utf-8')).get('plan') or {}
    expected = expected_defects(plan_truth.get('defects') or [],
                                dict(app.evaluation.alert_accuracy.alert_types))
    items = replay_items(run, feed_rgb=False)
    cache, trajectory = SampleCache(run), load_cart_trajectory(run_dir)
    fusion_base = app.as_dict()['fusion']

    rows, details, baseline = [], [], None
    for variant in plan['variants']:
        if baseline is not None and a.variant and variant['name'] not in a.variant:
            continue
        fusion_cfg = with_overrides(fusion_base, variant['overrides'])
        for case in plan['cases']:
            if case['name'] != 'baseline' and ((a.case and case['name'] not in a.case)
                                               or (a.variant and variant['name'] not in a.variant)):
                continue
            seeds = plan['seeds'] if any(case.get(e) for e in RANDOM_EFFECTS) else plan['seeds'][:1]
            t0 = time.perf_counter()
            runs = [run_case(run, perturb(items, case, modality, seed), cache, app, fusion_cfg, expected, trajectory)
                    for seed in seeds]
            baseline = baseline or runs[0]
            rows.append(summarise(case, variant['name'], runs, baseline))
            details.append(dict(case=case, variant=variant, seeds=seeds, runs=runs))
            logger.info('%s / %s: %d/%d correct (%.1f s)', variant['name'], case['name'], rows[-1]['alerts_correct'],
                        len(runs), time.perf_counter() - t0)

    pass_id = run.manifest['pass_id']
    out = res.result_dir(pass_id, 'timing_robustness')
    out.mkdir(parents=True, exist_ok=True)
    report = dict(evidence='replay of a recorded pass', pass_id=pass_id, expected=expected, rows=rows, details=details)
    res.writable(out / 'report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    text = markdown(rows, pass_id)
    res.writable(out / 'report.md').write_text(text, encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.WARNING, format='%(levelname)s %(message)s')
    logger.setLevel(logging.INFO)
    sys.stdout.reconfigure(encoding='utf-8')
    sys.exit(main())
