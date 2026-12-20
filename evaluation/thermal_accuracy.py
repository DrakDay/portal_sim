"""M3 T6: accuracy of the fused thermal layer and hotspot detection against generation truth. This module reads truth.

Per pass (recording + offline fusion replay output + frozen cart reference from tools/export_colour_reference.py):
  * every fused cart voxel is matched to a cart prim (truth alignment and exact nearest triangle, as
    evaluation/colour_accuracy.py); its truth is that prim's apparent temperature (truth/thermal_events.json: true
    temperature through emissivity and reflected ambient, what an ideal camera reports);
  * per part group (temperatures.yaml cart part rule: bearing, wheel, axle, body; plus 'fault' = the faulted prims):
    voxels, observed fraction, median / p<error_percentile> / max |fused - truth| and median signed error;
  * hotspots (fusion's thermal layer): detected = a hotspot associated with the faulted part (fusion nominal part name
    <bearing|wheel>_<axle>_<side>); localisation error = distance from its centroid to the centroid of the voxels on
    the faulted prims; every other hotspot is a false alarm (all hotspots of a healthy pass).

Batch: python evaluation/thermal_accuracy.py --batch <tools/thermal_batch.py dir> --reference <reference.npz>
           --output-root <dir> [--background pass_0004]
replays each recorded pass (fusion.replay.replay_pass, CPU) when its fusion output is missing, then writes report.json,
report.md and plots. Pure functions below are unit-tested without Isaac Sim.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from portal_core.config.cli import add_output_root, output_root_overrides
from fusion.lidar.background import Background
from fusion.replay import replay_pass
from portal_core import Run
from portal_core.config import load_config
from portal_core.runs.truth import cart_trajectory_path, load_thermal_events

FAULT_PART_PREFIX = {'hot_bearing': 'bearing', 'hot_wheel': 'wheel'}


def expected_part(defect: dict) -> str:
    """Fusion nominal part name of an injected fault (fusion.yaml thermal.nominal_parts naming)."""
    return f"{FAULT_PART_PREFIX[defect['type']]}_{int(defect['axle'])}_{defect['side']}"


def part_errors(fused_c, truth_c, observed, groups, percentile: float) -> dict:
    """Per group statistics of fused - truth over voxels with a truth value (matched). groups: label per voxel
    (None = unmatched, not scored). Observed fraction = observed voxels / matched voxels of the group."""
    fused_c, truth_c = np.asarray(fused_c, float), np.asarray(truth_c, float)
    observed = np.asarray(observed, bool)
    labels = np.asarray(groups, dtype=object)
    out = {}
    for g in sorted({x for x in labels if x is not None}):
        sel = labels == g
        obs = sel & observed & np.isfinite(fused_c)
        err = fused_c[obs] - truth_c[obs]
        a = np.abs(err)
        out[g] = dict(voxels=int(sel.sum()), observed=int(obs.sum()),
                      observed_fraction=float(obs.sum() / sel.sum()) if sel.any() else None,
                      median_abs_c=float(np.median(a)) if len(a) else None,
                      p_abs_c=float(np.percentile(a, percentile)) if len(a) else None,
                      max_abs_c=float(a.max()) if len(a) else None,
                      median_signed_c=float(np.median(err)) if len(err) else None,
                      truth_median_c=float(np.median(truth_c[sel])) if sel.any() else None,
                      fused_median_c=float(np.median(fused_c[obs])) if len(a) else None)
    return out


def score_hotspots(hotspots: list, defect: dict | None, fault_centroid, x_offset_m: float, max_m: float) -> dict:
    """Detection, localisation and false alarms of one pass. Hotspot centroid_cart_m is in fusion's cart frame
    (reference frame + x_offset_m along X)."""
    want = expected_part(defect) if defect else None
    hits, false = [], []
    for h in hotspots:
        c = np.asarray(h['centroid_cart_m'], float) - np.array([x_offset_m, 0.0, 0.0])
        if want is not None and h.get('part') == want:
            err = None if fault_centroid is None else float(np.linalg.norm(c - np.asarray(fault_centroid, float)))
            hits.append(dict(id=h['id'], part=h['part'], localisation_m=err, delta_c=h.get('delta_c'),
                             t_peak_c=h.get('t_peak_c'), n_voxels=h.get('n_voxels')))
        else:
            false.append(dict(id=h['id'], part=h.get('part'), side=h.get('side'), delta_c=h.get('delta_c'),
                              t_peak_c=h.get('t_peak_c'), n_voxels=h.get('n_voxels')))
    best = min(hits, key=lambda x: np.inf if x['localisation_m'] is None else x['localisation_m']) if hits else None
    return dict(expected_part=want, detected=bool(hits) if want else None,
                localised=(best is not None and best['localisation_m'] is not None and best['localisation_m'] <= max_m)
                if want else None,
                localisation_m=best['localisation_m'] if best else None, detection=best,
                false_alarms=len(false), false_alarm_details=false)


def summarise(passes: list[dict], percentile: float) -> dict:
    """Batch table per scenario (hot_bearing, hot_wheel, healthy)."""
    out = {}
    for scen in sorted({p['scenario'] for p in passes}):
        ps = [p for p in passes if p['scenario'] == scen]
        det = [p['hotspots']['detected'] for p in ps if p['hotspots']['detected'] is not None]
        loc = [p['hotspots']['localisation_m'] for p in ps if p['hotspots']['localisation_m'] is not None]
        fault = [p['parts']['fault'] for p in ps if 'fault' in p['parts'] and p['parts']['fault']['observed']]
        groups = {}
        for p in ps:
            for g, v in p['parts'].items():
                if v['observed']:
                    groups.setdefault(g, []).append(v)
        out[scen] = dict(
            passes=len(ps),
            detection_rate=float(np.mean(det)) if det else None, detected=int(sum(det)), with_fault=len(det),
            localised=int(sum(1 for p in ps if p['hotspots']['localised'])),
            localisation_m_median=float(np.median(loc)) if loc else None,
            localisation_m_max=float(np.max(loc)) if loc else None,
            false_alarms=int(sum(p['hotspots']['false_alarms'] for p in ps)),
            false_alarms_per_pass=float(np.mean([p['hotspots']['false_alarms'] for p in ps])),
            fault_fused_minus_truth_c_median=float(np.median([f['median_signed_c'] for f in fault])) if fault else None,
            parts={g: dict(passes=len(v), observed_fraction_median=float(np.median([x['observed_fraction'] for x in v])),
                           median_abs_c_median=float(np.median([x['median_abs_c'] for x in v])),
                           p_abs_c_median=float(np.median([x['p_abs_c'] for x in v])),
                           max_abs_c_max=float(np.max([x['max_abs_c'] for x in v])),
                           median_signed_c_median=float(np.median([x['median_signed_c'] for x in v])))
                   for g, v in sorted(groups.items())})
    return dict(percentile=percentile, scenarios=out)


# ---- recorded passes (truth read here only) -------------------------------------------------------------------------
def truth_apparent(run: Path) -> tuple[dict, dict]:
    """prim path -> (apparent_c, part rule, fault) from truth/thermal_events.json (mean apparent over streams)."""
    ev = load_thermal_events(run)
    acc = {}
    for st in ev['streams'].values():
        for prim, v in st['parts'].items():
            acc.setdefault(prim, []).append(v)
    table = {p: dict(apparent_c=float(np.mean([v['apparent_c'] for v in vs])), part=vs[0]['part'], fault=vs[0]['fault'])
             for p, vs in acc.items()}
    return table, ev


def evaluate_pass(run: Path, fusion: Path, reference_path: Path, cfg, scenario: str) -> dict:
    from evaluation.colour_accuracy import nearest_surface, truth_alignment
    from portal_core.sensors.thermal import decode_thermal_layer
    tc = cfg.evaluation.thermal_accuracy
    manifest = json.loads((run / 'manifest.json').read_text(encoding='utf-8'))
    results = json.loads((fusion / 'results.json').read_text(encoding='utf-8'))
    if results['summary']['pass_id'] != manifest['pass_id']:
        raise ValueError('run/fusion pass_id mismatch')
    defects = manifest['plan'].get('defects') or []
    if len(defects) > 1:
        raise ValueError('one fault per pass expected (D9)')
    defect = defects[0] if defects else None
    anchor = truth_alignment(cart_trajectory_path(run), results['scans'])
    layer = json.loads((fusion / 'thermal_layer.json').read_text(encoding='utf-8'))
    rows = np.load(fusion / 'cart_cloud_thermal_rows.npy')
    arrays = decode_thermal_layer(layer)
    if len(arrays['temperature']) != len(rows):
        raise ValueError('thermal layer and rows differ in length')
    truth, _ = truth_apparent(run)
    with np.load(reference_path, allow_pickle=False) as ref:
        meta = json.loads(str(ref['metadata']))
        if not meta['asset_sha256'].startswith(manifest['scene']['cart_asset_sha16']):
            raise ValueError('reference cart asset hash differs from the recording')
        points = rows[:, :3].astype(float).copy()
        points[:, 0] -= anchor['x_offset_m']
        distance, triangle, _ = nearest_surface(points, ref['triangles'], tc.query_batch_size)
        prims = ref['parts'][triangle]
    matched = distance <= tc.surface_max_distance_m
    missing = sorted({str(p) for p in prims[matched]} - set(truth))
    if missing:
        raise ValueError(f'reference prims without truth temperature: {missing[:5]}')
    truth_c = np.array([truth[str(p)]['apparent_c'] if m else np.nan for p, m in zip(prims, matched)])
    groups = [truth[str(p)]['part'] if m else None for p, m in zip(prims, matched)]
    faulted = np.array([bool(m and truth[str(p)]['fault']) for p, m in zip(prims, matched)])
    fault_groups = ['fault' if f else None for f in faulted]
    stats = part_errors(arrays['temperature'], truth_c, arrays['observed'], groups, tc.error_percentile)
    stats.update(part_errors(arrays['temperature'], truth_c, arrays['observed'], fault_groups, tc.error_percentile))
    fault_centroid = points[faulted].mean(axis=0) if faulted.any() else None
    hs = score_hotspots(layer['hotspots'], defect, fault_centroid, anchor['x_offset_m'], tc.localisation_max_m)
    th = results['summary'].get('thermal') or {}
    return dict(pass_id=manifest['pass_id'], scenario=scenario, defect=defect, alignment=anchor,
                voxels=int(len(rows)), matched=int(matched.sum()), observed=int(arrays['observed'].sum()),
                coverage=th.get('coverage'), parts=stats, hotspots=hs,
                fault_centroid_m=None if fault_centroid is None else [float(v) for v in fault_centroid],
                truth_fault_apparent_c=sorted({round(truth[str(p)]['apparent_c'], 3) for p, f in zip(prims, faulted) if f}))


def replay(run: Path, out_root: Path, background: str) -> Path:
    """CPU replay of one recorded pass through online fusion; returns its fusion output directory.

    This called `tools/run_fusion.py` as a subprocess until 2026-12-20. A subprocess could not be driven from
    a test, reported a failure only as a captured CalledProcessError with the real traceback inside its stderr,
    and made evaluation/ depend on tools/, the entry-point layer. portal_core.runs.replay.replay_pass is the
    same fusion run as a library call, writing the same files.
    """
    existing = sorted(out_root.glob(f'{run.name}/fusion_online_replay_x0'))
    if existing and (existing[0] / 'thermal_layer.json').is_file():
        return existing[0]
    app_cfg = load_config(overrides=output_root_overrides(out_root, {'fusion': {'compute': {'backend': 'numpy'}}}))
    resources = app_cfg.resources
    bg = Background.from_empty_run(Run(resources.run_input(background)), app_cfg.as_dict()['sensors']['lidar'],
                                   app_cfg.as_dict()['fusion']['lidar_online']['background_voxel_m'],
                                   app_cfg.as_dict()['fusion']['lidar_online']['background_dilate_voxels'],
                                   resources=resources)
    out = replay_pass(Run(run), app_cfg=app_cfg, background=bg, rate=None)
    if not (out / 'thermal_layer.json').is_file():
        raise RuntimeError(f'{run}: fusion produced no thermal layer (does the pass have thermal streams?)')
    return out


def plots(report: dict, out: Path) -> list[str]:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    passes = report['passes']
    files = []
    # 1: per-part median |error| distribution over passes
    groups = sorted({g for p in passes for g in p['parts']})
    fig, ax = plt.subplots(figsize=(9, 4.5))
    data = [[p['parts'][g]['median_abs_c'] for p in passes if g in p['parts'] and p['parts'][g]['median_abs_c'] is not None]
            for g in groups]
    ax.boxplot(data, labels=groups)
    ax.set_ylabel('median |fused - truth apparent| per pass (°C)')
    ax.set_title(f"Thermal layer error per part ({len(passes)} passes, synthetic, placeholder temperatures)")
    fig.tight_layout()
    files.append(str(out / 'thermal_part_error.png'))
    fig.savefig(files[-1], dpi=120)
    plt.close(fig)
    # 2: fault part fused vs truth, detection outcome
    fig, ax = plt.subplots(figsize=(7, 5))
    for scen, mk in (('hot_bearing', 'o'), ('hot_wheel', 's')):
        ps = [p for p in passes if p['scenario'] == scen and 'fault' in p['parts'] and p['parts']['fault']['observed']]
        t = [p['parts']['fault']['truth_median_c'] for p in ps]
        f = [p['parts']['fault']['fused_median_c'] for p in ps]
        c = ['tab:green' if p['hotspots']['detected'] else 'tab:red' for p in ps]
        ax.scatter(t, f, marker=mk, c=c, label=scen, edgecolors='k')
    lim = [min(ax.get_xlim()[0], ax.get_ylim()[0]), max(ax.get_xlim()[1], ax.get_ylim()[1])]
    ax.plot(lim, lim, 'k--', lw=0.8)
    ax.set_xlabel('truth apparent temperature of faulted prims (°C, median)')
    ax.set_ylabel('fused temperature of faulted voxels (°C, median)')
    ax.set_title('Faulted part: fused vs truth (green = detected, red = missed)')
    ax.legend()
    fig.tight_layout()
    files.append(str(out / 'thermal_fault_fused_vs_truth.png'))
    fig.savefig(files[-1], dpi=120)
    plt.close(fig)
    # 3: localisation error and false alarms per pass
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4))
    idx = np.arange(len(passes))
    loc = [p['hotspots']['localisation_m'] * 1e3 if p['hotspots']['localisation_m'] is not None else np.nan for p in passes]
    a1.bar(idx, loc, color=['tab:blue' if p['scenario'] == 'hot_bearing' else 'tab:orange' for p in passes])
    a1.set_xticks(idx, [p['pass_id'][-2:] for p in passes], fontsize=7)
    a1.set_ylabel('localisation error (mm)')
    a1.set_title('Detected hotspot to faulted prims (blue bearing, orange wheel)')
    a2.bar(idx, [p['hotspots']['false_alarms'] for p in passes], color='tab:red')
    a2.set_xticks(idx, [p['scenario'][:4] for p in passes], fontsize=7, rotation=90)
    a2.set_ylabel('false alarms')
    a2.set_title('False alarms per pass')
    fig.tight_layout()
    files.append(str(out / 'thermal_localisation_false_alarms.png'))
    fig.savefig(files[-1], dpi=120)
    plt.close(fig)
    return files


def markdown(report: dict) -> str:
    s = report['summary']
    lines = [f"# M3 T6 thermal accuracy — {len(report['passes'])} passes", '',
             'Synthetic thermal (placeholder temperatures, D2); offline replay of recorded simulation, not hardware.', '',
             '| Scenario | Passes | Detected | Localised (≤ {:.0f} mm) | Localisation median / max (mm) | False alarms | '
             'Fault fused − truth (°C, median) |'.format(report['config']['localisation_max_m'] * 1e3),
             '|---|---|---|---|---|---|---|']
    f = lambda v, k=1: '—' if v is None else f'{v:.{k}f}'  # noqa: E731
    for scen, v in s['scenarios'].items():
        lines.append(f"| {scen} | {v['passes']} | {v['detected']}/{v['with_fault']} | {v['localised']} | "
                     f"{f(v['localisation_m_median'] and v['localisation_m_median'] * 1e3)} / "
                     f"{f(v['localisation_m_max'] and v['localisation_m_max'] * 1e3)} | {v['false_alarms']} | "
                     f"{f(v['fault_fused_minus_truth_c_median'], 2)} |")
    lines += ['', f"Per part (all passes; median over passes; |error| p{s['percentile']:g}):", '',
              '| Scenario | Part | Observed fraction | Median abs (°C) | p abs (°C) | Max abs (°C) | Median signed (°C) |',
              '|---|---|---|---|---|---|---|']
    for scen, v in s['scenarios'].items():
        for g, x in v['parts'].items():
            lines.append(f"| {scen} | {g} | {x['observed_fraction_median']:.2f} | {x['median_abs_c_median']:.2f} | "
                         f"{x['p_abs_c_median']:.2f} | {x['max_abs_c_max']:.1f} | {x['median_signed_c_median']:+.2f} |")
    return '\n'.join(lines) + '\n'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--batch', required=True, type=Path, help='tools/thermal_batch.py output directory')
    ap.add_argument('--reference', required=True, type=Path, help='tools/export_colour_reference.py output (.npz)')
    add_output_root(ap, required=True, type=Path)
    ap.add_argument('--background', default='pass_0004', help='empty-track pass (runtime.runs_root) for fusion')
    a = ap.parse_args(argv)
    cfg = load_config()
    plan = json.loads((a.batch / 'batch_plan.json').read_text(encoding='utf-8'))
    out = a.output_root.resolve()
    out.mkdir(parents=True, exist_ok=True)
    passes = []
    for e in plan['entries']:
        if not e.get('recorded'):
            print(f"[thermal_accuracy] {e['index']:02d} not recorded, skipped", flush=True)
            continue
        run = (a.batch / e['pass_id']).resolve()
        fusion = replay(run, out / 'fusion', a.background)
        r = evaluate_pass(run, fusion, a.reference, cfg, e['scenario'])
        r.update(seed=e['seed'], index=e['index'])
        passes.append(r)
        h = r['hotspots']
        print(f"[thermal_accuracy] {r['pass_id']} {e['scenario']:11s} expected {h['expected_part']} detected {h['detected']} "
              f"loc {h['localisation_m']} false {h['false_alarms']} fault err "
              f"{r['parts'].get('fault', {}).get('median_signed_c')}", flush=True)
    report = dict(source='offline replay of recorded simulation (synthetic thermal, placeholder temperatures); not hardware',
                  batch=str(a.batch.resolve()), plan=dict(base_seed=plan['base_seed'], rgb=plan['rgb'], batch=plan['batch']),
                  config=cfg.as_dict()['evaluation']['thermal_accuracy'], passes=passes,
                  summary=summarise(passes, cfg.evaluation.thermal_accuracy.error_percentile))
    report['plots'] = plots(report, out)
    (out / 'report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    (out / 'report.md').write_text(markdown(report), encoding='utf-8')
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')   # Windows consoles default to cp1252
    print(markdown(report))
    return 0


if __name__ == '__main__':
    sys.exit(main())
