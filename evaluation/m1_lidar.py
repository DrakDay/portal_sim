"""M1 dual-LiDAR evaluation report (SENSOR_FUSION §6 M1 evidence). Reads truth; no Isaac Sim.

usage: python evaluation/m1_lidar.py --cart runs/pass_0005 --empty runs/pass_0004 [--fusion <dir with results.json>]...
Writes <output root>/<cart pass>/evaluation_m1/report.json and report.md.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import Run, select_mask, sensor_to_portal  # noqa: E402
from portal_core.config import ResourceRoots, load_config  # noqa: E402
from portal_core.lidar import DeviceParameters, lidar_provenance, resolve_lidar_devices  # noqa: E402
from fusion.background import Background  # noqa: E402

CLASSES = (('cart', '/World/Cart'), ('room proxy (3DGS re-cast)', '/World/LidarProxy'), ('rails', '/World/Rails'),
           ('portal frame', '/World/Portal/frame'), ('sensor housings', '/World/Portal/sensors'))


def class_of(path: str) -> str:
    if path.startswith('<'):
        return '3DGS (not replaced)'
    for name, prefix in CLASSES:
        if path.startswith(prefix):
            return name
    return 'other'


def load_truth(run_dir: Path):
    prims = json.loads((run_dir / 'truth/lidar_hit_prims.json').read_text(encoding='utf-8'))
    table = [prims[str(i)] for i in range(len(prims))]
    return np.array([class_of(p) for p in table], dtype=object), np.array([p.endswith(' [raycast]') for p in table])


def hits(run_dir: Path, stream: str, entry: dict) -> np.ndarray:
    return np.load(run_dir / 'truth' / f"{stream}_hits_{entry['t_start']:010.6f}.npy")


def capture_section(run: Run, full: dict) -> dict:
    d = full['capture_diagnostics']
    out = dict(wall_s=d['wall_time_s'], sim_s=d['sim_time_s'], realtime_factor=d['realtime_factor'],
               gs_returns={k: v for k, v in d.get('gs_returns', {}).items() if k != 'raycast_vs_rtx_on_mesh_hits'})
    val = d.get('gs_returns', {}).get('raycast_vs_rtx_on_mesh_hits', [])
    if val:
        out['raycast_vs_rtx_abs_dr_median_m'] = float(np.median([v['abs_dr_median_m'] for v in val if v['abs_dr_median_m'] is not None]))
    for s in run.lidar_streams:
        sc = run.scans(s)
        pts = [e['points'] for e in sc]
        out[s] = dict(scans=len(sc), dropped=d[s]['scans_dropped_warmup_or_boundary'], monotonic=d[s]['times_monotonic'],
                      empty_outputs=d[s]['empty_outputs'], points_per_scan=[min(pts), int(np.median(pts)), max(pts)],
                      t_range=[sc[0]['t_start'], sc[-1]['t_end']],
                      rings_without_returns=full['devices'][s]['rings_without_returns'])
    return out


def rings_and_classes(run_dir: Path, run: Run, lidar_cfg: dict, cls: np.ndarray, *, override_lidar: bool = False) -> dict:
    out = {}
    devices = resolve_lidar_devices(run.manifest, lidar_cfg, override=override_lidar)
    for s in run.lidar_streams:
        prof = devices[s].profile(run.manifest['devices'][s])
        ring_counts = np.zeros(run.manifest['devices'][s]['native_channels'], int)
        cnt, cart_range = {}, []
        for e in run.scans(s):
            p, h = run.load_scan(s, e), hits(run_dir, s, e)
            ring_counts += np.bincount(p['ring'], minlength=len(ring_counts))[:len(ring_counts)]
            for c, n in zip(*np.unique(cls[h], return_counts=True)):
                cnt[c] = cnt.get(c, 0) + int(n)
            m = cls[h] == 'cart'
            cart_range.append(np.sqrt(p['x'][m].astype(float) ** 2 + p['y'][m] ** 2 + p['z'][m] ** 2))
        total = sum(cnt.values())
        cr = np.concatenate(cart_range) if cart_range else np.zeros(0)
        kept = prof.kept_rings()
        out[s] = dict(
            hit_classes={k: dict(points=v, share=round(v / total, 4)) for k, v in sorted(cnt.items(), key=lambda kv: -kv[1])},
            native_rings_with_returns=int((ring_counts > 0).sum()), native_rings=len(ring_counts),
            profile_rings=len(kept), profile_rings_with_returns=int((ring_counts[kept] > 0).sum()),
            returns_per_ring_per_scan=[round(float(x), 1) for x in np.percentile(ring_counts / len(run.scans(s)), [0, 50, 100])],
            cart_hits=int(len(cr)),
            cart_hits_by_range_m={'<0.3': int((cr < 0.3).sum()), '0.3-0.5': int(((cr >= 0.3) & (cr < 0.5)).sum()),
                                  '0.5-1.0': int(((cr >= 0.5) & (cr < 1.0)).sum()), '>=1.0': int((cr >= 1.0).sum())},
            cart_hits_lost_with_rev7_min_0p5_m=round(float((cr < 0.5).mean()), 4) if len(cr) else None)
    return out


def static_jitter(run: Run, devices: dict[str, DeviceParameters]) -> dict:
    """Same (ring, azimuth column) in consecutive scans of the empty pass."""
    out = {}
    for s in run.lidar_streams:
        columns = devices[s].values['horizontal_resolution']
        sc, d = run.scans(s), []
        for a, b in zip(sc[10:30], sc[11:31]):
            cells = []
            for e in (a, b):
                p = run.load_scan(s, e)
                r = np.sqrt(p['x'].astype(float) ** 2 + p['y'] ** 2 + p['z'] ** 2)
                col = np.round((np.degrees(np.arctan2(p['y'], p['x'])) % 360) / 360 * columns).astype(int) % columns
                key = p['ring'].astype(np.int64) * columns + col
                k, first = np.unique(key, return_index=True)
                cells.append(dict(zip(k.tolist(), r[first].tolist())))
            common = cells[0].keys() & cells[1].keys()
            d.extend(abs(cells[1][k] - cells[0][k]) for k in common)
        d = np.asarray(d)
        out[s] = dict(cells=int(len(d)), abs_dr_median_mm=round(float(np.median(d)) * 1e3, 2),
                      abs_dr_p90_mm=round(float(np.percentile(d, 90)) * 1e3, 2), share_over_5cm=round(float((d > 0.05).mean()), 4))
    return out


def background_section(cart_dir: Path, run: Run, empty: Run, cfg: dict, cls: np.ndarray, *,
                       resources: ResourceRoots, override_lidar: bool = False) -> dict:
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    bg = Background.from_empty_run(empty, lidar_cfg, fc['background_voxel_m'], fc['background_dilate_voxels'],
                                   resources=resources, override_lidar=override_lidar)
    devices = resolve_lidar_devices(run.manifest, lidar_cfg, override=override_lidar)
    cart, env = cfg['portal']['cart'], cfg['portal']['envelope']
    half_y, ztop = cart['width_y'] / 2 + env['lateral_tolerance'], cart['height'] + env['vertical_tolerance']
    bands = [(-0.02, 0.02), (0.02, 0.06), (0.06, 0.10), (0.10, 0.20), (0.20, 0.30)]
    kept = {b: [0, 0] for b in bands}
    fg_total, fg_cart = 0, 0
    for s in run.lidar_streams:
        prof = devices[s].profile(run.manifest['devices'][s])
        T = run.sensor_to_portal(s)
        for e in run.scans(s):
            p, h = run.load_scan(s, e), hits(cart_dir, s, e)
            m = select_mask(p, prof)
            xyz, c = sensor_to_portal(p[m], T), cls[h[m]]
            notbg = ~bg.contains(xyz)
            corr = (np.abs(xyz[:, 1]) <= half_y) & (xyz[:, 2] >= fc['corridor_z_floor_m']) & (xyz[:, 2] <= ztop)
            fg = notbg & corr
            fg_total += int(fg.sum()); fg_cart += int((fg & (c == 'cart')).sum())
            for b in bands:
                inb = (c == 'cart') & (xyz[:, 2] >= b[0]) & (xyz[:, 2] < b[1])
                kept[b][0] += int(inb.sum()); kept[b][1] += int((inb & notbg).sum())
    return dict(background=dict(pass_id=empty.pass_id, voxel_m=fc['background_voxel_m'], dilate=fc['background_dilate_voxels']),
                cart_points_kept_by_height={f'{b[0]:+.2f}..{b[1]:+.2f}': dict(cart=v[0], kept=v[1], share=round(v[1] / max(v[0], 1), 4))
                                            for b, v in kept.items()},
                foreground_points=fg_total, foreground_cart_share=round(fg_cart / max(fg_total, 1), 4))


def fusion_section(cart_dir: Path, fusion_dir: Path, bbox: list, *, resources: ResourceRoots) -> dict:
    res = json.loads((fusion_dir / 'results.json').read_text(encoding='utf-8'))
    summary = res['summary']
    pass_id = summary['pass_id']
    manifest = fusion_dir.parent / 'manifest.json'
    if not manifest.is_file():
        cart_manifest = cart_dir / 'manifest.json'
        cart_id = json.loads(cart_manifest.read_text(encoding='utf-8'))['pass_id']
        output_pass = resources.run_input(pass_id)
        manifest = cart_manifest if cart_id == pass_id else output_pass / 'manifest.json'
    plan = json.loads(manifest.read_text(encoding='utf-8'))['plan']
    t0, t1 = plan['motion_window_s']
    margin = 0.5                                                        # skip bootstrap and the stop transition
    v = np.array([r['v_est'] for r in res['scans'] if r['v_est'] is not None and t0 + margin <= r['t_start'] <= t1 - margin])
    err = v - plan['speed_mps']
    c = np.load(fusion_dir / 'cart_cloud.npy')
    lo, hi = np.percentile(c[:, :3], 0.5, axis=0), np.percentile(c[:, :3], 99.5, axis=0)
    size, ref = hi - lo, np.asarray(bbox[1]) - np.asarray(bbox[0])
    s = summary
    return dict(mode=s['mode'], scans=s['scans'], per_period_ms_p95=s['per_period_ms_p95'], per_period_ms_max=s['per_period_ms_max'],
                periods_over_budget=s['periods_over_budget'], budget_ms=s['budget_ms'], latency_ms_p50=s['latency_ms_p50'],
                latency_ms_p95=s['latency_ms_p95'], lidar_devices=s.get('lidar_devices'),
                lidar_config_override=s.get('lidar_config_override'),
                speed=dict(truth_mps=plan['speed_mps'], n=int(len(v)), mean_error_mps=round(float(err.mean()), 4),
                           rmse_mps=round(float(np.sqrt((err ** 2).mean())), 4), max_abs_error_mps=round(float(np.abs(err).max()), 4)),
                cart_cloud=dict(points=int(len(c)), extent_p0_5_p99_5_m=[round(float(x), 3) for x in size],
                                bbox_m=[round(float(x), 3) for x in ref], error_m=[round(float(x), 3) for x in size - ref],
                                z_min_m=round(float(c[:, 2].min()), 3)))


def to_md(r: dict) -> str:
    L = [f"# M1 dual-LiDAR evaluation — {r['cart_pass']} (background {r['empty_pass']})", '',
         'Simulation results (Isaac Sim RTX LiDAR).', '']
    if 'lidar_devices' in r:
        for label, devices in r['lidar_devices'].items():
            for stream, device in devices.items():
                v = device['values']
                L.append(f"- {label} {stream}: {v['revision']} · {v['channels']} channels · {v['min_range_m']} m minimum · "
                         f"{v['horizontal_resolution']} columns at {v['rotation_hz']} Hz ({device['sources']['channels']})")
        L.append('')
    def table(title, rows, head):
        L.extend([f'## {title}', '', '| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)])
        L.extend('| ' + ' | '.join(str(x) for x in row) + ' |' for row in rows)
        L.append('')
    c = r['capture']
    table('Capture', [[s, v['scans'], v['dropped'], v['monotonic'], v['empty_outputs'], v['points_per_scan'], v['rings_without_returns']]
                      for s, v in c.items() if s.startswith('lidar_')],
          ['stream', 'scans', 'dropped (warm-up/boundary)', 'monotonic t', 'empty outputs', 'points/scan min/med/max', 'rings without returns'])
    L.append(f"3DGS returns: {c['gs_returns']}; re-cast vs RTX on mesh hits |dr| median {c.get('raycast_vs_rtx_abs_dr_median_m', 0) * 1e3:.2f} mm; "
             f"{c['sim_s']} s simulated in {c['wall_s']} s wall.\n")
    rc = r['rings_and_classes']
    table('Rings and hit classes (truth)', [[s, f"{v['native_rings_with_returns']}/{v['native_rings']}", f"{v['profile_rings_with_returns']}/{v['profile_rings']}",
                                              v['returns_per_ring_per_scan'], '; '.join(f"{k} {d['share']:.1%}" for k, d in v['hit_classes'].items())]
                                             for s, v in rc.items()],
          ['stream', 'native rings with returns', 'profile rings with returns', 'returns/ring/scan min/med/max', 'hit classes'])
    table('Near field (cart hits by range)', [[s, v['cart_hits'], v['cart_hits_by_range_m'], f"{v['cart_hits_lost_with_rev7_min_0p5_m']:.1%}"]
                                              for s, v in rc.items()], ['stream', 'cart hits', 'by range (m)', 'lost with REV7 0.5 m'])
    table('Static jitter (empty pass, consecutive scans)', [[s, v['cells'], v['abs_dr_median_mm'], v['abs_dr_p90_mm'], f"{v['share_over_5cm']:.2%}"]
                                                            for s, v in r['static_jitter'].items()],
          ['stream', 'cells', '|dr| median mm', '|dr| p90 mm', '> 5 cm'])
    b = r['background']
    table('Background removal', [[k, v['cart'], v['kept'], f"{v['share']:.1%}"] for k, v in b['cart_points_kept_by_height'].items()],
          ['cart z band (m)', 'cart points after device filtering', 'kept', 'share'])
    L.append(f"Foreground purity: {b['foreground_cart_share']:.2%} of {b['foreground_points']} corridor foreground points are cart.\n")
    for f in r['fusion']:
        table(f"Online fusion — {f['mode']}", [[f['scans'], f"{f['per_period_ms_p95']} / {f['per_period_ms_max']}", f['periods_over_budget'],
                                               f"{f['latency_ms_p50']} / {f['latency_ms_p95']}", f"{f['speed']['mean_error_mps']:+.4f} / {f['speed']['rmse_mps']:.4f} / {f['speed']['max_abs_error_mps']:.4f}",
                                               f"{f['cart_cloud']['extent_p0_5_p99_5_m']} vs {f['cart_cloud']['bbox_m']}"]],
              ['scans', f"per-period ms p95 / max (budget {f['budget_ms']:g})", 'periods over budget', 'latency ms p50 / p95', 'speed error mean / RMSE / max (m/s)',
               'cart extent p0.5–p99.5 vs bbox (m)'])
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cart', required=True); ap.add_argument('--empty', required=True)
    ap.add_argument('--fusion', action='append', default=[], help='fusion_online_* directory (repeatable)')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--use-current-lidar-config', action='store_true', help='override recorded LiDAR hardware with the resolved sensors config')
    a = ap.parse_args()
    overrides = {'runtime': {'output_root': a.output_root}} if a.output_root is not None else None
    app_cfg = load_config(overrides=overrides)
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    cart_dir, empty_dir = resources.run_input(a.cart), resources.run_input(a.empty)
    run, empty = Run(cart_dir), Run(empty_dir)
    lc, override = cfg['sensors']['lidar'], a.use_current_lidar_config
    cart_devices = resolve_lidar_devices(run.manifest, lc, override=override)
    empty_devices = resolve_lidar_devices(empty.manifest, lc, override=override)
    full = json.loads((cart_dir / 'manifest.json').read_text(encoding='utf-8'))
    cls, _ = load_truth(cart_dir)
    bbox = json.loads((ROOT / cfg['portal']['scene']['output']).with_suffix('.json').read_text(encoding='utf-8'))['clearance']['cart_bbox']
    report = dict(cart_pass=run.pass_id, empty_pass=empty.pass_id, capture=capture_section(run, full),
                  lidar_config_override=override, resolved_config=cfg,
                  lidar_devices=dict(cart=lidar_provenance(cart_devices), empty=lidar_provenance(empty_devices)),
                  rings_and_classes=rings_and_classes(cart_dir, run, lc, cls, override_lidar=override),
                  static_jitter=static_jitter(empty, empty_devices),
                  background=background_section(cart_dir, run, empty, cfg, cls, resources=resources, override_lidar=override),
                  fusion=[fusion_section(cart_dir, ROOT / f, bbox, resources=resources) for f in a.fusion])
    out = resources.result_dir(run.pass_id, 'evaluation_m1')
    out.mkdir(parents=True, exist_ok=True)
    resources.writable(out / 'report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    resources.writable(out / 'report.md').write_text(to_md(report), encoding='utf-8')
    print(to_md(report))


if __name__ == '__main__':
    main()
