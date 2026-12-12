"""Run online dual-LiDAR fusion on a live capture or a recorded pass (no Isaac Sim needed).

  live:    python tools/run_fusion.py --live --background runs/pass_0002      (start before sim/capture.py --live)
  replay:  python tools/run_fusion.py --replay runs/pass_0003 --rate 1.0 --background runs/pass_0002
           --rate: 1.0 = deliver scans at simulation pace (real-time test), 0 = as fast as possible
Writes <output root>/<pass_id>/fusion_online_<live|replay>/results.json and cart_cloud.npy.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import LiveSource, Run  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.lidar import lidar_provenance  # noqa: E402
from fusion.background import Background  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402

logger = logging.getLogger(__name__)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--background', help='empty-track pass for static background removal')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--connect-timeout', type=float, help='live: seconds to wait for sim/capture.py --live')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--use-current-lidar-config', action='store_true', help='override recorded LiDAR hardware with the resolved sensors config')
    a = ap.parse_args()
    runtime = {}
    if a.output_root is not None:
        runtime['output_root'] = a.output_root
    if a.connect_timeout is not None:
        runtime['live'] = {'fusion_connect_timeout_s': a.connect_timeout}
    app_cfg = load_config(overrides={'runtime': runtime} if runtime else None)
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    cart, envelope = cfg['portal']['cart'], cfg['portal']['envelope']
    fusion_config = dict(fusion=cfg['fusion'], portal=dict(cart=dict(width_y=cart['width_y'], height=cart['height']),
                                                         envelope=envelope))
    bg = Background.from_empty_run(Run(resources.run_input(a.background)), lidar_cfg, fc['background_voxel_m'],
                                   fc['background_dilate_voxels'], resources=resources,
                                   override_lidar=a.use_current_lidar_config) \
        if a.background else None
    if a.live:
        live = app_cfg.runtime.live
        source = LiveSource(live.host, live.port, connect_timeout_s=live.fusion_connect_timeout_s, settings=live)
        manifest, scans, mode = source.manifest, source.iter_scans(), 'live'
    else:
        run = Run(resources.run_input(a.replay))
        manifest, scans, mode = run.manifest, run.iter_scans(rate=a.rate or None), f'replay_x{a.rate:g}'
    log = logging.LoggerAdapter(logger, {'run_id': manifest['pass_id']})
    if a.live:
        log.info('Connected to %s:%s', live.host, live.port)
    fusion = OnlineLidarFusion(manifest, lidar_cfg, fusion_config['fusion'], fusion_config['portal'], bg,
                               override_lidar=a.use_current_lidar_config)
    wall0 = time.perf_counter()
    for scan in scans:
        r = fusion.process(scan)
        if not a.quiet:
            v = '   -  ' if r['v_est'] is None else f"{r['v_est']:+.3f}"
            log.info('%-11s t %6.2f  fg %5d  v %s m/s  acc %6d  proc %5.1f ms  latency %6.1f ms',
                     r['stream'], r['t_start'], r['foreground'], v, r['accumulated'],
                     r['proc_s'] * 1e3, r['latency_s'] * 1e3)
    wall = time.perf_counter() - wall0
    res = fusion.results
    proc = np.array([r['proc_s'] for r in res]); lat = np.array([r['latency_s'] for r in res])
    # Budget per scan period: both LiDARs' scans of one period are processed sequentially.
    per_period = {}
    for r in res:
        per_period.setdefault(round(r['t_start'], 3), 0.0)
        per_period[round(r['t_start'], 3)] += r['proc_s']
    pp = np.array(list(per_period.values()))
    budget = fc['latency_budget_s']
    summary = dict(mode=mode, pass_id=manifest['pass_id'], scans=len(res), wall_s=round(wall, 2), background=bg.source if bg else None,
                   proc_ms_p50=round(float(np.median(proc)) * 1e3, 2), proc_ms_p95=round(float(np.percentile(proc, 95)) * 1e3, 2),
                   per_period_ms_p95=round(float(np.percentile(pp, 95)) * 1e3, 2), per_period_ms_max=round(float(pp.max()) * 1e3, 2),
                   budget_ms=budget * 1e3, periods_over_budget=int((pp > budget).sum()),
                   latency_ms_p50=round(float(np.median(lat)) * 1e3, 1), latency_ms_p95=round(float(np.percentile(lat, 95)) * 1e3, 1),
                   v_est_final=fusion.v_est, accumulated_points=len(fusion.acc_keys),
                   lidar_devices=lidar_provenance(fusion.devices), lidar_config_override=a.use_current_lidar_config)
    out = resources.result_dir(manifest['pass_id'], f'fusion_online_{mode}')
    out.mkdir(parents=True, exist_ok=True)
    resources.writable(out / 'results.json').write_text(
        json.dumps(dict(summary=summary, scans=res, resolved_config=fusion_config), indent=1), encoding='utf-8')
    np.save(resources.writable(out / 'cart_cloud.npy'), fusion.cart_cloud())
    log.info('Fusion summary %s', json.dumps(summary))


if __name__ == '__main__':
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter('%(levelname)s [run_id=%(run_id)s] %(message)s', defaults={'run_id': '-'}))
    logging.basicConfig(level=logging.INFO, handlers=[handler])
    main()
