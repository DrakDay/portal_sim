"""Run online dual-LiDAR fusion on a live capture or a recorded pass (no Isaac Sim needed).

  live:    python tools/run_fusion.py --live --background runs/pass_0004      (start before sim/capture.py --live)
  replay:  python tools/run_fusion.py --replay runs/pass_0005 --rate 1.0 --background runs/pass_0004
           --rate: 1.0 = deliver scans at simulation pace (real-time test), 0 = as fast as possible
           RGB frames of the replayed pass are fed in acquisition order for RGB colouring (--no-rgb disables;
           --rgb-lossless samples the recorded PNG instead of the display JPEG the gateway uses).
Writes <output root>/<pass_id>/fusion_online_<live|replay>/results.json, cart_cloud.npy and, with RGB colouring,
cart_cloud_rgb.npz (rows, rgb, count, coloured, range_m).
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
from portal_core.live import acquisition  # noqa: E402
from fusion.background import Background  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402

logger = logging.getLogger(__name__)


def iter_live_scans_and_frames(source: LiveSource, *, feed_rgb: bool = True):
    """Live scans and current-acquisition instrument RGB frames from LiveSource.iter_messages()."""
    acq = acquisition(source.generation, source.epoch)
    for msg in source.iter_messages():
        kind = msg.get('type')
        if kind == 'scan':
            if msg.get('acq') != acq:
                continue
            scan = dict(msg)
            del scan['type'], scan['acq']
            yield scan
        elif kind == 'frame' and feed_rgb:
            if msg.get('acq') != acq:
                continue
            entry = msg.get('entry') or {}
            if entry.get('instrument') and msg.get('jpeg') is not None and 'stream' in entry:
                yield dict(kind='frame', stream=entry['stream'], entry=entry, jpeg=msg['jpeg'])


def iter_scans_and_frames(run: Run, rate: float | None, *, lossless: bool):
    """Scans (by t_end) and RGB frames (by sim_t) of a recorded pass in acquisition order, like the gateway replay."""
    items = sorted([(e['t_end'], 1, s, e) for s in run.lidar_streams for e in run.scans(s)]
                   + [(e['sim_t'], 0, s, e) for s in run.rgb_streams for e in run.frames(s)], key=lambda i: i[:3])
    wall0, t0 = time.time(), items[0][0] if items else 0.0
    for t, is_scan, stream, entry in items:
        if rate:
            delay = wall0 + (t - t0) / rate - time.time()
            if delay > 0:
                time.sleep(delay)
        now = time.time()
        if is_scan:
            yield dict(stream=stream, entry=entry, points=run.load_scan(stream, entry), received_wall=now,
                       published_wall=now if not rate else wall0 + (t - t0) / rate)
        elif lossless:
            yield dict(kind='frame', stream=stream, entry=entry, rgb=run.load_rgb(stream, entry))
        else:
            yield dict(kind='frame', stream=stream, entry=dict(entry, camera=run.manifest['calibration'][stream]),
                       jpeg=run.frame_jpeg(stream, entry))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--background', help='empty-track pass for static background removal')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--no-rgb', action='store_true', help='do not feed RGB frames (disable RGB colouring)')
    ap.add_argument('--rgb-lossless', action='store_true', help='replay: sample colour from the PNG, not the display JPEG')
    ap.add_argument('--connect-timeout', type=float, help='live: seconds to wait for sim/capture.py --live')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--use-current-lidar-config', action='store_true', help='override recorded LiDAR hardware with the resolved sensors config')
    ap.add_argument('--compute-backend', choices=('numpy', 'gpu'), help='override fusion.compute.backend')
    a = ap.parse_args()
    if a.live and a.rgb_lossless:
        ap.error('--rgb-lossless is only supported with --replay (the live channel carries display JPEGs)')
    runtime = {}
    if a.output_root is not None:
        runtime['output_root'] = a.output_root
    if a.connect_timeout is not None:
        runtime['live'] = {'fusion_connect_timeout_s': a.connect_timeout}
    overrides = {}
    if runtime:
        overrides['runtime'] = runtime
    if a.no_rgb:
        overrides.setdefault('fusion', {})['rgb_colour'] = {'enabled': False}
    if a.compute_backend:
        overrides.setdefault('fusion', {})['compute'] = {'backend': a.compute_backend}
    app_cfg = load_config(overrides=overrides or None)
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
        manifest, mode = source.manifest, 'live'
        scans = iter_live_scans_and_frames(source, feed_rgb=not a.no_rgb)
    else:
        run = Run(resources.run_input(a.replay))
        manifest, mode = run.manifest, f'replay_x{a.rate:g}'
        scans = (run.iter_scans(rate=a.rate or None) if a.no_rgb or not run.rgb_streams
                 else iter_scans_and_frames(run, a.rate or None, lossless=a.rgb_lossless))
    log = logging.LoggerAdapter(logger, {'run_id': manifest['pass_id']})
    if a.live:
        log.info('Connected to %s:%s', live.host, live.port)
    fusion = OnlineLidarFusion(manifest, lidar_cfg, fusion_config['fusion'], fusion_config['portal'], bg,
                               override_lidar=a.use_current_lidar_config, compute_device=app_cfg.runtime.gpu_device)
    wall0 = time.perf_counter()
    frame_s = []
    for scan in scans:
        if scan.get('kind') == 'frame':
            f0 = time.perf_counter()
            fusion.add_frame(scan['stream'], scan['entry'], jpeg=scan.get('jpeg'), rgb=scan.get('rgb'))
            frame_s.append(time.perf_counter() - f0)
            continue
        r = fusion.process(scan)
        if not a.quiet:
            v = '   -  ' if r['v_est'] is None else f"{r['v_est']:+.3f}"
            log.info('%-11s t %6.2f  fg %5d  v %s m/s  acc %6d  proc %5.1f ms  latency %6.1f ms',
                     r['stream'], r['t_start'], r['foreground'], v, r['accumulated'],
                     r['proc_s'] * 1e3, r['latency_s'] * 1e3)
    f0 = time.perf_counter()
    flushed = fusion.flush_colour()                   # deferred colour work is part of the end-to-end cost
    flush_s = time.perf_counter() - f0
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
                   lidar_devices=lidar_provenance(fusion.devices), lidar_config_override=a.use_current_lidar_config,
                   compute=fusion.compute.describe())
    rows, colour = fusion.coloured_cart_cloud()
    fusion.close()
    if colour is not None:
        cs = np.array([r['colour']['colour_s'] for r in res if r.get('colour') and r['colour'].get('colour_s') is not None])
        summary['rgb_colour'] = dict(colour['summary'], frames_fed=len(frame_s),
                                     colour_ms_p50=round(float(np.median(cs)) * 1e3, 2) if len(cs) else None,
                                     colour_ms_p95=round(float(np.percentile(cs, 95)) * 1e3, 2) if len(cs) else None,
                                     colour_ms_max=round(float(cs.max()) * 1e3, 2) if len(cs) else None,
                                     final_flush=dict(scans=flushed, ms=round(flush_s * 1e3, 2)),
                                     source='png' if a.rgb_lossless else ('live_jpeg' if a.live else 'display_jpeg'))
    out = resources.result_dir(manifest['pass_id'], f'fusion_online_{mode}')
    out.mkdir(parents=True, exist_ok=True)
    resources.writable(out / 'results.json').write_text(
        json.dumps(dict(summary=summary, scans=res, resolved_config=fusion_config), indent=1), encoding='utf-8')
    np.save(resources.writable(out / 'cart_cloud.npy'), fusion.cart_cloud())
    if colour is not None:
        np.savez(resources.writable(out / 'cart_cloud_rgb.npz'), rows=rows, rgb=colour['rgb'], count=colour['count'],
                 coloured=colour['coloured'], range_m=colour['range_m'])
    log.info('Fusion summary %s', json.dumps(summary))


if __name__ == '__main__':
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter('%(levelname)s [run_id=%(run_id)s] %(message)s', defaults={'run_id': '-'}))
    logging.basicConfig(level=logging.INFO, handlers=[handler])
    main()
