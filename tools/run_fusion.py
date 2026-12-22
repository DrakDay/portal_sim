"""Run online dual-LiDAR fusion on a live capture or a recorded pass (no Isaac Sim needed).

  live:    python tools/run_fusion.py --live --background runs/pass_0004      (start before sim/capture.py --live)
  replay:  python tools/run_fusion.py --replay runs/pass_0005 --rate 1.0 --background runs/pass_0004
           --rate: 1.0 = deliver scans at simulation pace (real-time test), 0 = as fast as possible
           RGB frames of the replayed pass are fed in acquisition order for RGB colouring (--no-rgb disables).
           Replay colour source: fusion.rgb_colour.offline_source (png = recorded lossless PNG reduced to
           lossless_sample_width_px; jpeg = the display JPEG the gateway uses); --rgb-source overrides it
           (--rgb-lossless = --rgb-source png). Live always uses the live JPEG.
  experiments: --set rgb_colour.sampling=bilinear (repeatable fusion-section override, JSON value or bare string)
Writes <output root>/<pass_id>/fusion_online_<live|replay>/results.json, cart_cloud.npy, alert.json (Alert JSON of the
final fused cloud, fusion/decision.py) with alert_diagnostics.json and, with RGB colouring, cart_cloud_rgb.npz
(rows, rgb, count, coloured, range_m).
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
from portal_core.config.cli import add_output_root, output_root_overrides  # noqa: E402
from portal_core.config.views import fusion_portal_config  # noqa: E402
from portal_core.live import acquisition  # noqa: E402
from portal_core.runs.replay import iter_replay  # noqa: E402
from fusion.replay import drive_fusion, fusion_summary, write_fusion_output  # noqa: E402
from fusion.lidar.background import Background  # noqa: E402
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
        elif kind == 'audio':
            if msg.get('acq') == acq:
                yield dict(kind='audio', stream=msg['stream'], entry=msg['entry'], samples=msg['samples'])
        elif kind == 'frame':
            if msg.get('acq') != acq:
                continue
            entry = msg.get('entry') or {}
            if not feed_rgb and entry.get('kind') != 'thermal':
                continue
            if entry.get('instrument') and msg.get('jpeg') is not None and 'stream' in entry:
                yield dict(kind='frame', stream=entry['stream'], entry=entry, jpeg=msg['jpeg'])


def iter_scans_and_frames(run: Run, rate: float | None, *, lossless: bool, feed_rgb: bool = True):
    """Scans (by t_end), RGB and thermal frames (by sim_t) of a recorded pass in acquisition order, like the gateway
    replay. Thermal frames are fed at full rate and resolution as deg C (recorded png16_kelvin).

    The merging, pacing and per-modality shaping live in portal_core/runs/replay.py since the 2026-12-20
    split, so this entry point and Run.iter_scans cannot drift apart.
    """
    yield from iter_replay(run, rate, feed_rgb=feed_rgb, feed_thermal=True, feed_audio=True,
                           lossless=lossless)


def resolve_rgb_source(*, live: bool, configured: str, override: str | None) -> str:
    """Colour source of this run: 'live_jpeg' live; otherwise the command-line override or rgb_colour.offline_source
    ('png' = recorded lossless frames, 'jpeg' = display JPEG re-encoded like the gateway)."""
    return 'live_jpeg' if live else (override or configured)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--background', help='empty-track pass for static background removal')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--no-rgb', action='store_true', help='do not feed RGB frames (disable RGB colouring)')
    ap.add_argument('--rgb-source', choices=('png', 'jpeg'), help='replay: override fusion.rgb_colour.offline_source')
    ap.add_argument('--rgb-lossless', action='store_true', help='replay: same as --rgb-source png')
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                    help='fusion section override, e.g. --set rgb_colour.sampling=bilinear (JSON value or bare string)')
    ap.add_argument('--connect-timeout', type=float, help='live: seconds to wait for sim/capture.py --live')
    add_output_root(ap)
    ap.add_argument('--use-current-lidar-config', action='store_true', help='override recorded LiDAR hardware with the resolved sensors config')
    ap.add_argument('--compute-backend', choices=('numpy', 'gpu'), help='override fusion.compute.backend')
    a = ap.parse_args()
    if a.live and (a.rgb_lossless or a.rgb_source):
        ap.error('--rgb-lossless / --rgb-source are only supported with --replay (the live channel carries JPEGs)')
    if a.rgb_lossless and a.rgb_source == 'jpeg':
        ap.error('--rgb-lossless contradicts --rgb-source jpeg')
    overrides = output_root_overrides(a.output_root, {}) or {}
    if a.connect_timeout is not None:
        overrides['runtime'] = dict(overrides.get('runtime') or {},
                                    live={'fusion_connect_timeout_s': a.connect_timeout})
    if a.no_rgb:
        overrides.setdefault('fusion', {})['rgb_colour'] = {'enabled': False}
    if a.compute_backend:
        overrides.setdefault('fusion', {})['compute'] = {'backend': a.compute_backend}
    for item in a.set:
        key, value = item.split('=', 1)
        node = overrides.setdefault('fusion', {})
        *parents, leaf = key.split('.')
        for part in parents:
            node = node.setdefault(part, {})
        try:
            node[leaf] = json.loads(value)
        except json.JSONDecodeError:
            node[leaf] = value                                   # bare string, e.g. rgb_colour.sampling=bilinear
    app_cfg = load_config(overrides=overrides or None)
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    rgb_source = resolve_rgb_source(live=a.live, configured=cfg['fusion']['rgb_colour']['offline_source'],
                                    override='png' if a.rgb_lossless else a.rgb_source)
    # Fusion sees only the cart geometry it needs, and the result records exactly that subset.
    fusion_config = dict(fusion=cfg['fusion'], portal=fusion_portal_config(cfg['portal']))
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
        feed_rgb = not a.no_rgb and bool(run.rgb_streams)
        scans = iter_scans_and_frames(run, a.rate or None, lossless=rgb_source == 'png', feed_rgb=feed_rgb)
    log = logging.LoggerAdapter(logger, {'run_id': manifest['pass_id']})
    if a.live:
        log.info('Connected to %s:%s', live.host, live.port)
    fusion = OnlineLidarFusion(manifest, lidar_cfg, fusion_config['fusion'], fusion_config['portal'], bg,
                               override_lidar=a.use_current_lidar_config, compute_device=app_cfg.runtime.gpu_device)
    wall0 = time.perf_counter()

    def progress(r):
        v = '   -  ' if r['v_est'] is None else f"{r['v_est']:+.3f}"
        log.info('%-11s t %6.2f  fg %5d  v %s m/s  acc %6d  proc %5.1f ms  latency %6.1f ms',
                 r['stream'], r['t_start'], r['foreground'], v, r['accumulated'],
                 r['proc_s'] * 1e3, r['latency_s'] * 1e3)

    frame_s = drive_fusion(fusion, scans, on_scan=None if a.quiet else progress)
    f0 = time.perf_counter()
    flushed = fusion.flush_colour()                   # deferred colour work is part of the end-to-end cost
    flush_s = time.perf_counter() - f0
    wall = time.perf_counter() - wall0
    res = fusion.results
    summary = fusion_summary(fusion, mode=mode, pass_id=manifest['pass_id'], background=bg,
                             budget_s=fc['latency_budget_s'], wall_s=wall, frames_fed=len(frame_s),
                             flushed=flushed, flush_s=flush_s, rgb_source=rgb_source,
                             lidar_config_override=a.use_current_lidar_config)
    rows, colour = fusion.coloured_cart_cloud()
    t_rows, thermal = fusion.thermal_cart_cloud() if fusion.thermal_cameras else (None, None)
    t_final = max((r['t_end'] for r in res), default=0.0)
    alert, alert_diag = fusion.alert(thermal['hotspots'] if thermal is not None else [], t_final)
    if alert is not None:
        summary['alert'] = alert
    if thermal is not None:
        summary['thermal'] = dict(thermal['summary'], hotspots=thermal['layer']['hotspots'])
    fusion.close()
    if colour is not None:
        cs = np.array([r['colour']['colour_s'] for r in res if r.get('colour') and r['colour'].get('colour_s') is not None])
        summary['rgb_colour'] = dict(colour['summary'], frames_fed=len(frame_s),
                                     colour_ms_p50=round(float(np.median(cs)) * 1e3, 2) if len(cs) else None,
                                     colour_ms_p95=round(float(np.percentile(cs, 95)) * 1e3, 2) if len(cs) else None,
                                     colour_ms_max=round(float(cs.max()) * 1e3, 2) if len(cs) else None,
                                     final_flush=dict(scans=flushed, ms=round(flush_s * 1e3, 2)),
                                     source=rgb_source if rgb_source != 'jpeg' else 'display_jpeg')
    out = resources.result_dir(manifest['pass_id'], f'fusion_online_{mode}')
    write_fusion_output(out, fusion, summary, resources=resources, resolved_config=fusion_config,
                        rows=rows, colour=colour, t_rows=t_rows, thermal=thermal,
                        alert=alert, alert_diagnostics=alert_diag)
    log.info('Fusion summary %s', json.dumps(summary))


if __name__ == '__main__':
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter('%(levelname)s [run_id=%(run_id)s] %(message)s', defaults={'run_id': '-'}))
    logging.basicConfig(level=logging.INFO, handlers=[handler])
    main()
