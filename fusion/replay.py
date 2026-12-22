"""Running online fusion over a recorded pass in this process, and writing its output directory.

Split out of the 2026-12-20 replay work: portal_core/runs/replay.py merges and paces the recorded streams,
and this module is everything that needs fusion itself, which portal_core may not import.

replay_pass replaces the `subprocess.run([sys.executable, 'tools/run_fusion.py', ...])` that
evaluation/thermal_accuracy.py used to reach for. A subprocess there could not be driven from a test, hid its
failures inside a captured CalledProcessError, and made the evaluation depend on tools/ -- the entry-point
layer -- rather than on the library. The fusion result now comes back as a value.
"""
from __future__ import annotations

import json
import time

import numpy as np

from fusion.online import OnlineLidarFusion
from portal_core.config.views import fusion_portal_config
from portal_core.runs.replay import iter_replay
from portal_core.sensors.lidar import lidar_provenance


def drive_fusion(fusion, scans, *, on_scan=None) -> list[float]:
    """Feed scans and frames to an OnlineLidarFusion; return the per-frame seconds spent adding frames.

    on_scan, when given, is called with each scan result -- that is the progress logging tools/run_fusion.py
    prints, kept out of here so the same loop serves a library caller that wants no output at all.
    """
    frame_s: list[float] = []
    for scan in scans:
        if scan.get('kind') == 'audio':
            fusion.add_audio(scan['stream'], scan['entry'], scan['samples'])
            continue
        if scan.get('kind') == 'frame':
            f0 = time.perf_counter()
            fusion.add_frame(scan['stream'], scan['entry'], jpeg=scan.get('jpeg'), rgb=scan.get('rgb'),
                             temp_c=scan.get('temp_c'))
            frame_s.append(time.perf_counter() - f0)
            continue
        result = fusion.process(scan)
        if on_scan is not None:
            on_scan(result)
    fusion.drain_thermal(final=True)          # the recording is over: no thermal frame will follow
    fusion.refresh_sounds()                   # and the last blocks are in
    return frame_s


def fusion_summary(fusion, *, mode: str, pass_id: str, background, budget_s: float, wall_s: float,
                   frames_fed: int, flushed: int, flush_s: float, rgb_source: str | None,
                   lidar_config_override: bool = False) -> dict:
    """The summary dict a fusion replay or live run reports and writes into results.json."""
    res = fusion.results
    proc = np.array([r['proc_s'] for r in res])
    lat = np.array([r['latency_s'] for r in res])
    # Budget per scan period: both LiDARs' scans of one period are processed sequentially.
    per_period: dict[float, float] = {}
    for r in res:
        per_period.setdefault(round(r['t_start'], 3), 0.0)
        per_period[round(r['t_start'], 3)] += r['proc_s']
    pp = np.array(list(per_period.values()))
    summary = dict(mode=mode, pass_id=pass_id, scans=len(res), wall_s=round(wall_s, 2),
                   background=background.source if background else None,
                   proc_ms_p50=round(float(np.median(proc)) * 1e3, 2),
                   proc_ms_p95=round(float(np.percentile(proc, 95)) * 1e3, 2),
                   per_period_ms_p95=round(float(np.percentile(pp, 95)) * 1e3, 2),
                   per_period_ms_max=round(float(pp.max()) * 1e3, 2),
                   budget_ms=budget_s * 1e3, periods_over_budget=int((pp > budget_s).sum()),
                   latency_ms_p50=round(float(np.median(lat)) * 1e3, 1),
                   latency_ms_p95=round(float(np.percentile(lat, 95)) * 1e3, 1),
                   v_est_final=fusion.v_est, accumulated_points=len(fusion.acc_keys),
                   lidar_devices=lidar_provenance(fusion.devices),
                   lidar_config_override=lidar_config_override,
                   compute=fusion.compute.describe())
    if fusion.acoustic_streams:
        summary['acoustic'] = dict(levels=fusion.acoustic_levels(), coverage=fusion.acoustic_coverage())
    return summary


def write_fusion_output(out, fusion, summary, *, resources, resolved_config, rows, colour, t_rows, thermal,
                        alert, alert_diagnostics):
    """Write results.json, cart_cloud.npy and the optional colour / thermal / alert sidecars of one run.

    Every path goes through resources.writable, so a replay can only write under the configured output root.
    """
    out.mkdir(parents=True, exist_ok=True)
    resources.writable(out / 'results.json').write_text(
        json.dumps(dict(summary=summary, scans=fusion.results, resolved_config=resolved_config), indent=1),
        encoding='utf-8')
    np.save(resources.writable(out / 'cart_cloud.npy'), fusion.cart_cloud())
    if colour is not None:
        np.savez(resources.writable(out / 'cart_cloud_rgb.npz'), rows=rows, rgb=colour['rgb'],
                 count=colour['count'], coloured=colour['coloured'], range_m=colour['range_m'])
    if thermal is not None:
        resources.writable(out / 'thermal_layer.json').write_text(json.dumps(thermal['layer']), encoding='utf-8')
        np.save(resources.writable(out / 'cart_cloud_thermal_rows.npy'), t_rows)
    if alert is not None:                     # final decision of the pass, from the final fused cloud
        resources.writable(out / 'alert.json').write_text(json.dumps(alert, indent=1), encoding='utf-8')
        resources.writable(out / 'alert_diagnostics.json').write_text(
            json.dumps(alert_diagnostics, indent=1), encoding='utf-8')
    return out


def replay_pass(run, *, app_cfg, background=None, rate: float | None = None, lossless: bool = False,
                feed_rgb: bool = True, on_scan=None, override_lidar: bool = False):
    """Run online fusion over one recorded pass in this process and write its output directory.

    This is what evaluation/thermal_accuracy.py calls where it used to spawn tools/run_fusion.py: same
    fusion, same files, same `fusion_online_replay_x<rate>` directory name, but the result is a value and a
    failure is an exception here rather than a captured CalledProcessError.
    """
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    resolved_config = dict(fusion=cfg['fusion'], portal=fusion_portal_config(cfg['portal']))
    feed_rgb = feed_rgb and bool(run.rgb_streams)
    scans = iter_replay(run, rate, feed_rgb=feed_rgb, feed_thermal=bool(run.thermal_streams),
                        feed_audio=True, lossless=lossless)
    fusion = OnlineLidarFusion(run.manifest, lidar_cfg, resolved_config['fusion'], resolved_config['portal'],
                               background, override_lidar=override_lidar,
                               compute_device=app_cfg.runtime.gpu_device)
    wall0 = time.perf_counter()
    frame_s = drive_fusion(fusion, scans, on_scan=on_scan)
    f0 = time.perf_counter()
    flushed = fusion.flush_colour()           # deferred colour work is part of the end-to-end cost
    flush_s = time.perf_counter() - f0
    wall = time.perf_counter() - wall0

    mode = f'replay_x{(rate or 0.0):g}'
    summary = fusion_summary(fusion, mode=mode, pass_id=run.manifest['pass_id'], background=background,
                             budget_s=fc['latency_budget_s'], wall_s=wall, frames_fed=len(frame_s),
                             flushed=flushed, flush_s=flush_s, rgb_source=None,
                             lidar_config_override=override_lidar)
    rows, colour = fusion.coloured_cart_cloud()
    t_rows, thermal = fusion.thermal_cart_cloud() if fusion.thermal_cameras else (None, None)
    t_final = max((r['t_end'] for r in fusion.results), default=0.0)
    alert, alert_diag = fusion.alert(thermal['hotspots'] if thermal is not None else [], t_final)
    if alert is not None:
        summary['alert'] = alert
    if thermal is not None:
        summary['thermal'] = dict(thermal['summary'], hotspots=thermal['layer']['hotspots'])
    fusion.close()
    out = resources.result_dir(run.manifest['pass_id'], f'fusion_online_{mode}')
    write_fusion_output(out, fusion, summary, resources=resources, resolved_config=resolved_config,
                        rows=rows, colour=colour, t_rows=t_rows, thermal=thermal,
                        alert=alert, alert_diagnostics=alert_diag)
    return out
