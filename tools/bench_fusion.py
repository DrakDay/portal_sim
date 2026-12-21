"""Per-stage timing of online fusion on a recorded pass (no Isaac Sim; read-only on the recording).

  python tools/bench_fusion.py --replay pass_0005 --background pass_0004 [--no-rgb] [--json out.json]

Replays scans and RGB frames in acquisition order (as fast as possible, or paced with --rate like tools/run_fusion.py)
and times
each pipeline stage of docs/SENSOR_FUSION.md "Implemented fusion algorithms" by wrapping the component methods of one
OnlineLidarFusion instance (fusion code itself is not modified). The two modality stages are timed through the
pipeline's own StageObserver (fusion/stages.py); the four non-stage collaborators it names in `collaborators`
are timed by wrapping one method each:
  1 preprocess   ScanPreprocessor.process minus the background lookup (device profile, transform, corridor)
  3 background   Background.contains
  4 motion       MotionEstimator.estimate
  5 accumulate   CartAccumulator.add
  6 extent       cart_cloud() + cloud_dimensions() on demand (what the gateway does every cloud_every_scans); measured
                 after every scan here, outside process(), on a copy so the fusion state is unchanged
  7 align        WindowDisplacementTracker.update (LiDAR window; RGB nearest-frame is inside stage 8)
  8 colour       the rgb_colour stage (RgbColouriser.colour_scan), via the observer
  9 thermal      the thermal stage (ThermalMapper.map_scan), via the observer (M3; recorded thermal frames fed as
                 deg C; --no-thermal to skip), plus the thermal layer build (thermal_cart_cloud) once at the end.
                 A modality this tool predates is timed under its own stage name rather than dropped.
  total          OnlineLidarFusion.process (stage 2 has no separate step online)
Also reports per-scan-period totals (both LiDARs) against lidar_online.latency_budget_s, and add_frame() time.
Numbers are machine-specific measurements (record the host); never copy them into config.
"""
from __future__ import annotations

import argparse
import json
import platform
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import Run  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.config.cli import add_output_root, output_root_overrides  # noqa: E402
from portal_core.config.views import fusion_portal_config  # noqa: E402
from fusion.lidar.accumulation import cloud_dimensions  # noqa: E402
from fusion.lidar.background import Background  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402

STAGES = ('1_preprocess', '3_background', '4_motion', '5_accumulate', '6_extent', '7_align', '8_colour', '9_thermal',
          'total')


class _StageTimer:
    """Collects per-stage wall time for one scan, as fusion/stages.py StageObserver.

    Until 2026-12-20 this benchmark timed the pipeline by replacing six private attributes' methods with
    timing wrappers -- which meant it knew the pipeline's internal names, broke whenever one changed,
    and could not time a modality it had not been taught about. The pipeline now reports its stages, so
    the modality timings come from this and need no access at all.

    `cur` is the sink the surrounding loop reads and clears per scan, keyed the way STAGES names them.
    """

    KEYS = {'rgb_colour': '8_colour', 'thermal': '9_thermal'}

    def __init__(self, sink: dict):
        self.sink = sink
        self.unknown: set[str] = set()

    def stage_started(self, name: str) -> None:
        pass

    def stage_finished(self, name: str, seconds: float, *, failed: bool = False) -> None:
        key = self.KEYS.get(name)
        if key is None:
            # A modality this benchmark predates: timed under its own name rather than dropped, so a
            # new stage shows up in the report instead of silently costing unattributed time.
            key = name
            self.unknown.add(name)
        self.sink[key] = self.sink.get(key, 0.0) + seconds


def _timed(obj, name: str, sink: dict, key: str):
    """Time one method of a collaborator the pipeline exposes (preprocessor, motion, accumulator, background).

    These four are not stages and have no observer; they are timed by wrapping, as before. The
    modality stages are not wrapped -- see _StageTimer.
    """
    fn = getattr(obj, name)

    def wrapper(*args, **kwargs):
        t0 = time.perf_counter()
        try:
            return fn(*args, **kwargs)
        finally:
            sink[key] = sink.get(key, 0.0) + time.perf_counter() - t0
    setattr(obj, name, wrapper)


def stats_ms(values) -> dict:
    a = np.asarray(values, float) * 1e3
    if not a.size:
        return dict(n=0)
    return dict(n=int(a.size), p50=round(float(np.median(a)), 3), p95=round(float(np.percentile(a, 95)), 3),
                max=round(float(a.max()), 3), mean=round(float(a.mean()), 3))


def bench(app_cfg, replay: str, background: str | None, *, rgb: bool, save: Path | None = None,
          rate: float = 0.0, thermal: bool = True) -> dict:
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    portal = fusion_portal_config(cfg['portal'])
    fusion_cfg = dict(cfg['fusion'])
    if not rgb:
        fusion_cfg['rgb_colour'] = dict(fusion_cfg['rgb_colour'], enabled=False)
    bg = (Background.from_empty_run(Run(resources.run_input(background)), lidar_cfg, fc['background_voxel_m'],
                                    fc['background_dilate_voxels'], resources=resources) if background else None)
    run = Run(resources.run_input(replay))
    cur: dict[str, float] = {}
    fusion = OnlineLidarFusion(run.manifest, lidar_cfg, fusion_cfg, portal, bg,
                               compute_device=app_cfg.runtime.gpu_device, observer=_StageTimer(cur))
    # The modality stages (8 colour, 9 thermal) report themselves through the observer above. These
    # four do not: they are the pipeline's non-stage collaborators, timed by wrapping one method each.
    parts = fusion.collaborators
    _timed(parts['1_preprocess'], 'process', cur, 'pre_total')
    if bg is not None:
        _timed(bg, 'contains', cur, '3_background')
    _timed(parts['4_motion'], 'estimate', cur, '4_motion')
    _timed(parts['5_accumulate'], 'add', cur, '5_accumulate')
    _timed(parts['7_align'], 'update', cur, '7_align')
    thermal = thermal and bool(run.thermal_streams) and fusion.modality('thermal') is not None
    items = sorted([(e['t_end'], 1, s, e) for s in run.lidar_streams for e in run.scans(s)]
                   + ([(e['sim_t'], 0, s, e) for s in run.rgb_streams for e in run.frames(s)] if rgb else [])
                   + ([(e['sim_t'], 0, s, e) for s in run.thermal_streams for e in run.frames(s)] if thermal else []),
                   key=lambda i: i[:3])
    thermal_frame_s = []
    per = {k: [] for k in STAGES}
    frame_s, periods = [], {}
    pct = tuple(fc['extent_percentiles'])
    wall0, t_first = time.perf_counter(), items[0][0] if items else 0.0
    for t_item, is_scan, stream, entry in items:
        if rate:                                                  # deliver at simulation pace (live-like timing)
            delay = wall0 + (t_item - t_first) / rate - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
        if not is_scan and stream in run.thermal_streams:
            t_c = run.load_thermal_c(stream, entry)
            f0 = time.perf_counter()
            fusion.add_frame(stream, dict(entry, camera=run.manifest['calibration'][stream]), temp_c=t_c)
            thermal_frame_s.append(time.perf_counter() - f0)
            continue
        if not is_scan:
            jpeg = run.frame_jpeg(stream, entry)
            f0 = time.perf_counter()
            fusion.add_frame(stream, dict(entry, camera=run.manifest['calibration'][stream]), jpeg=jpeg)
            frame_s.append(time.perf_counter() - f0)
            continue
        points = run.load_scan(stream, entry)
        now = time.time()
        cur.clear()
        t0 = time.perf_counter()
        r = fusion.process(dict(stream=stream, entry=entry, points=points, received_wall=now, published_wall=now))
        total = time.perf_counter() - t0
        e0 = time.perf_counter()
        cloud_dimensions(fusion.cart_cloud(), pct)
        extent = time.perf_counter() - e0
        row = {'1_preprocess': cur.get('pre_total', 0.0) - cur.get('3_background', 0.0),
               '3_background': cur.get('3_background', 0.0), '4_motion': cur.get('4_motion', 0.0),
               '5_accumulate': cur.get('5_accumulate', 0.0), '6_extent': extent, '7_align': cur.get('7_align', 0.0),
               '8_colour': cur.get('8_colour', 0.0), '9_thermal': cur.get('9_thermal', 0.0), 'total': total}
        for k in STAGES:
            per[k].append(row[k])
        periods[round(r['t_start'], 3)] = periods.get(round(r['t_start'], 3), 0.0) + total
    f0 = time.perf_counter()
    fusion.drain_thermal(final=True)
    flushed = fusion.flush_colour()
    flush_s = time.perf_counter() - f0
    rows, colour = fusion.coloured_cart_cloud()
    colour_summary = colour['summary'] if colour is not None else None
    thermal_layer_s, thermal_summary = None, None
    if thermal:
        t0 = time.perf_counter()
        _, th = fusion.thermal_cart_cloud()
        thermal_layer_s = time.perf_counter() - t0
        thermal_summary = None if th is None else dict(th['summary'], hotspots=len(th['layer']['hotspots']))
    if save is not None:
        save.mkdir(parents=True, exist_ok=True)
        np.save(save / 'cart_cloud.npy', fusion.cart_cloud())
        if colour is not None:
            np.savez(save / 'cart_cloud_rgb.npz', rows=rows, rgb=colour['rgb'], count=colour['count'],
                     coloured=colour['coloured'], range_m=colour['range_m'])
        (save / 'scans.json').write_text(json.dumps(fusion.results), encoding='utf-8')
    fusion.close()
    budget = fc['latency_budget_s']
    pp = np.asarray(list(periods.values()))
    return dict(pass_id=run.manifest['pass_id'], replay=str(replay), background=background, rgb=bool(rgb), rate=rate,
                scans=len(per['total']), frames=len(frame_s), accumulated=len(fusion.acc_keys),
                v_est_final=fusion.v_est, rgb_cameras=fusion.rgb_cameras,
                stages_ms={k: stats_ms(v) for k, v in per.items()}, add_frame_ms=stats_ms(frame_s), colour=colour_summary,
                thermal=thermal_summary, thermal_add_frame_ms=stats_ms(thermal_frame_s),
                thermal_layer_ms=None if thermal_layer_s is None else round(thermal_layer_s * 1e3, 3),
                colour_flush=dict(scans=flushed, ms=round(flush_s * 1e3, 3)),
                per_period_ms=stats_ms(pp), budget_ms=budget * 1e3, periods_over_budget=int((pp > budget).sum()),
                host=dict(machine=platform.machine(), processor=platform.processor(), python=platform.python_version(),
                          numpy=np.__version__),
                compute=fusion.compute.describe())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--replay', required=True)
    ap.add_argument('--background')
    ap.add_argument('--no-rgb', action='store_true')
    ap.add_argument('--no-thermal', action='store_true', help='do not feed recorded thermal frames (stage 9 off)')
    ap.add_argument('--rate', type=float, default=0.0, help='1.0 = simulation pace (live-like), 0 = as fast as possible')
    add_output_root(ap)
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                    help='fusion section override, e.g. --set compute.backend=gpu (JSON value or bare string)')
    ap.add_argument('--json', help='write the result to this file')
    ap.add_argument('--save', help='also write cart_cloud.npy, cart_cloud_rgb.npz and scans.json to this directory')
    a = ap.parse_args()
    overrides = output_root_overrides(a.output_root, {}) or {}
    for item in a.set:
        key, value = item.split('=', 1)
        node = overrides.setdefault('fusion', {})
        *parents, leaf = key.split('.')
        for part in parents:
            node = node.setdefault(part, {})
        try:
            node[leaf] = json.loads(value)
        except json.JSONDecodeError:
            node[leaf] = value                                   # bare string, e.g. compute.backend=gpu
    app_cfg = load_config(overrides=overrides or None)
    res = bench(app_cfg, a.replay, a.background, rgb=not a.no_rgb, save=Path(a.save) if a.save else None, rate=a.rate,
                thermal=not a.no_thermal)
    text = json.dumps(res, indent=1)
    if a.json:
        Path(a.json).write_text(text, encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
