"""Robustness of the 1-DoF along-track motion model (fusion/lidar/motion.py) to cart motion that breaks its assumptions.

Synthetic, deterministic and Isaac-free: a cart-like surface point set (two side frames, four wheels, a top plate) moves
past two LiDARs placed in the portal frame; each scan observes a random subset of the surface at each point's own time.
The motion truth is this generator's own parameters (no recording is read). Scenarios vary the speed profile and add
lateral sway, vertical bounce or yaw, which the fusion motion model does not estimate (SENSOR_FUSION §5 "Not
implemented": motion degrees of freedom other than X).

Metrics per scenario: interior velocity RMSE against the generated speed, fraction of scans accumulated into the cart
model (registered and not gated), accumulated voxels, robust length / width / height error against the generated body.

  python evaluation/motion_robustness.py [--output-root DIR]      (writes <output root>/motion_robustness/report.json)

These are synthetic-fixture results, not simulation or hardware evidence.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


@dataclass(frozen=True)
class Scenario:
    name: str
    label: str
    v0: float = 0.25                 # m/s at t = 0 of the traverse
    v1: float | None = None          # linear ramp to v1 at the end (None = constant)
    wobble: float = 0.0              # sinusoidal speed amplitude (m/s)
    sway_m: float = 0.0              # lateral (Y) sinusoidal amplitude
    bounce_m: float = 0.0            # vertical (Z) sinusoidal amplitude
    yaw_deg: float = 0.0             # yaw sinusoidal amplitude
    period_s: float = 1.2            # period of the sinusoidal disturbances


SCENARIOS = (
    Scenario('baseline', '匀速 0.25 m/s'),
    Scenario('ramp', '变速 0.15→0.35 m/s', v0=0.15, v1=0.35),
    Scenario('wobble', '速度波动 ±0.08 m/s', wobble=0.08),
    Scenario('sway_5mm', '横向晃动 ±5 mm', sway_m=0.005),
    Scenario('sway_10mm', '横向晃动 ±10 mm', sway_m=0.010),
    Scenario('sway_20mm', '横向晃动 ±20 mm', sway_m=0.020),
    Scenario('bounce_5mm', '上下颠簸 ±5 mm', bounce_m=0.005),
    Scenario('yaw_1deg', '偏航 ±1°', yaw_deg=1.0),
)


def cart_surface(spacing_m: float = 0.004, seed: int = 0) -> np.ndarray:
    """Surface points of a simple cart in its own frame (x along track, centred; z from the rail top)."""
    rng = np.random.default_rng(seed)
    L, W, H, wheel_r, axle = 0.70, 0.90, 0.26, 0.12, 0.533
    parts = []

    def plane(x0, x1, y0, y1, z0, z1):
        nx = max(2, int((x1 - x0) / spacing_m)); ny = max(2, int((y1 - y0) / spacing_m)); nz = max(2, int((z1 - z0) / spacing_m))
        if x1 - x0 < 1e-6:
            yy, zz = np.meshgrid(np.linspace(y0, y1, ny), np.linspace(z0, z1, nz))
            return np.column_stack([np.full(yy.size, x0), yy.ravel(), zz.ravel()])
        if y1 - y0 < 1e-6:
            xx, zz = np.meshgrid(np.linspace(x0, x1, nx), np.linspace(z0, z1, nz))
            return np.column_stack([xx.ravel(), np.full(xx.size, y0), zz.ravel()])
        xx, yy = np.meshgrid(np.linspace(x0, x1, nx), np.linspace(y0, y1, ny))
        return np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, z0)])

    for side in (1, -1):
        parts.append(plane(-L / 2, L / 2, side * W / 2, side * W / 2, 0.10, H - 0.02))        # side frame
        for ax in (-axle / 2, axle / 2):                                                       # wheel discs
            a = rng.uniform(0, 2 * math.pi, 1800); r = wheel_r * np.sqrt(rng.uniform(0, 1, 1800))
            parts.append(np.column_stack([ax + r * np.cos(a), np.full(1800, side * (W / 2 - 0.05)), wheel_r + r * np.sin(a)]))
    parts.append(plane(-L / 2, L / 2, -W / 2, W / 2, H, H))                                     # top plate
    pts = np.vstack(parts)
    return pts


def motion(sc: Scenario, t: np.ndarray, t0: float, duration: float):
    """(x, y, z, yaw_rad, v) of the cart centre at times t (traverse starts at t0 at x = -0.8 m)."""
    u = np.clip((t - t0) / duration, 0.0, 1.0)
    v1 = sc.v0 if sc.v1 is None else sc.v1
    w = 2 * math.pi / sc.period_s
    tau = np.clip(t - t0, 0.0, duration)
    x = -0.8 + sc.v0 * tau + 0.5 * (v1 - sc.v0) / duration * tau ** 2 + (sc.wobble / w) * (1 - np.cos(w * tau))
    v = sc.v0 + (v1 - sc.v0) * u + sc.wobble * np.sin(w * tau)
    y = sc.sway_m * np.sin(w * tau)
    z = sc.bounce_m * np.sin(w * tau + 0.7)
    yaw = math.radians(sc.yaw_deg) * np.sin(w * tau + 1.3)
    return x, y, z, yaw, v


def run_scenario(sc: Scenario, cfg: dict, *, scans: int = 46, points_per_scan: int = 3500, seed: int = 1) -> dict:
    from fusion.online import OnlineLidarFusion
    from portal_core import LIDAR_DTYPE
    from portal_core.config.views import fusion_portal_config
    body = cart_surface()
    lo, hi = cfg['fusion']['lidar_online']['extent_percentiles']       # same robust extent as fusion's dimensions
    ext = np.percentile(body, hi, axis=0) - np.percentile(body, lo, axis=0)
    dims = dict(length_m=float(ext[0]), width_m=float(ext[1]), height_m=float(ext[2]))
    rng = np.random.default_rng(seed)
    streams = (('lidar_left', 0.085, 1), ('lidar_right', 0.015, -1))
    elev = list(np.linspace(-44.5, 44.5, 64))
    manifest = dict(pass_id=f'synthetic_{sc.name}', devices={
        s: dict(kind='lidar', scan_period_ns=100_000_000, emitter_elevation_deg_attr=elev,
                hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10.0)) for s, _, _ in streams},
        calibration={s: dict(frame_id=f'portal/{s}', sensor_to_portal=np.eye(4).tolist()) for s, _, _ in streams})
    # Built by the one view, not by hand: this copy left out the cart's length_x, so it would have raised
    # KeyError: portal.cart is missing ['length_x'] the moment segmentation were enabled below.
    portal_cfg = fusion_portal_config(cfg['portal'])
    # This study measures the motion model against a synthetic rigid point body, not a scene: there is no
    # room, no track bed and nothing else present, so there is nothing for object segmentation to
    # separate. Running it would only re-cluster the same body and risk splitting it. Segmentation is
    # characterised separately, against recorded scans.
    fusion_cfg = {**cfg['fusion']}
    fusion_cfg['lidar_online'] = {**fusion_cfg['lidar_online'],
                                  'segmentation': {**fusion_cfg['lidar_online']['segmentation'],
                                                   'enabled': False}}
    fusion = OnlineLidarFusion(manifest, cfg['sensors']['lidar'], fusion_cfg, portal_cfg, None)
    t_start, duration = 1.0, 0.1 * (scans - 4)
    v_err, accumulated = [], 0
    try:
        for k in range(scans):
            t0 = t_start + 0.1 * k
            for stream, off, side in streams:
                visible = body[side * body[:, 1] > -0.05]                    # each LiDAR sees its own side and the top
                sel = visible[rng.choice(len(visible), size=min(points_per_scan, len(visible)), replace=False)]
                tt = t0 + off + np.sort(rng.uniform(-0.04, 0.04, len(sel)))
                x, y, z, yaw, v = motion(sc, tt, t_start, duration)
                c, s_ = np.cos(yaw), np.sin(yaw)
                pts = np.zeros(len(sel), LIDAR_DTYPE)
                pts['x'] = x + c * sel[:, 0] - s_ * sel[:, 1]
                pts['y'] = y + s_ * sel[:, 0] + c * sel[:, 1]
                pts['z'] = z + sel[:, 2]
                pts['t'], pts['ring'], pts['intensity'] = tt, np.arange(len(sel)) % 64, 0.4
                r = fusion.process(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))
                accumulated += int(r['scan_accumulated'])
                interior = 0.2 * duration < (t0 - t_start) < 0.8 * duration
                if interior and r['v_est'] is not None:
                    v_err.append(r['v_est'] - float(np.mean(v)))
        est = fusion.cart_dimensions()
    finally:
        fusion.close()
    total = 2 * scans
    out = dict(scenario=sc.name, label=sc.label, params=asdict(sc), scans=total, accumulated_fraction=accumulated / total,
               voxels=int(len(fusion.acc_keys)),
               v_rmse_mps=float(np.sqrt(np.mean(np.square(v_err)))) if v_err else None,
               v_max_abs_mps=float(np.max(np.abs(v_err))) if v_err else None)
    for k in ('length_m', 'width_m', 'height_m'):
        out[f'{k[:-2]}_error_m'] = None if est is None else float(est[k] - dims[k])
    return out


def markdown(rows: list[dict]) -> str:
    def f(v, spec):
        return '—' if v is None else format(v, spec)
    lines = ['| 场景 | 参与累积的扫描 | 体素 | 速度 RMSE m/s | 长度误差 m | 宽度误差 m | 高度误差 m |',
             '|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['label']} | {r['accumulated_fraction']:.2f} | {r['voxels']} | {f(r['v_rmse_mps'], '.4f')} | "
                     f"{f(r['length_error_m'], '+.3f')} | {f(r['width_error_m'], '+.3f')} | {f(r['height_error_m'], '+.3f')} |")
    return '\n'.join(lines)


def main(argv=None) -> int:
    from portal_core.config import load_config
    from portal_core.config.cli import add_output_root, output_root_overrides
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_output_root(ap)
    ap.add_argument('--only', action='append', help='scenario name (repeatable)')
    a = ap.parse_args(argv)
    app = load_config(overrides=output_root_overrides(a.output_root))
    cfg = app.as_dict()
    rows = [run_scenario(sc, cfg) for sc in SCENARIOS if not a.only or sc.name in a.only]
    out = app.resources.writable(app.resources.output / 'motion_robustness')
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').write_text(json.dumps(dict(evidence='synthetic fixture', scenarios=rows), indent=1), encoding='utf-8')
    print(markdown(rows))
    return 0


if __name__ == '__main__':
    sys.exit(main())
