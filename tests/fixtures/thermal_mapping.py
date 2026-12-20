"""Calibrated thermal cameras, painted radiometric frames and a mapper with the shipped settings (fusion/thermal)."""
from __future__ import annotations

import math

import numpy as np

from fusion.thermal.mapping import ThermalMapper
from portal_core.calibration.pinhole import instrument_camera_calibration, project_points
from portal_core.calibration.scene_baseline import load_scene_calibration
from portal_core.config import load_config
from portal_core.sensors import thermal as th


def rpy_to_rotmat(rpy_deg) -> np.ndarray:
    r, p, y = (math.radians(float(a)) for a in rpy_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], float)
    return rz @ ry @ rx


def calibrated_thermal_cameras(cfg_dict: dict) -> dict[str, dict]:
    """Build portal_core thermal calibrations for thermal_left / thermal_right from sensors.yaml + scene_calibration."""
    baseline = load_scene_calibration()
    out = {}
    for inst in cfg_dict['sensors']['instances']:
        if inst['type'] != 'thermal':
            continue
        sid = inst['id']
        prm = th.thermal_camera_parameters(cfg_dict['sensors'], inst)
        cal_rec = baseline[sid]
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = rpy_to_rotmat(cal_rec['rpy_deg'])
        T[:3, 3] = cal_rec['origin']
        out[sid] = instrument_camera_calibration(prm, cfg_dict['sensors']['camera_defaults'], T, cal_rec['frame_id'])
    return out


def thermal_entry(stream: str, sim_t: float, seq: int = 0, *, width: int = 640, height: int = 480,
                   kelvin_per_lsb: float = 0.01, **extra) -> dict:
    e = dict(generation='synth', epoch=1, pass_id='pass_synth', stream=stream, instrument=True, kind='thermal',
             seq=seq, sim_t=float(sim_t), raw_sim_t=float(sim_t),
             reference_time=dict(referenceTimeNumerator=seq, referenceTimeDenominator=30),
             width=width, height=height, encoding='png16_kelvin', kelvin_per_lsb=kelvin_per_lsb)
    e.update(extra)
    return e


def paint_thermal_frame(calib: dict, pts_portal: np.ndarray, temps_c: np.ndarray,
                         base_c: float = 20.0, radius_px: int = 3) -> np.ndarray:
    """Synthetic radiometric image (H, W) float32: base_c background with projected hot patches painted around pts."""
    intr = calib['intrinsics']
    w, h = int(intr['width']), int(intr['height'])
    img = np.full((h, w), float(base_c), np.float32)
    u, v, _, valid = project_points(pts_portal, calib, min_depth_m=0.05)
    # Paint colder points first so hotter visible patches win deterministically if overlapping.
    order = np.argsort(temps_c)
    for i in order:
        if not valid[i]:
            continue
        cx, cy = int(math.floor(u[i])), int(math.floor(v[i]))
        x0, x1 = max(0, cx - radius_px), min(w, cx + radius_px + 1)
        y0, y1 = max(0, cy - radius_px), min(h, cy + radius_px + 1)
        if x0 < x1 and y0 < y1:
            img[y0:y1, x0:x1] = float(temps_c[i])
    return img


def make_mapper(cameras: dict[str, dict], *, cfg_over: dict | None = None, proj_over: dict | None = None,
                 voxel_m: float = 0.01, manifest_extra: dict | None = None) -> ThermalMapper:
    cfg_dict = load_config(environ={}).as_dict()
    tc = dict(cfg_dict['fusion']['thermal'])
    if cfg_over:
        if 'hotspot' in cfg_over:
            tc['hotspot'] = dict(tc['hotspot'], **cfg_over['hotspot'])
        tc.update({k: v for k, v in cfg_over.items() if k != 'hotspot'})
    # The shared projection block, not the RGB colouriser's: this fixture used to pass
    # fusion.rgb_colour, which is how the thermal projection inherited it (2026-12-19).
    proj = dict(cfg_dict['fusion']['projection'])
    if proj_over:
        proj.update(proj_over)
    manifest = dict(
        streams={s: dict(kind='thermal', kelvin_per_lsb=0.01) for s in cameras},
        calibration=dict(cameras),
    )
    for key, val in (manifest_extra or {}).items():              # e.g. devices, streams.<s>.preview_hz
        if key == 'streams':
            manifest['streams'] = {s: dict(manifest['streams'].get(s, {}), **v) for s, v in val.items()}
        else:
            manifest[key] = val
    return ThermalMapper(manifest, tc, voxel_m, projection_cfg=proj)


def synthetic_cart_points(x_origin: float = 1.37) -> np.ndarray:
    """Dense synthetic cart surfaces (left/right side frames + 4 bearings + 4 wheels) shifted by arbitrary x_origin."""
    pts = []
    # Left & right side panels with open wheel arches (z >= 0.09 over the wheels, z >= 0.04 in the centre bay)
    xs = np.arange(-0.36, 0.361, 0.02)
    zs = np.arange(0.04, 0.241, 0.02)
    xx, zz = np.meshgrid(xs, zs, indexing='ij')
    keep_panel = ~(((np.abs(xx + 0.266) <= 0.09) | (np.abs(xx - 0.266) <= 0.09)) & (zz < 0.09))
    for sy in (0.455, -0.455):
        panel = np.column_stack([xx[keep_panel], np.full(int(keep_panel.sum()), sy), zz[keep_panel]])
        pts.append(panel)
    # Four bearing caps near nominal bearing positions (y = +-0.4655, x = +-0.266, z = 0.114, 1 cm grid patch)
    for bx in (-0.266, 0.266):
        for by in (0.4655, -0.4655):
            dx = np.arange(-0.02, 0.021, 0.01)
            dz = np.arange(-0.02, 0.021, 0.01)
            gx, gz = np.meshgrid(dx, dz, indexing='ij')
            patch = np.column_stack([bx + gx.ravel(), np.full(gx.size, by), 0.114 + gz.ravel()])
            pts.append(patch)
    # Four wheel faces exposed below the side frame (y = +-0.4035, x = +-0.266, z in [0.005, 0.035], below panel z=0.04)
    for wx in (-0.266, 0.266):
        for wy in (0.4035, -0.4035):
            dx = np.arange(-0.04, 0.041, 0.01)
            dz = np.arange(0.005, 0.036, 0.01)
            gx, gz = np.meshgrid(dx, dz, indexing='ij')
            patch = np.column_stack([wx + gx.ravel(), np.full(gx.size, wy), gz.ravel()])
            pts.append(patch)
    all_pts = np.vstack(pts)
    all_pts[:, 0] += x_origin
    return all_pts
