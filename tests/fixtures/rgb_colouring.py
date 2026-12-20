"""Synthetic cameras, images and a colouriser with explicit settings (fusion/rgb)."""
from __future__ import annotations

import numpy as np

from fusion.rgb.colouring import RgbColouriser
from portal_core.config import load_config


RED, BLUE, GREEN = (255, 0, 0), (0, 0, 255), (0, 255, 0)
W, H = 64, 48


PROJECTION = dict(selection='nearest', min_depth_m=0.05, image_margin_px=0, occlusion=True,
                  zbuffer_width_cells=32, zbuffer_dilate_voxels=0.75, zbuffer_max_dilate_cells=12,
                  occlusion_tolerance_m=0.03)


def projection(**over) -> dict:
    """The shared fusion.projection block for a test (config/fusion/fusion.yaml `projection`)."""
    return {**PROJECTION, **over}


def cfg(**over) -> dict:
    """Explicit test parameters (the shipped values live in config/fusion/fusion.yaml rgb_colour).

    A projection key passed here goes into this modality's `projection` OVERRIDE block, so a test can
    still say `cfg(occlusion=False)` and mean "this colouriser only"; `colouriser(..., shared=...)`
    changes the shared block instead.
    """
    c = dict(enabled=True, max_frame_offset_s=0.2, frame_buffer_s=1.0, sample_width_px=W, decode_threads=0)
    overrides = {k: v for k, v in over.items() if k in PROJECTION}
    c['projection'] = {k: overrides.get(k) for k in PROJECTION}
    c.update({k: v for k, v in over.items() if k not in PROJECTION})
    return c


def down_camera(eye, *, fx=32.0, distortion=None) -> dict:
    """Camera looking down (-Z): image right = -Y, image up = +X (so +X is towards v = 0)."""
    intr = dict(width=W, height=H, fx=fx, fy=fx, cx=W / 2, cy=H / 2)
    if distortion:
        intr['distortion'] = distortion
    return dict(intrinsics=intr, pose=dict(eye=list(eye), forward=[0.0, 0.0, -1.0], right=[0.0, -1.0, 0.0],
                                           up=[1.0, 0.0, 0.0]))


def image(colour, bottom=None) -> np.ndarray:
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = colour
    if bottom is not None:
        img[H // 2:] = bottom                     # v >= cy: points behind (-X of) the optical axis
    return img


def colouriser(cameras: dict, *, shared: dict | None = None, **over) -> RgbColouriser:
    manifest = dict(streams={c: dict(kind='rgb') for c in cameras}, calibration=dict(cameras))
    return RgbColouriser(manifest, cfg(**over), 0.01, {'lidar_left': np.array([0.0, 1.0, 0.5])},
                         projection_cfg=projection(**(shared or {})))


def scan(col: RgbColouriser, xyz, *, times=None, v_est=0.0, model=None):
    xyz = np.asarray(xyz, float)
    times = np.zeros(len(xyz)) if times is None else np.asarray(times, float)
    disp = v_est * times
    model = np.zeros((0, 3)) if model is None else np.asarray(model, float)
    return col.colour_scan('lidar_left', xyz, times, disp, v_est, model)


def cloud(col: RgbColouriser, xyz, displacement=0.0):
    from fusion.voxel_grid import voxel_keys
    cart = np.asarray(xyz, float).copy()
    cart[:, 0] -= displacement
    return col.cloud_colours(voxel_keys(cart, 0.01))


def shipped_camera_calibrations(profile_name: str = 'dataset') -> dict[str, dict]:
    """Calibrations of the shipped RGB cameras (config/sensors/sensors.yaml and the recorded scene baseline)."""
    from portal_core.calibration.pinhole import instrument_camera_calibration
    from portal_core.sensors.instruments import rgb_acquisition_parameters
    from portal_core.calibration.scene_baseline import load_scene_calibration
    from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

    cfg_dict = load_config(environ={}).as_dict()
    cal_file = load_scene_calibration()
    out = {}
    for inst in cfg_dict['sensors']['instances']:
        if inst['type'] != 'rgb':
            continue
        cid = inst['id']
        prm = rgb_acquisition_parameters(cfg_dict['sensors'], inst, profile_name)
        pose = cal_file[cid]
        T = np.eye(4)
        T[:3, :3] = rotmat_rpy_deg(*pose['rpy_deg'])
        T[:3, 3] = pose['origin']
        out[cid] = instrument_camera_calibration(prm, cfg_dict['sensors']['camera_defaults'], T, inst['frame'])
    return out
