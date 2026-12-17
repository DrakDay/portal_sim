"""Calibration records of the presentation (audience) camera: configured presets and the free view.

The presentation camera is not an instrument; its records carry instrument=False.
"""
from __future__ import annotations

from portal_core.calibration.pinhole import camera_intrinsics, look_at_pose


def presentation_camera_calibration(pres_cfg: dict, preset: str, *, offset_x: float = 0.0) -> dict:
    """Intrinsics and portal-frame pose for one configured presentation preset (from config/presentation.yaml).

    For stationary presets (follow_cart is False), offset_x is ignored. For follow_cart presets, offset_x
    translates eye and target along +X by the camera's configured follow offset.
    """
    presets = pres_cfg['presets']
    if preset not in presets:
        raise KeyError(f'presentation.presets.{preset}: unknown preset')
    p = presets[preset]
    w, h = pres_cfg['resolution']
    follow = bool(p.get('follow_cart', False))
    dx = float(offset_x) if follow else 0.0
    eye = [float(p['eye'][0]) + dx, float(p['eye'][1]), float(p['eye'][2])]
    target = [float(p['target'][0]) + dx, float(p['target'][1]), float(p['target'][2])]
    focal_mm = float(p['focal_mm'])
    return dict(
        preset=preset,
        label=p.get('label', preset),
        frame='portal',
        instrument=False,
        follow_cart=follow,
        intrinsics=camera_intrinsics(int(w), int(h), focal_mm, float(pres_cfg['horizontal_aperture_mm'])),
        pose=look_at_pose(eye, target),
    )


FREE_VIEW = 'free'      # preset name reported for a free (viewer-driven) presentation view


def free_presentation_camera_calibration(pres_cfg: dict, eye, target, focal_mm: float) -> dict:
    """Intrinsics and portal-frame pose of a free presentation view (command 'camera'); same layout as a preset's."""
    w, h = pres_cfg['resolution']
    return dict(preset=FREE_VIEW, label='自由视角', frame='portal', instrument=False, follow_cart=False,
                intrinsics=camera_intrinsics(int(w), int(h), float(focal_mm), float(pres_cfg['horizontal_aperture_mm'])),
                pose=look_at_pose([float(v) for v in eye], [float(v) for v in target]))


def all_presentation_presets_calibration(pres_cfg: dict) -> dict[str, dict]:
    """Configured base intrinsics and nominal poses for every presentation preset."""
    return {name: presentation_camera_calibration(pres_cfg, name, offset_x=0.0) for name in pres_cfg['presets']}
