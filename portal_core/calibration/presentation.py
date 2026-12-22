"""Calibration records of the presentation (audience) camera: configured presets and the free view.

The presentation camera is not an instrument; its records carry instrument=False.
"""
from __future__ import annotations

import math

from portal_core.calibration.pinhole import camera_intrinsics, look_at_pose


def preset_look_at(pres_cfg: dict, preset: str, *, cart_x: float = 0.0, robot_xyz=None) -> tuple[list, list, float]:
    """Eye, target and focal length of a preset, portal frame. The only place that decides where a preset stands.

    sim/scene_builder/presentation_camera.py puts the USD camera here and the calibration below reports it. Each
    worked it out for itself until 2026-12-22 and they had disagreed once: follow_robot reached one and not the
    other, and the reported pose aimed at the world origin (measured 2026-12-18).

    A stationary preset ignores both positions. follow_cart moves along +X with the cart. follow_robot moves with
    the robot's whole position; without a robot it stays at the configured offsets from the origin.

    `stand_toward_m` turns a follow_robot offset about the robot so that the camera stands on the side of that
    point, at the configured distance and height. A fixed offset stood outside the room at wp_2 (measured
    2026-12-22: robot at (-2.42, -0.48), camera at (-4.01, -2.07), walls at x = -3.32 and y = -1.41).
    """
    p = pres_cfg['presets'][preset]
    eye, target = [float(v) for v in p['eye']], [float(v) for v in p['target']]
    if p.get('follow_robot'):
        if robot_xyz is None:
            return eye, target, float(p['focal_mm'])
        at = [float(v) for v in robot_xyz]
        toward = p.get('stand_toward_m')
        if toward is not None:
            dx, dy = float(toward[0]) - at[0], float(toward[1]) - at[1]
            gap = math.hypot(dx, dy)
            if gap > 1e-6:                              # on the point itself every side is as good: keep the offset
                reach = math.hypot(eye[0], eye[1])
                eye[:2] = [reach * dx / gap, reach * dy / gap]
    elif p.get('follow_cart'):
        at = [float(cart_x), 0.0, 0.0]
    else:
        at = [0.0, 0.0, 0.0]
    return [e + a for e, a in zip(eye, at)], [t + a for t, a in zip(target, at)], float(p['focal_mm'])


def presentation_camera_calibration(pres_cfg: dict, preset: str, *, offset_x: float = 0.0,
                                    robot_xyz=None) -> dict:
    """Intrinsics and portal-frame pose for one configured presentation preset (from config/ui/presentation.yaml).

    The pose is what the viewer projects its overlays with and what the run records; `preset_look_at` says
    where that is for the cart at offset_x and the robot at robot_xyz.
    """
    presets = pres_cfg['presets']
    if preset not in presets:
        raise KeyError(f'presentation.presets.{preset}: unknown preset')
    p = presets[preset]
    w, h = pres_cfg['resolution']
    eye, target, focal_mm = preset_look_at(pres_cfg, preset, cart_x=offset_x, robot_xyz=robot_xyz)
    return dict(
        preset=preset,
        label=p.get('label', preset),
        frame='portal',
        instrument=False,
        follow_cart=bool(p.get('follow_cart', False)),
        follow_robot=bool(p.get('follow_robot', False)),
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
