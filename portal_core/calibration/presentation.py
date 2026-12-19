"""Calibration records of the presentation (audience) camera: configured presets and the free view.

The presentation camera is not an instrument; its records carry instrument=False.
"""
from __future__ import annotations

from portal_core.calibration.pinhole import camera_intrinsics, look_at_pose


def presentation_camera_calibration(pres_cfg: dict, preset: str, *, offset_x: float = 0.0,
                                    robot_xyz=None) -> dict:
    """Intrinsics and portal-frame pose for one configured presentation preset (from config/ui/presentation.yaml).

    For stationary presets, both offsets are ignored. A follow_cart preset is translated along +X by
    offset_x (the cart only moves in X). A follow_robot preset is translated by the robot's whole
    position, because the robot moves in X and Y.

    This has to agree with sim/scene_builder/presentation_camera.preset_pose, which places the USD
    camera: the pose returned here is what the viewer projects its overlays with and what the run
    records. They disagreed when follow_robot was added here but not there, and the result was a view
    that reported the configured offsets as an absolute pose -- aimed at the world origin instead of at
    the robot, so the dock was nowhere in the frame however the operator looked (measured 2026-12-18).
    """
    presets = pres_cfg['presets']
    if preset not in presets:
        raise KeyError(f'presentation.presets.{preset}: unknown preset')
    p = presets[preset]
    w, h = pres_cfg['resolution']
    follow = bool(p.get('follow_cart', False))
    follow_robot = bool(p.get('follow_robot', False))
    if follow_robot:
        off = [0.0, 0.0, 0.0] if robot_xyz is None else [float(v) for v in robot_xyz]
    elif follow:
        off = [float(offset_x), 0.0, 0.0]
    else:
        off = [0.0, 0.0, 0.0]
    eye = [float(p['eye'][i]) + off[i] for i in range(3)]
    target = [float(p['target'][i]) + off[i] for i in range(3)]
    focal_mm = float(p['focal_mm'])
    return dict(
        preset=preset,
        label=p.get('label', preset),
        frame='portal',
        instrument=False,
        follow_cart=follow,
        follow_robot=follow_robot,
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
