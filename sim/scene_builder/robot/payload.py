"""The robot's PTZ inspection cameras: place them, aim them, and read what they see. Needs pxr.

These are the robot's own cameras, not portal instruments. They take one still each while the robot stands at an
inspection point, after the pass that raised the alert.

No gimbal geometry ([USER 2026-12-18]): a camera prim follows the robot body, pan/tilt are its rotation relative to that
body, and zoom divides the field of view. The gimbal therefore appears in neither the LiDAR returns nor the colliders
(noted in config/platforms/robot.yaml). Redo this when a real payload is chosen.
"""
from __future__ import annotations

import math

from pxr import Gf, UsdGeom

from sim.scene_builder.portal.instruments import add_camera

RGB = 'ptz_rgb'
THERMAL = 'ptz_thermal'


def payload_root(ctx) -> str:
    """Prim path of the payload mount, a sibling of the robot and not a child.

    The articulation's pose is held in Fabric and never written back to the USD xform (measured 2026-12-17), so
    `/World/Robot` keeps its spawn transform, the dock, for the whole run. A child prim would stay at the dock.
    """
    return f'{ctx.paths.robot}Payload'


def camera_path(ctx, which: str) -> str:
    """Prim path of one payload camera."""
    return f'{payload_root(ctx)}/{which}'


def add_payload(stage, ctx) -> dict:
    """Define the payload cameras on the robot body. Returns {name: {camera, resolution}}.

    The mount is a plain Xform under the robot root rather than under the articulation body: the physics
    writes the articulation's pose into Fabric rather than back to the USD xform (measured 2026-12-17),
    so a camera parented to it would stay at the spawn pose. `aim` moves this Xform instead, from the
    pose the driver reads out of the physics view.
    """
    ptz = ctx.sensors['ptz']
    if not ptz['enabled']:
        return {}
    UsdGeom.Xform.Define(stage, payload_root(ctx))
    out = {}
    for which, prm, hfov in ((RGB, ptz['rgb'], ptz['rgb']['hfov_deg']),
                             (THERMAL, ptz['thermal'], ptz['thermal']['fov_deg'][0])):
        w, h = prm['resolution']
        path = camera_path(ctx, which)
        add_camera(stage, path, w, h, hfov, ptz['camera_defaults'])
        out[which] = dict(camera=path, resolution=[int(w), int(h)], hfov_deg_1x=float(hfov))
    return out


def aim(stage, ctx, *, body_xyz, body_yaw_deg: float, pan_deg: float, tilt_deg: float, zoom: float) -> dict:
    """Point the payload as the waypoint asks. Returns where it ended up and what it was set to.

    `body_xyz` and `body_yaw_deg` are the robot's measured pose in the portal frame, read from its own articulation as a real
    robot would report from odometry, never from truth. The mount is placed in world space from that pose.
    """
    ptz = ctx.sensors['ptz']
    if not ptz['enabled']:
        return {}
    mount = ptz['mount_xyz_m']
    root = stage.GetPrimAtPath(payload_root(ctx))
    if not root:
        raise ValueError(f'{payload_root(ctx)} is not on the stage: call add_payload first')

    # The payload is placed in world space from the measured pose. `/World/Robot` keeps the transform it was spawned
    # with (see `payload_root`), so a mount written in the body frame would stay at the dock.
    yaw = math.radians(body_yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    world = (body_xyz[0] + mount[0] * c - mount[1] * s,
             body_xyz[1] + mount[0] * s + mount[1] * c,
             body_xyz[2] + mount[2])
    xf = UsdGeom.Xformable(root)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*world))
    # Pan adds to the body heading; tilt is about the body's +Y (left), so a negative tilt looks down.
    xf.AddRotateZOp().Set(float(body_yaw_deg + pan_deg))
    xf.AddRotateYOp().Set(float(-tilt_deg))

    applied = {}
    for which, prm, base in ((RGB, ptz['rgb'], ptz['rgb']['hfov_deg']),
                             (THERMAL, ptz['thermal'], ptz['thermal']['fov_deg'][0])):
        cam = UsdGeom.Camera(stage.GetPrimAtPath(camera_path(ctx, which)))
        if not cam:
            continue
        w, h = prm['resolution']
        hfov = base / max(float(zoom), 1e-6)
        ha = cam.GetHorizontalApertureAttr().Get()
        cam.GetFocalLengthAttr().Set(ha / 2 / math.tan(math.radians(hfov) / 2))
        applied[which] = dict(hfov_deg=hfov, resolution=[int(w), int(h)])
    # Report where the camera actually ended up, composed, rather than where it was meant to go: that is
    # the number worth recording beside an image, and it is what catches a double-applied transform.
    cam_world = UsdGeom.XformCache().GetLocalToWorldTransform(
        stage.GetPrimAtPath(camera_path(ctx, RGB))).ExtractTranslation()
    return dict(position_xyz_m=[float(v) for v in cam_world],
                heading_deg=float(body_yaw_deg + pan_deg), tilt_deg=float(tilt_deg),
                zoom=float(zoom), cameras=applied)
