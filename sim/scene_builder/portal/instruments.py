"""Sensor frames, placeholder housings and cameras for the configured instruments (audit B1). Needs pxr.

Builders are registered per sensor type; instances and their order come from sensors.instances. Placement maths is
in sim/scene_builder/portal/placement.py.
"""
from __future__ import annotations

import math
from collections.abc import Callable

from pxr import Gf, Sdf, UsdGeom

from sim.scene_builder.authoring import prim_paths
from portal_core.sensors.instruments import sensor_parameters
from sim.scene_builder.portal.placement import place_all
from sim.scene_builder.authoring.usd_prims import cube, quat_rpy_deg, xform

TypeBuilder = Callable[..., dict]
TYPE_BUILDERS: dict[str, TypeBuilder] = {}


def sensor_type(name: str):
    def register(fn: TypeBuilder) -> TypeBuilder:
        TYPE_BUILDERS[name] = fn
        return fn
    return register


def camera_frame_matrix() -> Gf.Matrix4d:
    """USD camera looks -Z with +Y up; put it in a body frame (x forward, y left, z up). Rows = images of cam axes."""
    return Gf.Matrix4d(0, -1, 0, 0,   # cam +X (image right) = body -Y
                       0, 0, 1, 0,    # cam +Y (image up)    = body +Z
                       -1, 0, 0, 0,   # cam +Z (backwards)   = body -X
                       0, 0, 0, 1)


def add_camera(stage, camera_path, width, height, hfov_deg, camera_defaults, horizontal_aperture_mm=None):
    """horizontal_aperture_mm: physical sensor width (RGB); default camera_defaults (FOV-only cameras)."""
    cam = UsdGeom.Camera.Define(stage, camera_path)
    # Reuse the transform op if this camera is already on the stage. AddXformOp RAISES on a second call
    # ("The xformOp 'xformOp:transform' already exists in xformOpOrder"), which broke every retried
    # robot dispatch after the first (measured 2026-12-18): the payload cameras survive a dispatch, so
    # the next one re-defines them.
    #
    # Reuse only an op we can actually write a matrix to. Taking ops[0] whatever it was turned the
    # retry into a different failure (measured 2026-12-20, pass_20261220_131008): a dispatch that threw
    # after add_payload left the camera carrying translate/rotateZ/rotateY from payload.aim(), and the
    # next add_camera wrote a GfMatrix4d into xformOp:translate --
    #     Type mismatch for </World/RobotPayload/ptz_rgb.xformOp:translate>: expected 'GfVec3d'
    # so every later dispatch was rejected too, long after the original fault was gone.
    xformable = UsdGeom.Xformable(cam.GetPrim())
    ops = xformable.GetOrderedXformOps()
    if len(ops) == 1 and ops[0].GetOpType() == UsdGeom.XformOp.TypeTransform:
        op = ops[0]
    else:
        xformable.ClearXformOpOrder()
        op = cam.AddTransformOp()
    op.Set(camera_frame_matrix())
    ha = horizontal_aperture_mm or camera_defaults["horizontal_aperture_mm"]
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha * height / width)
    cam.CreateFocalLengthAttr(ha / 2 / math.tan(math.radians(hfov_deg) / 2))
    cam.CreateClippingRangeAttr(Gf.Vec2f(*camera_defaults["clipping_range_m"]))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    return cam


def _camera(stage, ctx, sensor_id, prm, hfov_deg) -> dict:
    w, h = prm["resolution"]
    path = ctx.paths.sensor_camera(sensor_id)
    add_camera(stage, path, w, h, hfov_deg, ctx.sensors["camera_defaults"], prm.get("horizontal_aperture_mm"))
    return dict(camera=path, resolution=[w, h])


@sensor_type("rgb")
def _rgb(stage, ctx, sensor_id, prm) -> dict:
    return _camera(stage, ctx, sensor_id, prm, prm["hfov_deg"])


@sensor_type("thermal")
def _thermal(stage, ctx, sensor_id, prm) -> dict:
    return _camera(stage, ctx, sensor_id, prm, prm["fov_deg"][0])


@sensor_type("lidar")
@sensor_type("acoustic")
def _housing_only(stage, ctx, sensor_id, prm) -> dict:
    return {}       # LiDAR sensors are created per capture session; acoustic is synthesised offline


def build_sensors(stage, ctx) -> dict:
    """Sensor frames + housings + cameras. Returns {id: dict(kind, side, path, frame_id, origin, rpy_deg, ...)}."""
    S, paths = ctx.sensors, ctx.paths
    xform(stage, paths.sensors)
    out = {}
    for p in place_all(ctx.portal, S):
        if p.type not in TYPE_BUILDERS:
            raise KeyError(f"sensors.instances.{p.id}.type: no scene builder registered for {p.type!r}; "
                           f"known: {sorted(TYPE_BUILDERS)}")
        fpath = paths.sensor(p.id)
        fr = xform(stage, fpath, p.origin, quat_rpy_deg(*p.rpy_deg))
        fr.GetPrim().CreateAttribute("portal_sim:frame_id", Sdf.ValueTypeNames.String).Set(p.frame_id)
        fr.GetPrim().CreateAttribute("portal_sim:kind", Sdf.ValueTypeNames.String).Set(p.type)
        cube(stage, prim_paths.child(fpath, prim_paths.SENSOR_BODY), -p.body_offset, p.size_xyz, ctx.colors["sensor"][p.type])
        out[p.id] = dict(kind=p.type, side=p.side, path=fpath, frame_id=p.frame_id, origin=p.origin.round(4).tolist(),
                         rpy_deg=list(map(float, p.rpy_deg)), body_center=p.center.round(4).tolist())
        out[p.id].update(TYPE_BUILDERS[p.type](stage, ctx, p.id, sensor_parameters(S, next(i for i in S['instances'] if i['id'] == p.id))))
    return out
