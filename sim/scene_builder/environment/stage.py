"""Put the lab background on the stage: lights, the cleaned 3DGS room with its reference cameras, the LiDAR room proxy. Needs pxr."""
from __future__ import annotations

import numpy as np
from pxr import Gf, UsdGeom, UsdLux

from sim.scene_builder.authoring import prim_paths
from sim.scene_builder.authoring.usd_prims import quat_rpy_deg


def build_lights(stage, ctx):
    sc, paths = ctx.scene, ctx.paths
    UsdGeom.Scope.Define(stage, paths.lights)
    UsdLux.DomeLight.Define(stage, prim_paths.child(paths.lights, prim_paths.LIGHT_DOME)).CreateIntensityAttr(sc["dome_light_intensity"])
    sun = UsdLux.DistantLight.Define(stage, prim_paths.child(paths.lights, prim_paths.LIGHT_SUN))
    sun.CreateIntensityAttr(sc["sun_light_intensity"])
    sun.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(*sc["sun_light_rpy_deg"]))


def build_environment(stage, ctx):
    lab, paths = ctx.lab, ctx.paths
    reg = lab["registration"]
    env = UsdGeom.Xform.Define(stage, paths.environment)
    # p_portal = Rz(-yaw) (p_room - origin)
    env.AddRotateZOp().Set(-float(reg["yaw_deg"]))
    env.AddTranslateOp().Set(Gf.Vec3d(*(-np.array(reg["origin_in_room"], float)).tolist()))
    room = stage.DefinePrim(paths.environment_room(), "Xform")
    room.GetReferences().AddReference(ctx.rel(ctx.root / lab["background_cleanup"]["output"]))
    src = ctx.root / lab["source"]["dir"]
    cams = stage.DefinePrim(paths.environment_cameras(), "Scope")
    cams.GetReferences().AddReference(ctx.rel(src / lab["source"]["cameras"]))


def add_lidar_proxy(stage, ctx):
    """LiDAR-only room surfaces (portal frame); hidden from cameras via scene.camera_hidden_paths."""
    prim = stage.DefinePrim(ctx.paths.lidar_proxy_room(), "Xform")
    prim.GetReferences().AddReference(ctx.rel(ctx.root / ctx.lab["lidar_room_proxy"]["output"]))
    prim.SetCustomDataByKey("portal_sim:note", "LiDAR-only room proxy from the cleaned 3DGS (sim/scene_builder/environment/lidar_proxy.py)")
