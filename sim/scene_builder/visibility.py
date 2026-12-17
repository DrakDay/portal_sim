"""Which prims cameras and light shadows see. Needs pxr.

The measured rail, portal and housing meshes exist for LiDAR and clearance checks; the cameras see the 3DGS instead.
"""
from __future__ import annotations

from pxr import Sdf, Usd, UsdGeom, UsdLux


def hide_for_camera(stage, roots):
    """Invisible to primary (camera) rays, still present for RTX LiDAR and clearance checks.

    Shadow blocking from infinite scene lights is handled separately by exclude_from_light_shadows() via
    collection:shadowLink (primvars:doNotCastShadows removes meshes from RTX LiDAR in Isaac Sim 6.2).
    """
    count = 0
    for root in roots:
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if prim.IsA(UsdGeom.Gprim):
                UsdGeom.PrimvarsAPI(prim).CreatePrimvar("hideForCamera", Sdf.ValueTypeNames.Bool).Set(True)
                count += 1
    return count


def exclude_from_light_shadows(stage, lights_root: str, excluded_paths) -> int:
    """Author scene lights' shadowLink exclusion targets explicitly without altering RTX LiDAR visibility.

    Uses SetTargets() (including for an empty list) so stronger layers such as the session layer of sim/liveview/session.py
    replace or clear baked root-layer exclusions when scene.shadow_excluded_paths is overridden.
    """
    root = stage.GetPrimAtPath(lights_root)
    if not root.IsValid():
        return 0
    targets = [Sdf.Path(p) for p in excluded_paths]
    count = 0
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdLux.LightAPI):
            coll = UsdLux.LightAPI(prim).GetShadowLinkCollectionAPI()
            coll.CreateIncludeRootAttr(True)
            coll.CreateExcludesRel().SetTargets(targets)
            count += 1
    return count
