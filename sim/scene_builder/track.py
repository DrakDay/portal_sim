"""Track: optional lab floor and the two rails (measured profile, config/portal.yaml rail). Needs pxr."""
from __future__ import annotations

from pxr import UsdShade

from sim.scene_builder.authoring import prim_paths
from sim.scene_builder.authoring.usd_prims import SIDES, cube, extrude, preview_surface, xform


def build_ground_and_rails(stage, ctx):
    P, sc, paths, col = ctx.portal, ctx.scene, ctx.paths, ctx.colors
    gz, r = P["ground_z"], P["rail"]
    # typed parents: visibility authored on an untyped prim is ignored, so the render_pass variants could not hide them
    xform(stage, paths.rails)
    if sc["ground"]:
        xform(stage, paths.ground)
        t = sc["ground_thickness"]
        sx, sy = sc["ground_size_xy"]
        cube(stage, prim_paths.child(paths.ground, prim_paths.GROUND_FLOOR), (0, 0, gz - t / 2), (sx, sy, t), col["floor"])
    x0, x1 = r["x_range"]
    profile = r['profile']
    head = r['head_width'] / 2; foot = profile['foot_width'] / 2; web = profile['web_width'] / 2
    h = r['height']; ht = profile['head_thickness']; ft = profile['foot_thickness']
    outline = [(-head, 0), (head, 0), (head, -ht), (web, -ht), (web, -h + ft), (foot, -h + ft),
               (foot, -h), (-foot, -h), (-foot, -h + ft), (-web, -h + ft), (-web, -ht), (-head, -ht)]
    for side, sgn in SIDES:
        yc = sgn * r['gauge'] / 2
        rail = extrude(stage, prim_paths.child(paths.rails, f'rail_{side}'), [(y + yc, z) for y, z in outline],
                       'x', (x0 + x1) / 2, x1 - x0, col["rail"], 'rail')
        mat = preview_surface(stage, prim_paths.child(paths.rails, f'steel_{side}'), profile['material'])
        UsdShade.MaterialBindingAPI.Apply(rail.GetPrim()).Bind(mat)
