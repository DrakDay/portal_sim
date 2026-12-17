"""Arch portal frame: posts, top beam and the arch corner plates (config/portal.yaml portal). Needs pxr."""
from __future__ import annotations

import math

import numpy as np

from sim.scene_builder.authoring import prim_paths
from sim.scene_builder.authoring.usd_prims import SIDES, cube, extrude, xform


def build_portal_frame(stage, ctx):
    P, paths, frame_col = ctx.portal, ctx.paths, ctx.colors["frame"]
    pt, gz = P["portal"], P["ground_z"]
    yi = pt["post_inner_y"]
    beam_bot = pt["beam_underside_z"]
    beam_top = beam_bot + pt["beam_size_z"]
    xform(stage, paths.portal)
    xform(stage, paths.portal_frame)
    for side, sgn in SIDES:
        yc = yi[side] + sgn * pt["post_size_y"] / 2
        cube(stage, prim_paths.child(paths.portal_frame, f"post_{side}"), (0, yc, (gz + beam_top) / 2),
             (pt["post_size_x"], pt["post_size_y"], beam_top - gz), frame_col, "portal")
    y_out = (yi["left"] + pt["post_size_y"], yi["right"] - pt["post_size_y"])
    cube(stage, prim_paths.child(paths.portal_frame, "top_beam"), (0, sum(y_out) / 2, beam_bot + pt["beam_size_z"] / 2),
         (pt["beam_size_x"], y_out[0] - y_out[1], pt["beam_size_z"]), frame_col, "portal")
    # arch corner plates: region between post inner face, beam underside and the circular arc
    a = pt["arch"]
    y_mid = (yi["left"] + yi["right"]) / 2
    info = {}
    for side, sgn in SIDES:
        cy, cz, R = y_mid + sgn * a["center_offset_y"], a["center_z"], a["radius"]
        y_face = yi[side]
        z_meet = cz + math.sqrt(R ** 2 - (y_face - cy) ** 2)
        y_meet = cy + sgn * math.sqrt(R ** 2 - (beam_bot - cz) ** 2)
        th0, th1 = math.atan2(z_meet - cz, y_face - cy), math.atan2(beam_bot - cz, y_meet - cy)
        arc = [(cy + R * math.cos(t), cz + R * math.sin(t)) for t in np.linspace(th0, th1, a["segments"] + 1)]
        extrude(stage, prim_paths.child(paths.portal_frame, f"arch_{side}"), [(y_face, beam_bot)] + arc, "x", 0.0,
                a["thickness_x"], frame_col, "portal")
        info[side] = dict(meets_post_z=round(z_meet, 4), meets_beam_y=round(y_meet, 4))
    return info
