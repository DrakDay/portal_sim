"""The single mesh cart: reference the frozen asset, or (--rebuild-cart) generate it from config/subjects/cart_model.yaml.

Cart-local coordinates: origin = mid-axle x track centreline, z = 0 rail top. Needs pxr.
"""
from __future__ import annotations

import numpy as np
from pxr import Sdf

from sim.scene_builder.cart import refinement as cart_refinement
from sim.scene_builder.cart import frozen_asset as cart_sources
from sim.scene_builder.authoring.usd_prims import SIDES, box_rng, cylinder_y, extrude, xform


def build_test_cart(stage, ctx):
    """Mesh cart in cart-local coordinates under scene.paths.cart_component."""
    CM, col, root = ctx.cart_model, ctx.colors, ctx.paths.cart_component
    white, red, steel, green = (col[name] for name in cart_sources.CART_COLORS)
    sem = CM["semantic"]
    W, A, B, F = CM["wheel"], CM["axle"], CM["bearing"], CM["side_frame"]
    BO, EB = CM["bolster"], CM["electronics_box"]
    xform(stage, root)
    zc = W["tread_radius"]
    for n, xa in enumerate(A["x"], start=1):
        cylinder_y(stage, f"{root}/axle_{n}", (xa, 0, zc), A["radius"], 2 * A["half_length"], steel, sem["axle"],
                   A["segments"])
        for side, sgn in SIDES:
            cylinder_y(stage, f"{root}/wheel_{n}_{side}", (xa, sgn * W["center_y"], zc), W["tread_radius"],
                       W["width"], red, sem["wheel"], W["segments"])
            yf = sgn * (W["center_y"] - W["width"] / 2 - W["flange_thickness"] / 2)   # flange on the inner side
            cylinder_y(stage, f"{root}/wheel_{n}_{side}_flange", (xa, yf, zc), W["flange_radius"],
                       W["flange_thickness"], steel, sem["wheel"], W["segments"])
            b0, b1 = B["y_range"]
            cylinder_y(stage, f"{root}/bearing_{n}_{side}", (xa, sgn * (b0 + b1) / 2, zc), B["radius"], b1 - b0,
                       white, sem["bearing"], B["segments"])
    # bow-shaped side frames: rear arm, front arm, and the top / bottom bars around the centre window
    top, bot = F["top_profile"], F["bottom_profile"]
    wx0, wx1 = F["window_x"]

    def zi(prof, x):
        return float(np.interp(x, [p[0] for p in prof], [p[1] for p in prof]))

    for side, sgn in SIDES:
        yc, t = sgn * F["center_y"], F["thickness"]
        arm_rear = ([p for p in top if p[0] <= wx0] + [[wx0, zi(top, wx0)], [wx0, zi(bot, wx0)]]
                    + [p for p in bot if p[0] <= wx0][::-1])
        arm_front = ([[wx1, zi(top, wx1)]] + [p for p in top if p[0] >= wx1] + [p for p in bot if p[0] >= wx1][::-1]
                     + [[wx1, zi(bot, wx1)]])
        for name, ol in (("arm_rear", arm_rear), ("arm_front", arm_front)):
            ol = [tuple(p) for i, p in enumerate(ol) if i == 0 or tuple(p) != tuple(ol[i - 1])]
            extrude(stage, f"{root}/side_frame_{side}_{name}", ol, "y", yc, t, white, sem["frame"])
        z_top = min(zi(top, wx0), zi(top, wx1))
        z_bot = max(zi(bot, wx0), zi(bot, wx1))
        box_rng(stage, f"{root}/side_frame_{side}_top_bar", (wx0, wx1), (yc - t / 2, yc + t / 2),
                (F["window_z"][1], z_top), white, sem["frame"])
        box_rng(stage, f"{root}/side_frame_{side}_bottom_bar", (wx0, wx1), (yc - t / 2, yc + t / 2),
                (z_bot, F["window_z"][0]), white, sem["frame"])
    hs = BO["half_span_y"]
    box_rng(stage, f"{root}/bolster_top", BO["top_plate"]["x"], (-hs, hs), BO["top_plate"]["z"], white, sem["bolster"])
    for k, wxp in enumerate(BO["web_x"]):
        box_rng(stage, f"{root}/bolster_web_{k}", (wxp - BO["web_thickness"] / 2, wxp + BO["web_thickness"] / 2),
                (-hs, hs), BO["web_z"], white, sem["bolster"])
    box_rng(stage, f"{root}/electronics_box", EB["x"], EB["y"], EB["z"], green, sem["electronics_box"])


def cart_source_hashes(ctx) -> dict:
    """Inputs that define the generated cart; stored in the frozen asset to detect drift."""
    return cart_sources.cart_source_hashes(ctx.root, ctx.config.files["cart_model"], ctx.cfg)


def reference_frozen(stage, ctx, asset):
    """Reference the asset's cart component (recorded path, else the configured one) at scene.paths.cart_component."""
    layer = Sdf.Layer.FindOrOpen(str(asset))
    target = cart_sources.frozen_reference_target(str(asset), layer.customLayerData.get(cart_sources.COMPONENT_KEY),
                                                  ctx.paths.cart_component, lambda p: bool(layer.GetPrimAtPath(p)))
    stage.DefinePrim(ctx.paths.cart_component).GetReferences().AddReference(ctx.rel(asset), target)


def build_cart(stage, ctx) -> str:
    """Kinematic cart Xform with either the generated cart ('generated') or the frozen asset reference ('frozen')."""
    c = ctx.portal["cart"]
    cart = xform(stage, ctx.paths.cart, (c["motion"]["start_x"], 0, 0))
    cart.GetPrim().SetCustomDataByKey("portal_sim:note", "kinematic cart; move by setting xformOp:translate x")
    if ctx.rebuild_cart:
        build_test_cart(stage, ctx)
        if ctx.cart_model['reconstruction']['enabled']:
            cart_refinement.refine(stage, ctx.cart_model, colors=ctx.colors,
                                   splat_path=ctx.root / ctx.lab['cart_display']['output'], resources=ctx.resources,
                                   root=ctx.paths.cart_component, cart_root=ctx.paths.cart)
        return "generated"
    asset = ctx.cart_asset
    if not asset.exists():
        raise FileNotFoundError(f"{asset} missing: run scene.py --rebuild-cart once to create the frozen cart")
    frozen = Sdf.Layer.FindOrOpen(str(asset)).customLayerData.get("portal_sim:cart_sources", {})
    if frozen and frozen != cart_source_hashes(ctx):
        current = cart_source_hashes(ctx)
        stale = sorted(k for k in current.keys() | frozen.keys() if frozen.get(k) != current.get(k))
        print(f"[cart] WARNING: cart sources {stale} changed since {c['asset']} was "
              "frozen; the scene keeps the frozen cart. Run --rebuild-cart to apply the changes.")
    reference_frozen(stage, ctx, asset)
    return "frozen"
