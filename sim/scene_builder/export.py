"""Scene layer creation, layer metadata, frozen-cart export and the JSON sidecar. Needs pxr."""
from __future__ import annotations

import json

from pxr import Sdf, Usd, UsdGeom

from portal_core.config import display_path
from portal_core.provenance import SHORT, file_sha256
from sim.scene_builder.cart.build import cart_source_hashes, reference_frozen
from sim.scene_builder.cart.frozen_asset import COMPONENT_KEY
from sim.scene_builder.context import SCENE_CONFIG_SECTIONS

GENERATOR = "sim/scene.py"


def new_scene_stage(ctx):
    """Empty Z-up, metre stage at the output path (reusing an already-open layer) with a real time range."""
    out = ctx.out
    out.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.Find(str(out))
    if layer is None:
        if out.exists():
            out.unlink()
        layer = Sdf.Layer.CreateNew(str(out))
    else:
        layer.Clear()
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    # a real time range: with start == end the timeline loops over one frame and RTX lidar never outputs a scan
    tcps = float(ctx.scene["time_codes_per_second"])
    stage.SetTimeCodesPerSecond(tcps)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(tcps * float(ctx.scene["max_duration_s"]))
    world = UsdGeom.Xform.Define(stage, ctx.paths.world)
    stage.SetDefaultPrim(world.GetPrim())
    return layer, stage


def freeze_cart(ctx, layer, stage):
    """Overwrite the frozen cart asset with the generated cart, then reference it like a normal build."""
    paths = ctx.paths
    cart_out = ctx.resources.writable(ctx.cart_asset)
    cart_out.parent.mkdir(parents=True, exist_ok=True)
    cart_layer = Sdf.Layer.CreateAnonymous()
    cart_stage = Usd.Stage.Open(cart_layer)
    UsdGeom.SetStageMetersPerUnit(cart_stage, 1.0)
    UsdGeom.SetStageUpAxis(cart_stage, 'Z')
    UsdGeom.Xform.Define(cart_stage, paths.world)
    Sdf.CopySpec(layer, paths.cart, cart_layer, paths.cart)
    cart_stage.SetDefaultPrim(cart_stage.GetPrimAtPath(paths.world))
    for prim in cart_stage.Traverse():
        attr = prim.GetAttribute('inputs:file')
        if attr and attr.Get():
            attr.Set(Sdf.AssetPath(attr.Get().path.replace('./cart/textures/', './textures/')))
    cart_layer.customLayerData = {"portal_sim:generator": f"{GENERATOR} --rebuild-cart",
                                  "portal_sim:cart_sources": cart_source_hashes(ctx),
                                  COMPONENT_KEY: paths.cart_component}
    cart_layer.Export(str(cart_out))
    print(f"[cart] froze generated cart -> {display_path(cart_out, ctx.root)}")
    # The scene references the frozen asset like a normal build, so both modes compose identically.
    stage.RemovePrim(paths.cart_component)
    reference_frozen(stage, ctx, cart_out)
    return cart_out


def write_layer_metadata(ctx, layer, stage, cart_mode):
    """Generator, config hashes and cart mode; freezes a generated cart; then the cart asset hash. Saves the layer."""
    layer.customLayerData = {"portal_sim:generator": GENERATOR,
                             "portal_sim:config_sha256": ctx.config.hashes(*SCENE_CONFIG_SECTIONS, length=16),
                             "portal_sim:cart": cart_mode}
    cart_out = freeze_cart(ctx, layer, stage) if cart_mode == "generated" else ctx.cart_asset
    layer.customLayerData = dict(layer.customLayerData, **{"portal_sim:cart_asset_sha256":
                                                             file_sha256(cart_out, length=SHORT)})
    layer.Save()


def record_config(ctx, info: dict) -> None:
    info["config_files"] = {k: display_path(ctx.config.files[k], ctx.root) for k in ctx.config.hashes(*SCENE_CONFIG_SECTIONS)}
    info["config_sha256"] = ctx.config.hashes(*SCENE_CONFIG_SECTIONS)
    info["resolved_config"] = ctx.portable_cfg()
    info["asset_references"] = sorted(set(ctx.references))


def write_sidecar(ctx, info: dict) -> None:
    side = ctx.out.with_suffix(".json")
    side.write_text(json.dumps(info, indent=2, ensure_ascii=False, default=str), encoding="utf-8", newline="\n")
    print(f"[scene] wrote {display_path(side, ctx.root)}")
