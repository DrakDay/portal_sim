"""Scene build orchestration: derived assets, stage composition, checks, export, preview. Needs pxr.

Call run() after sim.runtime.start_app(); sim/scene.py is the command-line entry point. build() alone needs no Kit.
"""
from __future__ import annotations

from portal_core.calibration.scene_baseline import check_scene_calibration
from portal_core.config import display_path
from sim.scene_builder import checks, export
from sim.scene_builder.cart.build import build_cart
from sim.scene_builder.environment import gaussians, room_unified
from sim.scene_builder.environment.stage import build_environment, build_lights
from sim.scene_builder.robot import physics_stage
from sim.scene_builder.portal.instruments import build_sensors
from sim.scene_builder.presentation_camera import define_camera
from sim.scene_builder.visibility import exclude_from_light_shadows, hide_for_camera


def ensure_derived_assets(ctx):
    """Derived splats: reused when their sidecar signature matches, else rebuilt.

    The room mesh is no longer derived (2026-12-18): it is a committed asset, checked for presence here
    rather than generated, so the build fails before touching the stage if it is missing.
    """
    sc, lab = ctx.scene, ctx.lab
    print("[gs] derived splat files")
    gs_summary = (gaussians.ensure_derived(ctx.root, lab, force=ctx.rebuild_gs, resources=ctx.resources,
                                           signature_lab=ctx.lab_yaml) if sc["room_splat"] else {})
    for k in ("hollow_cart", "cart_display"):
        if not (ctx.root / lab[k]["output"]).exists():
            raise FileNotFoundError(ctx.root / lab[k]["output"])
    room_asset = ctx.root / lab["room_unified"]["source"]
    if not room_asset.exists():
        raise FileNotFoundError(room_asset)
    return gs_summary


def build(ctx):
    """Compose and save the scene layer. Returns (stage, sidecar info)."""
    gs_summary = ensure_derived_assets(ctx)
    layer, stage = export.new_scene_stage(ctx)

    build_lights(stage, ctx)
    sensor_info = build_sensors(stage, ctx)
    cart_mode = build_cart(stage, ctx)
    print(f"[cart] {cart_mode}: {ctx.portal['cart']['asset'] if cart_mode == 'frozen' else 'config/subjects/cart_model.yaml'}")
    if ctx.scene["room_splat"]:
        build_environment(stage, ctx)
    room_unified.add_room_unified(stage, ctx)
    groups = {name: room_unified.group_paths(stage, ctx, name) for name in ctx.lab["room_unified"]["groups"]}
    print(f"[room] unified mesh: {ctx.lab['room_unified']['source']}; groups " +
          ", ".join(f"{k} {len(v)}" for k, v in groups.items()))
    # The asset ships lights of its own; they are not part of this project's calibrated lighting.
    asset_lights = room_unified.asset_light_paths(stage, ctx)
    print(f"[room] asset lights switched off: {len(asset_lights)} "
          f"({', '.join(p.rsplit('/', 1)[-1] for p in asset_lights) or 'none'})")
    # The robot's MODEL is on the stage; its PHYSICS is not (2026-12-18).
    #
    # The model has to be here because every instrument must be able to see the robot: the three RGB and
    # two thermal cameras render whatever geometry is on the stage, and the LiDAR re-cast intersects it
    # (capture.lidar.return_processing.replace_static_roots includes scene.paths.robot). A robot that
    # appeared only once dispatched would be invisible to the instruments during a pass, which a real one
    # would not be -- it sits at its dock 3.16 m from the left LiDAR, well inside an OS0's range.
    #
    # The physics must NOT be here. PhysX steps 8 substeps inside every app.update() as soon as a
    # PhysicsScene exists, even with the robot standing still and needing none of it, and that shifted the
    # render-latency probe off the integer-update grid it depends on: measured 2026-12-18,
    # `probe lags [0.25, 0.25] not on the update grid`, 12 times in the first live run with the robot
    # enabled and never in an earlier one. Pausing it by deactivating the scene prim is not the answer
    # either -- that invalidates the physics tensor views the articulation holds (measured the same day;
    # the failure R5 recorded for a replayed timeline). So the physics scene is built when a mission is
    # dispatched (sim/liveview/mission_phase.py), which is what wip/explore/run_mission.py always did.
    robot_info = None
    if ctx.robot["enabled"]:
        robot_info = dict(physics_stage.add_robot(stage, ctx), physics='built when a mission is dispatched')
        print(f"[robot] model at the dock: {robot_info['colliders']} colliders "
              f"{robot_info['collider_types']}, {robot_info['joints']} joints; "
              f"physics is built on dispatch, not here")
    hidden = hide_for_camera(stage, ctx.scene["camera_hidden_paths"])
    shadow_lights = exclude_from_light_shadows(stage, ctx.paths.lights, ctx.scene["shadow_excluded_paths"])
    print(f"[scene] camera-hidden (LiDAR/collision only) Gprims: {hidden}; shadow-link excluded on {shadow_lights} lights")
    # audience camera for the live dashboard; not a sensor, visible in every render pass
    define_camera(stage, ctx.cfg["presentation"])
    report = checks.clearance_report(stage, ctx, sensor_info)
    check_scene_calibration(sensor_info, ctx.calibration)
    checks.check_single_mesh_cart(stage, ctx.paths)
    report['requested_dimensions'] = ctx.portal['requested_measurements']
    report['dimension_error_m'] = checks.dimension_errors(report, ctx.portal)

    export.write_layer_metadata(ctx, layer, stage, cart_mode)
    print(f"\n[scene] saved {display_path(ctx.out, ctx.root)}  (single-pass mesh cart + GS laboratory)")
    return stage, dict(architecture=ctx.scene["architecture"], sensors=sensor_info, clearance=report, gs=gs_summary,
                       room=dict(source=ctx.lab["room_unified"]["source"],
                                 groups={k: len(v) for k, v in groups.items()}),
                       cart=dict(mode=cart_mode, asset=ctx.portal["cart"]["asset"]),
                       robot=robot_info)


def run(app, ctx, *, preview: bool, preview_scale: float, rt_subframes: int, warmup_updates: int):
    stage, info = build(ctx)
    try:
        from isaacsim.core.version import get_version
        info["isaac_sim_version"] = [str(v) for v in get_version()]
    except Exception as e:  # noqa: BLE001
        info["isaac_sim_version"] = f"unavailable: {e}"
    export.record_config(ctx, info)
    if preview:
        stage = None
        from sim.scene_builder import preview as scene_preview          # needs Kit (omni) to render
        info["preview"] = scene_preview.render(app, ctx.root, ctx.out, info["sensors"], ctx.cfg["presentation"],
                                               preview_scale, rt_subframes, warmup_updates, resources=ctx.resources,
                                               paths=ctx.paths, load_timeout_s=ctx.scene["stage_load"]["timeout_s"])
    export.write_sidecar(ctx, info)
