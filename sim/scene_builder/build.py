"""Scene build orchestration: derived assets, stage composition, checks, export, preview. Needs pxr.

Call run() after sim.runtime.start_app(); sim/scene.py is the command-line entry point. build() alone needs no Kit.
"""
from __future__ import annotations

from portal_core.calibration.scene_baseline import check_scene_calibration
from portal_core.config import display_path
from sim.scene_builder import checks, export
from sim.scene_builder.cart.build import build_cart
from sim.scene_builder.environment import collision_mesh, gaussians, lidar_proxy
from sim.scene_builder.environment.stage import add_collision_mesh, add_lidar_proxy, build_environment, build_lights
from sim.scene_builder.portal.frame import build_portal_frame
from sim.scene_builder.robot import physics_stage
from sim.scene_builder.portal.instruments import build_sensors
from sim.scene_builder.presentation_camera import define_camera
from sim.scene_builder.track import build_ground_and_rails
from sim.scene_builder.visibility import exclude_from_light_shadows, hide_for_camera


def ensure_derived_assets(ctx):
    """Derived splats, the LiDAR room proxy and the robot collision mesh: reused when their sidecar signature
    matches, else rebuilt."""
    sc, lab = ctx.scene, ctx.lab
    print("[gs] derived splat files")
    gs_summary = (gaussians.ensure_derived(ctx.root, lab, force=ctx.rebuild_gs, resources=ctx.resources,
                                           signature_lab=ctx.lab_yaml) if sc["room_splat"] else {})
    room_proxy = None
    if sc["room_splat"] and lab["lidar_room_proxy"] is not None:
        room_proxy = lidar_proxy.build(ctx.root, lab, resources=ctx.resources, signature_lab=ctx.lab_yaml)
    colliders = None
    if sc["room_splat"] and ctx.robot["enabled"] and ctx.robot["physics"]["enabled"]:
        colliders = collision_mesh.build(ctx.root, lab, ctx.robot, ctx.portal, resources=ctx.resources,
                                         signature_lab=ctx.lab_yaml)
    for k in ("hollow_cart", "cart_display"):
        if not (ctx.root / lab[k]["output"]).exists():
            raise FileNotFoundError(ctx.root / lab[k]["output"])
    return gs_summary, room_proxy, colliders


def build(ctx):
    """Compose and save the scene layer. Returns (stage, sidecar info)."""
    gs_summary, room_proxy, colliders = ensure_derived_assets(ctx)
    layer, stage = export.new_scene_stage(ctx)

    build_lights(stage, ctx)
    build_ground_and_rails(stage, ctx)
    arch = build_portal_frame(stage, ctx)
    sensor_info = build_sensors(stage, ctx)
    cart_mode = build_cart(stage, ctx)
    print(f"[cart] {cart_mode}: {ctx.portal['cart']['asset'] if cart_mode == 'frozen' else 'config/cart_model.yaml'}")
    if ctx.scene["room_splat"]:
        build_environment(stage, ctx)
    if room_proxy is not None:
        add_lidar_proxy(stage, ctx)
    robot_info = None
    if colliders is not None:
        add_collision_mesh(stage, ctx)
        # Physics exists only for the robot: the physics scene, the room colliders and the articulation.
        physics_dt = physics_stage.build_physics_scene(stage, ctx)
        collider_faces = physics_stage.add_collision_apis(stage, ctx)
        robot_info = dict(physics_stage.add_robot(stage, ctx), physics_dt=physics_dt,
                          collision_mesh=colliders, collider_faces=collider_faces)
        print(f"[robot] collision mesh: {colliders['triangles']} triangles {colliders['triangles_by_group']}; "
              f"physics {1 / physics_dt:.0f} Hz ({ctx.robot['physics']['substeps_per_update']} substeps); "
              f"robot {robot_info['colliders']} colliders {robot_info['collider_types']}, "
              f"{robot_info['joints']} joints")
    hidden = hide_for_camera(stage, ctx.scene["camera_hidden_paths"])
    shadow_lights = exclude_from_light_shadows(stage, ctx.paths.lights, ctx.scene["shadow_excluded_paths"])
    print(f"[scene] camera-hidden (LiDAR/collision only) Gprims: {hidden}; shadow-link excluded on {shadow_lights} lights")
    # audience camera for the live dashboard; not a sensor, visible in every render pass
    define_camera(stage, ctx.cfg["presentation"])
    print(f"[portal] arch meets posts/beam: {arch}")
    report = checks.clearance_report(stage, ctx, sensor_info)
    check_scene_calibration(sensor_info, ctx.calibration)
    checks.check_single_mesh_cart(stage, ctx.paths)
    report['requested_dimensions'] = ctx.portal['requested_measurements']
    report['dimension_error_m'] = checks.dimension_errors(report, ctx.portal)

    export.write_layer_metadata(ctx, layer, stage, cart_mode)
    print(f"\n[scene] saved {display_path(ctx.out, ctx.root)}  (single-pass mesh cart + GS laboratory)")
    return stage, dict(architecture=ctx.scene["architecture"], sensors=sensor_info, clearance=report, gs=gs_summary,
                       arch=arch, cart=dict(mode=cart_mode, asset=ctx.portal["cart"]["asset"]),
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
