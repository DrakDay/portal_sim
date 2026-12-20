"""What the browser needs to know before it draws anything: instruments, presets, display settings, limits.

Live: from the typed configuration and the tracked scene calibration baseline. Replay: instrument calibration, device
models and rates come from the recorded pass manifest instead (the working tree may have changed since the recording).
Nothing here is computed from data; the browser never receives truth or generation-side parameters.
"""
from __future__ import annotations

import math

from portal_core.calibration.pinhole import camera_intrinsics, rotmat_to_rpy_deg
from portal_core.calibration.presentation import all_presentation_presets_calibration
from portal_core.calibration.scene_baseline import load_scene_calibration
from portal_core.live.control import free_camera_limits
from portal_core.profiling.live_stats import SEGMENT_KEYS, STACK_KEYS
from portal_core.sensors.instruments import rgb_acquisition_parameters, sensor_parameters
from portal_core.sensors.thermal import thermal_intrinsics


def _replay_instrument(inst, tcfg: dict, manifest: dict) -> dict:
    """One instrument as it was recorded: calibration, model and rates from the pass manifest."""
    mcal = (manifest.get('calibration') or {}).get(inst.id)
    mdev = (manifest.get('devices') or {}).get(inst.id) or {}
    hw = mdev.get('hardware') or {}
    T = (mcal or {}).get('sensor_to_portal')
    origin = (mcal or {}).get('origin')
    rpy_deg = (mcal or {}).get('rpy_deg')
    if T is not None and len(T) >= 3:
        if origin is None:
            origin = [float(T[0][3]), float(T[1][3]), float(T[2][3])]
        if rpy_deg is None:
            rpy_deg = rotmat_to_rpy_deg(T)
    frame_id = (mcal or {}).get('frame_id') or inst.frame
    fov_deg = None
    vfov_bounds_deg = None
    if inst.type == 'lidar' and mdev:
        raw_elev = mdev.get('emitter_elevation_deg_attr') or mdev.get('ring_elevation_deg') or []
        elev = [float(v) for v in raw_elev if v is not None]
        if len(elev) >= 2:
            vfov_bounds_deg = [round(min(elev), 2), round(max(elev), 2)]
            fov_deg = [360.0, round(max(elev) - min(elev), 1)]
    nominal_hz = hw.get('rotation_hz')
    rgb_profile = mdev.get('profile') if inst.type == 'rgb' else None
    th_eff = mdev.get('effective') if inst.type == 'thermal' else None
    if rgb_profile:
        nominal_hz = rgb_profile['fps']
        intr = mcal['intrinsics']
        fov_deg = [intr['hfov_deg'], math.degrees(2 * math.atan(intr['height'] / (2 * intr['fy'])))]
    elif th_eff:
        nominal_hz = th_eff.get('fps')
        if th_eff.get('hfov_deg') is not None and th_eff.get('vfov_deg') is not None:
            fov_deg = [float(th_eff['hfov_deg']), float(th_eff['vfov_deg'])]
        elif mcal and mcal.get('intrinsics'):
            intr = mcal['intrinsics']
            if intr.get('hfov_deg') is not None and intr.get('vfov_deg') is not None:
                fov_deg = [float(intr['hfov_deg']), float(intr['vfov_deg'])]
    if nominal_hz is None and mdev.get('scan_period_ns'):
        nominal_hz = 1e9 / float(mdev['scan_period_ns'])
    return dict(
        id=inst.id, type=inst.type, frame=frame_id, mount=inst.mount, side=inst.side,
        model=mdev.get('model') or tcfg.get('model'), purpose=tcfg.get('purpose'),
        origin=origin, rpy_deg=rpy_deg,
        intrinsics=(mcal or {}).get('intrinsics'), pose=(mcal or {}).get('pose'),
        calibration_source='manifest' if mcal is not None else 'not_recorded',
        fov_deg=fov_deg, vfov_bounds_deg=vfov_bounds_deg,
        resolution=rgb_profile['resolution'] if rgb_profile else (th_eff.get('resolution') if th_eff else None),
        nominal_hz=nominal_hz, min_range_m=hw.get('min_range_m'),
        channels=hw.get('channels'), sample_rate_hz=None,
        bracket_offset_xyz=None,
        synthesis=mdev.get('synthesis') if inst.type == 'thermal' else None,
    )


def _live_instrument(inst, tcfg: dict, calibration: dict, sensors_cfg: dict) -> dict:
    """One instrument as configured: effective parameters and the scene calibration baseline."""
    cal = calibration.get(inst.id, {})
    fov_deg = None
    vfov_bounds_deg = None
    intr_cfg = None
    if inst.type == 'rgb':
        w_px, h_px = tcfg['resolution']
        hf = float(tcfg['hfov_deg'])
        vf = math.degrees(2.0 * math.atan(math.tan(math.radians(hf) / 2.0) * (h_px / w_px)))
        fov_deg = [hf, round(vf, 1)]
        intr_cfg = camera_intrinsics(int(w_px), int(h_px), float(tcfg['focal_mm']), float(tcfg['horizontal_aperture_mm']))
        if tcfg.get('distortion') is not None:
            intr_cfg['distortion'] = dict(tcfg['distortion'])
    elif inst.type == 'thermal':
        fov_deg = list(tcfg['fov_deg'])
        intr_cfg = thermal_intrinsics(
            tcfg['resolution'], tcfg['fov_deg'], tcfg['distortion'],
            float(sensors_cfg['camera_defaults']['horizontal_aperture_mm']),
        )
    elif inst.type == 'lidar':
        vfov = float(tcfg['vertical_fov_deg'])
        fov_deg = [360.0, vfov]
        vfov_bounds_deg = [round(-0.5 * vfov, 2), round(0.5 * vfov, 2)]
    nominal_hz = tcfg.get('fps') or tcfg.get('rotation_hz')
    return dict(
        id=inst.id, type=inst.type, frame=inst.frame, mount=inst.mount, side=inst.side,
        model=tcfg.get('model'), purpose=tcfg.get('purpose'),
        origin=cal.get('origin'), rpy_deg=cal.get('rpy_deg'),
        intrinsics=intr_cfg, pose=None,
        calibration_source='config_baseline',
        fov_deg=fov_deg, vfov_bounds_deg=vfov_bounds_deg, resolution=tcfg.get('resolution'),
        nominal_hz=nominal_hz, min_range_m=tcfg.get('min_range_m'),
        channels=tcfg.get('channels'), sample_rate_hz=tcfg.get('sample_rate_hz'),
        bracket_offset_xyz=tcfg.get('bracket_offset_xyz'),
    )


def _portal_geometry(app_cfg) -> dict:
    """Measured rig dimensions the 3D view draws (rails, posts, beam, cart envelope)."""
    return dict(
        rail_gauge=float(app_cfg.portal.rail.gauge),
        rail_top_z=0.0,
        ground_z=float(app_cfg.portal.ground_z),
        usable_rail_x=list(app_cfg.lab_room.measured.usable_rail_x),
        post_inner_y=dict(left=float(app_cfg.portal.portal.post_inner_y.left),
                          right=float(app_cfg.portal.portal.post_inner_y.right)),
        beam_underside_z=float(app_cfg.portal.portal.beam_underside_z),
        cart_height=float(app_cfg.portal.cart.height),
        cart_width_y=float(app_cfg.portal.cart.width_y),
    )


def _robot_config(app_cfg) -> dict | None:
    """The inspection robot's configured layout, for the viewer's robot page. None when it is disabled.

    Static configuration only: where the dock and the inspection points are, what the payload is, what the
    mission tolerances are. The robot's live pose and its captured images are not here -- they travel on
    the live channel, and the mission is not yet an acquisition epoch (R5\'s remaining item), so the page
    draws the plan and says plainly that the rest is not connected yet.

    The robot is an actuator, not a tenth instrument: it reacts to an alert, walks, photographs and
    returns. Keeping it out of the instrument list is deliberate -- a reader should not take it for a
    fixed sensor that records every pass.
    """
    r = app_cfg.robot
    if not r.enabled:
        return None
    # The payload is configured in config/sensors/ptz.yaml since 2026-12-19. The client payload below
    # keeps its `ptz` key and shape: /api/config is a published interface (the viewer reads
    # `robot.ptz.rgb.resolution`), so the move is invisible to the browser.
    ptz = app_cfg.sensors.ptz
    return dict(
        enabled=True,
        dock=dict(position_xyz_m=list(r.dock.position_xyz_m), yaw_deg=float(r.dock.yaw_deg)),
        waypoints=[dict(id=w.id, position_xyz_m=list(w.position_xyz_m), yaw_deg=float(w.yaw_deg),
                        capture=bool(w.capture),
                        ptz=dict(pan_deg=float(w.ptz.pan_deg), tilt_deg=float(w.ptz.tilt_deg),
                                 zoom=float(w.ptz.zoom)))
                   for w in r.waypoints],
        body_size_xyz_m=list(r.body_size_xyz_m),
        mission=dict(trigger=r.mission.trigger,
                     arrive_tolerance_m=float(r.mission.arrive_tolerance_m),
                     arrive_yaw_tolerance_deg=float(r.mission.arrive_yaw_tolerance_deg),
                     settle_s=float(r.mission.settle_s),
                     return_to_dock=bool(r.mission.return_to_dock),
                     route_planning=bool(r.mission.route_planning)),
        ptz=dict(enabled=bool(ptz.enabled), mount_xyz_m=list(ptz.mount_xyz_m),
                 zoom_range=list(ptz.zoom_range),
                 rgb=dict(resolution=list(ptz.rgb.resolution), hfov_deg=ptz.rgb.hfov_deg),
                 thermal=dict(resolution=list(ptz.thermal.resolution),
                              fov_deg=list(ptz.thermal.fov_deg) if ptz.thermal.fov_deg else None)),
    )


def _display_config(app_cfg) -> dict:
    """viewer.display plus the browser point budget and the thermal preview settings (all display-only)."""
    disp = app_cfg.viewer.display
    fov_cfg = disp.sensor_fov
    col = disp.colors
    cov_cfg = disp.coverage
    rgb_f = disp.rgb_frustum
    ov_cfg = disp.overlays
    unc_cfg = disp.uncoloured
    th_cfg = disp.thermal
    th_prev = app_cfg.sensors.thermal.preview
    br = app_cfg.viewer.browser
    return dict(
        alignment_warn_s=float(disp.alignment_warn_s),
        max_background_points=int(disp.max_background_points),
        range_color_m=list(disp.range_color_m),
        intensity_color_range=list(disp.intensity_color_range),
        fusion_bbox_fill_alpha=float(disp.fusion_bbox_fill_alpha),
        scan_point_budget=dict(
            default=int(br.max_points_per_scan),
            min=int(br.min_points_per_scan),
            max=int(br.max_points_per_scan_cap),
            step=int(br.points_per_scan_step),
        ),
        sensor_fov=dict(
            rgb_depth_m=float(fov_cfg.rgb_depth_m),
            side_depth_m=float(fov_cfg.side_depth_m),
            max_hfov_deg=float(fov_cfg.max_hfov_deg),
            max_vfov_deg=float(fov_cfg.max_vfov_deg),
            default_hfov_deg=float(fov_cfg.default_hfov_deg),
            default_vfov_deg=float(fov_cfg.default_vfov_deg),
        ),
        coverage=dict(
            upper_cone_height_m=float(cov_cfg.upper_cone_height_m),
            circle_segments=int(cov_cfg.circle_segments),
            fill_alpha=float(cov_cfg.fill_alpha),
        ),
        rgb_frustum=dict(
            top_plane_depth_m=float(rgb_f.top_plane_depth_m),
            side_plane_depth_m=float(rgb_f.side_plane_depth_m),
            default_opacity=float(rgb_f.default_opacity),
            grid_subdivisions=int(rgb_f.grid_subdivisions),
        ),
        overlays=dict(
            lidar_fov=bool(ov_cfg.lidar_fov),
            rgb_frustum_outlines=bool(ov_cfg.rgb_frustum_outlines),
            coverage=bool(ov_cfg.coverage),
            sensor_markers=bool(ov_cfg.sensor_markers),
        ),
        orbit_presets=[dict(name=o.name, label=o.label, yaw_deg=float(o.yaw_deg), pitch_deg=float(o.pitch_deg),
                            dist_m=float(o.dist_m)) for o in disp.orbit_presets],
        uncoloured=dict(
            color=unc_cfg.color,
            opacity=float(unc_cfg.opacity),
            point_size_px=float(unc_cfg.point_size_px),
        ),
        thermal=dict(
            palette=th_prev.palette,
            palette_stops=[list(s) for s in app_cfg.sensors.thermal.palettes[th_prev.palette]],
            range_c=[float(th_prev.range_c[0]), float(th_prev.range_c[1])],
            preview_rate_hz=float(th_prev.rate_hz),
            preview_grid=[int(th_prev.grid[0]), int(th_prev.grid[1])],
            cloud_layer_default=bool(th_cfg.cloud_layer_default),
            hotspots_default=bool(th_cfg.hotspots_default),
            preview_in_sim_default=bool(th_cfg.preview_in_sim_default),
            frustum_outlines_default=bool(th_cfg.frustum_outlines_default),
            default_opacity=float(th_cfg.default_opacity),
            unobserved_color=th_cfg.unobserved_color,
            unobserved_opacity=float(th_cfg.unobserved_opacity),
            unobserved_point_size_px=float(th_cfg.unobserved_point_size_px),
            hotspot_color=th_cfg.hotspot_color,
            placeholder_temperatures=bool(th_cfg.placeholder_temperatures),
        ),
        colors=dict(
            lidar_palette=list(col.lidar_palette),
            fusion_accum=col.fusion_accum,
            fusion_bbox=col.fusion_bbox,
            fusion_track=col.fusion_track,
            rgb=col.rgb,
            thermal=col.thermal,
            acoustic=col.acoustic,
            removed_bg=col.removed_bg,
            alerts=col.alerts,
            presentation=col.presentation,
            coverage=col.coverage,
            ref_grid=col.ref_grid,
        ),
    )


def build_client_config(app_cfg, *, source_kind: str, bg_pass: str | None, replay_pass: str | None,
                        replay_manifest: dict | None = None) -> dict:
    """Assemble browser configuration strictly from typed config and (for replay) the recorded run manifest."""
    cfg = app_cfg.as_dict()
    viewer = app_cfg.viewer
    is_replay = (source_kind == 'replay')
    sensors_cfg = cfg['sensors']
    calibration = {} if is_replay else load_scene_calibration()
    instruments = []
    for inst in app_cfg.sensors.instances:
        inst_cfg = dict(id=inst.id, type=inst.type, mount=inst.mount, side=inst.side)
        # Live RGB: the effective live acquisition profile (resolution, fps); others: the shared type block.
        tcfg = (rgb_acquisition_parameters(sensors_cfg, inst_cfg, 'live') if inst.type == 'rgb' and not is_replay
                else sensor_parameters(sensors_cfg, inst_cfg))
        instruments.append(_replay_instrument(inst, tcfg, replay_manifest or {}) if is_replay
                           else _live_instrument(inst, tcfg, calibration, sensors_cfg))
    presets = {k: dict(label=v.label, follow_cart=v.follow_cart,
                       follow_robot=getattr(v, 'follow_robot', False), eye=list(v.eye),
                       target=list(v.target), focal_mm=v.focal_mm)
               for k, v in app_cfg.presentation.presets.items()}
    return dict(
        source=source_kind, instruments=instruments, presets=presets,
        default_preset=app_cfg.presentation.default_preset,
        presentation=dict(
            resolution=list(app_cfg.presentation.resolution),
            horizontal_aperture_mm=float(app_cfg.presentation.horizontal_aperture_mm),
            preset_cameras=all_presentation_presets_calibration(cfg['presentation']),
            free_camera={k: list(v) for k, v in free_camera_limits(app_cfg.presentation.free_camera).items()},
        ),
        portal=_portal_geometry(app_cfg),
        robot=_robot_config(app_cfg),
        speed=dict(choices=list(viewer.speed.choices), allow_unthrottled=viewer.speed.allow_unthrottled),
        stale_after_s=viewer.stale_after_s, rate_window_s=viewer.rate_window_s,
        display=_display_config(app_cfg),
        fusion=dict(enabled=viewer.fusion.enabled, background_pass=bg_pass),
        replay_pass=replay_pass,
        profile_panel=dict(window_s=viewer.profile_panel.window_s, publish_hz=viewer.profile_panel.publish_hz,
                           stale_after_s=viewer.profile_panel.stale_after_s,
                           step_warn_p95_ms=viewer.profile_panel.step_warn_p95_ms,
                           latency_warn_p95_ms=viewer.profile_panel.latency_warn_p95_ms,
                           stack_keys=list(STACK_KEYS), stack_colors=dict(viewer.profile_panel.stack_colors),
                           segment_keys=list(SEGMENT_KEYS), segment_colors=dict(viewer.profile_panel.segment_colors)),
    )
