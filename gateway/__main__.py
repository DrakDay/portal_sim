"""Run the local viewer gateway (no Isaac Sim needed).

  live:    python -m gateway --live [--background pass_0004]     (sim/live.py running or started later)
  replay:  python -m gateway --replay pass_0005 [--rate 1.0] [--background pass_0004]
The viewer can switch between live and any recorded pass at runtime (POST /api/source); the flag picks the start.
--profile records a timeline profile under runtime.profiling.output_dir (default off; tools/profile_report.py).
Then open http://<runtime.gateway.host>:<runtime.gateway.port>/ in a browser on this machine.
"""
from __future__ import annotations

import argparse
import dataclasses
import logging
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def build_fusion_factory(app_cfg, background_pass: str | None, *, want_removed_bg=None):
    from fusion.lidar.background import Background
    from portal_core import Run
    from .fusion_worker import FusionWorker
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    cart, envelope = cfg['portal']['cart'], cfg['portal']['envelope']
    portal_cfg = dict(cart=dict(width_y=cart['width_y'], height=cart['height']), envelope=envelope)
    background = None
    if background_pass:
        background = Background.from_empty_run(Run(resources.run_input(background_pass)), lidar_cfg, fc['background_voxel_m'],
                                               fc['background_dilate_voxels'], resources=resources)
    vf = app_cfg.viewer.fusion
    max_bg = app_cfg.viewer.display.max_background_points

    def factory(on_result):
        return FusionWorker(lidar_cfg, cfg['fusion'], portal_cfg, background, cloud_every_scans=vf.cloud_every_scans,
                            cloud_max_points=vf.cloud_max_points, cloud_max_hz=vf.cloud_max_hz,
                            max_background_points=max_bg, want_removed_bg=want_removed_bg, on_result=on_result,
                            compute_device=app_cfg.runtime.gpu_device)
    return factory, background


def build_client_config(app_cfg, *, source_kind: str, bg_pass: str | None, replay_pass: str | None,
                        replay_manifest: dict | None = None) -> dict:
    """Assemble browser configuration strictly from typed config and (for replay) the recorded run manifest."""
    import math
    from portal_core.calibration.presentation import all_presentation_presets_calibration
    from portal_core.calibration.pinhole import camera_intrinsics, rotmat_to_rpy_deg
    from portal_core.sensors.instruments import rgb_acquisition_parameters, sensor_parameters
    from portal_core.calibration.scene_baseline import load_scene_calibration
    from portal_core.profiling.live_stats import SEGMENT_KEYS, STACK_KEYS
    from portal_core.live.control import free_camera_limits
    from portal_core.sensors.thermal import thermal_intrinsics

    cfg = app_cfg.as_dict()
    viewer = app_cfg.viewer
    disp = viewer.display
    fov_cfg = disp.sensor_fov
    col = disp.colors
    is_replay = (source_kind == 'replay')
    calib_base = {} if is_replay else load_scene_calibration(ROOT)
    man_calibs = (replay_manifest or {}).get('calibration') or {}
    man_devs = (replay_manifest or {}).get('devices') or {}
    sensors_cfg = cfg['sensors']
    instruments = []
    for inst in app_cfg.sensors.instances:
        inst_cfg = dict(id=inst.id, type=inst.type, mount=inst.mount, side=inst.side)
        # Live RGB: the effective live acquisition profile (resolution, fps); others: the shared type block.
        tcfg = (rgb_acquisition_parameters(sensors_cfg, inst_cfg, 'live') if inst.type == 'rgb' and not is_replay
                else sensor_parameters(sensors_cfg, inst_cfg))
        if is_replay:
            mcal = man_calibs.get(inst.id)
            mdev = man_devs.get(inst.id) or {}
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
            instruments.append(dict(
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
            ))
        else:
            cal = calib_base.get(inst.id, {})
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
            instruments.append(dict(
                id=inst.id, type=inst.type, frame=inst.frame, mount=inst.mount, side=inst.side,
                model=tcfg.get('model'), purpose=tcfg.get('purpose'),
                origin=cal.get('origin'), rpy_deg=cal.get('rpy_deg'),
                intrinsics=intr_cfg, pose=None,
                calibration_source='config_baseline',
                fov_deg=fov_deg, vfov_bounds_deg=vfov_bounds_deg, resolution=tcfg.get('resolution'),
                nominal_hz=nominal_hz, min_range_m=tcfg.get('min_range_m'),
                channels=tcfg.get('channels'), sample_rate_hz=tcfg.get('sample_rate_hz'),
                bracket_offset_xyz=tcfg.get('bracket_offset_xyz'),
            ))
    presets = {k: dict(label=v.label, follow_cart=v.follow_cart, eye=list(v.eye),
                       target=list(v.target), focal_mm=v.focal_mm)
               for k, v in app_cfg.presentation.presets.items()}
    portal_geom = dict(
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
    cov_cfg = disp.coverage
    rgb_f = disp.rgb_frustum
    ov_cfg = disp.overlays
    unc_cfg = disp.uncoloured
    th_cfg = disp.thermal
    th_prev = app_cfg.sensors.thermal.preview
    br = viewer.browser
    display_cfg = dict(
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
    return dict(
        source=source_kind, instruments=instruments, presets=presets,
        default_preset=app_cfg.presentation.default_preset,
        presentation=dict(
            resolution=list(app_cfg.presentation.resolution),
            horizontal_aperture_mm=float(app_cfg.presentation.horizontal_aperture_mm),
            preset_cameras=all_presentation_presets_calibration(cfg['presentation']),
            free_camera={k: list(v) for k, v in free_camera_limits(app_cfg.presentation.free_camera).items()},
        ),
        portal=portal_geom,
        speed=dict(choices=list(viewer.speed.choices), allow_unthrottled=viewer.speed.allow_unthrottled),
        stale_after_s=viewer.stale_after_s, rate_window_s=viewer.rate_window_s,
        display=display_cfg,
        fusion=dict(enabled=viewer.fusion.enabled, background_pass=bg_pass),
        replay_pass=replay_pass,
        profile_panel=dict(window_s=viewer.profile_panel.window_s, publish_hz=viewer.profile_panel.publish_hz,
                           stale_after_s=viewer.profile_panel.stale_after_s,
                           step_warn_p95_ms=viewer.profile_panel.step_warn_p95_ms,
                           latency_warn_p95_ms=viewer.profile_panel.latency_warn_p95_ms,
                           stack_keys=list(STACK_KEYS), stack_colors=dict(viewer.profile_panel.stack_colors),
                           segment_keys=list(SEGMENT_KEYS), segment_colors=dict(viewer.profile_panel.segment_colors)),
    )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay', help='recorded pass under runtime.runs_root')
    ap.add_argument('--rate', type=float, help='replay: initial rate (sim s per wall s; one of viewer.speed.choices); omit = paused at start')
    ap.add_argument('--background', help='empty-track pass for fusion background removal (overrides viewer.fusion.background_pass)')
    ap.add_argument('--no-fusion', action='store_true', help='do not run online fusion in the gateway')
    ap.add_argument('--port', type=int, help='override runtime.gateway.port')
    ap.add_argument('--profile', action='store_true',
                    help='record a timeline profile (runtime.profiling; the simulator launched from the viewer joins the '
                         'same session); report: tools/profile_report.py')
    a = ap.parse_args(argv)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from portal_core import Run, profiling
    from portal_core.profiling import live_stats
    from portal_core.config import load_config
    from portal_core.live.control import free_camera_limits
    from .app import Gateway
    from .server import make_server
    from .sources import LiveLink, ReplaySource, discover_runs
    from .state import LIVE, REPLAY

    overrides = {}
    if a.port is not None:
        overrides['runtime'] = {'gateway': {'port': a.port}}
    if a.no_fusion:
        overrides['viewer'] = {'fusion': {'enabled': False}}
    if a.profile:
        overrides.setdefault('runtime', {})['profiling'] = {'enabled': True}
    app_cfg = load_config(overrides=overrides or None)
    profile = profiling.start_from_config('gateway', app_cfg)
    viewer, live, gw = app_cfg.viewer, app_cfg.runtime.live, app_cfg.runtime.gateway
    live_stats.attach(profile, viewer.profile_panel)
    if a.rate is not None and a.rate not in viewer.speed.choices:
        ap.error(f'--rate must be one of {list(viewer.speed.choices)}')
    bg_pass = a.background or viewer.fusion.background_pass
    gateway_ref: list = []
    factory, background = (build_fusion_factory(app_cfg, bg_pass,
                                                want_removed_bg=lambda: bool(gateway_ref and gateway_ref[0].removed_bg_requested))
                           if viewer.fusion.enabled else (None, None))
    instruments = [dict(id=i.id, type=i.type, frame=i.frame) for i in app_cfg.sensors.instances]
    presets = {k: dict(label=v.label, follow_cart=v.follow_cart) for k, v in app_cfg.presentation.presets.items()}
    source_kind = LIVE if a.live else REPLAY
    gateway = Gateway(source_kind, viewer_cfg=viewer, presets=presets, instruments=instruments, fusion_factory=factory,
                      free_camera=free_camera_limits(app_cfg.presentation.free_camera))
    gateway_ref.append(gateway)
    bg_for_client = bg_pass if background else None

    def make_source(kind, pass_name, on_message, on_connection):
        """Data source + browser configuration for live or a recorded pass (also used by POST /api/source)."""
        if kind == LIVE:
            source = LiveLink(live, on_message, on_connection, ack_timeout_s=viewer.control_ack_timeout_s)
            return source, build_client_config(app_cfg, source_kind=LIVE, bg_pass=bg_for_client, replay_pass=None)
        run_dir = app_cfg.resources.run_input(pass_name)
        if not (run_dir / 'manifest.json').is_file():
            raise FileNotFoundError(f'{pass_name}: no recorded pass with a manifest under runtime.runs_root')
        run = Run(run_dir)
        if not run.lidar_streams:
            raise ValueError(f'{pass_name}: the recording has no LiDAR streams')
        source = ReplaySource(run, on_message, rate=a.rate, status_hz=viewer.status_hz,
                              rtf_window_s=viewer.rtf_window_s,
                              thermal_palettes=app_cfg.as_dict()['sensors']['thermal']['palettes'],
                              prepare_threads=viewer.replay.prepare_threads, lookahead_items=viewer.replay.lookahead_items)
        return source, build_client_config(app_cfg, source_kind=REPLAY, bg_pass=bg_for_client, replay_pass=pass_name,
                                           replay_manifest=run.manifest)

    gateway.set_source_factory(make_source)
    if viewer.sim_launch.enabled:
        from portal_core.live.control import ControlClient
        from portal_core.simulator_cli import launch_schema
        from .sim_launcher import SimLauncher

        def shutdown_sim():
            client = ControlClient(live.host, live.control_port, connect_timeout_s=live.connect_attempt_timeout_s)
            try:
                client.request('shutdown', {}, timeout_s=viewer.control_ack_timeout_s)
            finally:
                client.close()

        def to_live():
            if gateway.state.source != LIVE:
                gateway.switch_source(dict(kind=LIVE))

        launch_profile: list = []                 # gateway session started for a launch (性能记录), closed when the sim exits

        def sim_environment(options):
            """性能记录 on: this gateway profiles (starting a session now if it does not yet) and the simulator joins the
            same session; off: the simulator does not profile, whatever the gateway's environment says."""
            if not options.get('profile'):
                return dict(os.environ, PORTAL_SIM_PROFILING_ENABLED='0')
            session = profiling.current_session()
            if session is None:
                settings = dataclasses.replace(app_cfg.runtime.profiling, enabled=True)
                session = profiling.start('gateway', settings, app_cfg.resources.writable(settings.output_dir))
                live_stats.attach(session, viewer.profile_panel)
                launch_profile.append(session)
            return profiling.child_environment(os.environ, session)

        def sim_exited():
            while launch_profile:
                launch_profile.pop().close()

        gateway.launcher = SimLauncher(root=ROOT, log_dir=app_cfg.resources.writable(app_cfg.resources.output / 'sim_live_logs'),
                                       settings=viewer.sim_launch, load_config=load_config, on_started=to_live,
                                       shutdown=shutdown_sim, env_for=sim_environment, on_exit=sim_exited)
        gateway.launch_schema = launch_schema(app_cfg)
    gateway.set_run_lister(lambda: discover_runs(app_cfg.resources.runs))
    from .profile_history import ProfileHistory

    def recording_session():
        s = profiling.current_session()
        return None if s is None else s.session

    gateway.profile_history = ProfileHistory(app_cfg.resources.writable(app_cfg.runtime.profiling.output_dir),
                                             current_session=recording_session)
    on_message, on_connection = gateway.bound_callbacks()
    source, client_config = make_source(source_kind, a.replay, on_message, on_connection)
    gateway.client_config, gateway.replay_pass = client_config, a.replay
    if not a.live:
        gateway.on_connection(True, None)
    server = make_server(gateway, gw.host, gw.port, ROOT / 'viewer', client_config, keepalive_s=viewer.browser.keepalive_s)
    gateway.start(source)
    if a.replay and a.rate is not None:
        gateway.control(dict(cmd='start'))
    logging.getLogger(__name__).info('gateway %s on http://%s:%s/ (fusion %s, background %s)', source_kind, gw.host,
                                     server.server_address[1], 'on' if factory else 'off', bg_pass if background else None)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        gateway.close()
        if profile is not None:
            profile.close()
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s', stream=sys.stdout)
    sys.exit(main())
