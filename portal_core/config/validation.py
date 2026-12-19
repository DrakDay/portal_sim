"""Rules that span several configuration files (run once by load_config, before any runtime starts).

Rules about a single value belong in the schema (Bounds, Literal, Annotated tags).
"""
from __future__ import annotations

import math
import re
from dataclasses import asdict, fields
from typing import get_args

from portal_core.config.errors import ConfigError, require
from portal_core.config.model import Config
from portal_core.config.resources import is_under, resolve_path
from portal_core.config.schema.cart_model import MaterialName
from portal_core.config.schema.robot import POLICY_TRAINED_HZ
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.config.schema.sensors import SUPPORTED_MOUNTS, SensorsConfig
from portal_core.sensors.image_stream import probe_event_updates
from portal_core.profiling.live_stats import SEGMENT_KEYS, STACK_KEYS
from portal_core.sensors.rgb import RGB_PROFILES, check_rgb_resolution, rgb_sensor_size_mm
from portal_core.sensors.thermal import thermal_intrinsics


def validate(cfg: Config) -> None:
    """Every rule that spans configuration files, in a fixed order: the first violated rule is the one reported."""
    s, c = cfg.sensors, cfg.capture
    _validate_rgb(cfg)
    _validate_lidar_hardware(cfg)
    _validate_instances(s)
    lidar_sides = {i.side for i in s.instances if i.type == 'lidar'}
    require(bool(c.lidar.sides) and len(set(c.lidar.sides)) == len(c.lidar.sides)
            and set(c.lidar.sides) <= lidar_sides, 'capture.lidar.sides', 'expected unique configured LiDAR sides')
    _validate_scene_paths(cfg)
    _validate_thermal(cfg)
    _validate_pass_timing(cfg)
    array = s.acoustic.array_geometry
    require(s.acoustic.channels == array.rows * array.cols, 'sensors.acoustic.channels', 'must equal rows × cols')
    _validate_ports(cfg)
    _validate_rig_geometry(cfg)
    _validate_views_and_viewer(cfg)
    _validate_cart_model(cfg)
    _validate_lab_edits(cfg)
    _validate_lidar_returns(cfg)
    _validate_robot(cfg)
    _validate_asset_paths(cfg)


def _validate_rgb(cfg: Config) -> None:
    """RGB sensor, lens image circle, per-camera overrides and acquisition profiles."""
    s, c = cfg.sensors, cfg.capture
    sensor = s.rgb.sensor
    require(sensor.max_fps <= c.timeline.updates_hz, 'sensors.rgb.sensor.max_fps',
            'must not exceed capture.timeline.updates_hz')
    active = rgb_sensor_size_mm(dict(resolution=sensor.resolution, pixel_size_um=sensor.pixel_size_um))
    for k, (nominal, derived) in enumerate(zip(sensor.size_mm, active)):
        require(abs(nominal - derived) <= 0.01 * nominal, f'sensors.rgb.sensor.size_mm.{k}',
                f'{nominal} mm differs > 1 % from resolution x pixel_size_um = {derived:.3f} mm')
    diagonal = math.hypot(*active)
    for key, lens in (('sensors.rgb.lens', s.rgb.lens), ('sensors.rgb.side_mount.lens', s.rgb.side_mount.lens)):
        require(lens.min_image_circle_mm >= diagonal, f'{key}.min_image_circle_mm',
                f'must cover the sensor diagonal {diagonal:.2f} mm (vignetting)')
    rgb_ids = {i.id for i in s.instances if i.type == 'rgb'}
    for cam_id in s.rgb.camera_overrides:
        require(cam_id in rgb_ids, f'sensors.rgb.camera_overrides.{cam_id}', f'not an rgb instrument {sorted(rgb_ids)}')
    try:
        check_rgb_resolution(sensor.resolution, sensor.resolution)
    except ValueError as exc:
        raise ConfigError(f'sensors.rgb.sensor.resolution: {exc}') from exc
    for name in RGB_PROFILES:
        profile = getattr(s.rgb.profiles, name)
        candidates = [(f'sensors.rgb.profiles.{name}', profile.resolution, profile.fps)]
        for cam_id, override in s.rgb.camera_overrides.items():
            o = getattr(override, name)
            if o is not None:
                candidates.append((f'sensors.rgb.camera_overrides.{cam_id}.{name}', o.resolution or profile.resolution,
                                   o.fps or profile.fps))
        for key, resolution, fps in candidates:
            try:
                check_rgb_resolution(resolution, sensor.resolution)
            except ValueError as exc:
                raise ConfigError(f'{key}.resolution: {exc}') from exc
            require(fps <= sensor.max_fps, f'{key}.fps', f'must not exceed sensors.rgb.sensor.max_fps ({sensor.max_fps})')
            require(s.rgb.exposure_s <= 1.0 / fps, 'sensors.rgb.exposure_s', f'must not exceed the {key} frame period')
            if s.rgb.render_mode == 'rtx_multitick':
                # A multi-tick camera renders every updates_hz/fps updates. A non-integer ratio puts
                # its frames off the update grid, where the render-latency probe cannot place them
                # (measured 2026-12-19: 23 Hz on a 60 Hz timeline raises 'probe lags not on the update
                # grid' and fails the pass). Caught here rather than mid-pass.
                hz = cfg.capture.timeline.updates_hz
                require(abs(hz / fps - round(hz / fps)) < 1e-9, f'{key}.fps',
                        f'with sensors.rgb.render_mode: rtx_multitick it must divide '
                        f'capture.timeline.updates_hz ({hz:g}) evenly; {fps:g} Hz gives {hz / fps:.4f} '
                        f'updates per frame. Use a divisor (e.g. 20 or 30) or render_mode: every_update')


def _validate_lidar_hardware(cfg: Config) -> None:
    """LiDAR simulation variant against the configured hardware, and the range-noise curve."""
    s = cfg.sensors
    lidar = s.lidar
    variant = re.fullmatch(r'OS0_REV\d+_(\d+)ch(\d+)hz(\d+)res', lidar.sim_variant)
    require(variant is not None, 'sensors.lidar.sim_variant', 'expected an OS0 revision/channel/rate/resolution profile')
    native, hz, columns = map(int, variant.groups())
    require(hz == lidar.rotation_hz, 'sensors.lidar.rotation_hz', 'does not match sensors.lidar.sim_variant')
    require(columns == lidar.horizontal_resolution, 'sensors.lidar.horizontal_resolution', 'does not match sensors.lidar.sim_variant')
    require(native > 0 and native <= 65536 and native % lidar.channels == 0, 'sensors.lidar.channels',
            'must divide the native channel count in sensors.lidar.sim_variant')
    for field in ('range_precision_m', 'range_accuracy_m'):
        require(lidar.hardware_revision in getattr(lidar, field), f'sensors.lidar.{field}.{lidar.hardware_revision}', 'missing')
    noise = lidar.range_noise
    if noise is not None:
        require(noise.knee_m < noise.far_m, 'sensors.lidar.range_noise.far_m', 'must exceed knee_m')
        require(noise.sigma_near_m <= noise.sigma_far_m, 'sensors.lidar.range_noise.sigma_far_m', 'must be at least sigma_near_m')


def _validate_pass_timing(cfg: Config) -> None:
    """Render-latency probe inside warm-up, travel direction and step size of the pass."""
    s, c = cfg.sensors, cfg.capture
    rl = c.render_latency
    warmup_updates = int(math.floor(c.pass_.warmup_s * c.timeline.updates_hz + 1e-9))
    need = rl.step_update + rl.hold_updates + rl.max_latency_updates
    require(not rl.enabled or need < warmup_updates, 'capture.render_latency',
            f'step_update + hold_updates + max_latency_updates = {need} must stay below the {warmup_updates} warm-up updates')
    cams = {i.id for i in s.instances if i.type in ('rgb', 'thermal')}
    require(not rl.enabled or not cams or bool(set(rl.probe_cameras) & cams), 'capture.render_latency.probe_cameras',
            'none is a configured camera instrument (the probe copies the optics and pose of the first configured one)')
    require(c.pass_.x_start != c.pass_.x_end, 'capture.pass.x_end', 'must differ from x_start (travel direction = sign)')
    require(c.pass_.motion.step_m <= abs(c.pass_.x_end - c.pass_.x_start), 'capture.pass.motion.step_m', 'larger than the travel')
    # Longest multi-tick frame period of this run, over every sensor that renders at its own rate.
    periods = {}
    th = s.thermal
    if th.render_mode == 'rtx_multitick' and any(i.type == 'thermal' for i in s.instances):
        periods['sensors.thermal.fps'] = round(c.timeline.updates_hz / th.fps)
    if s.rgb.render_mode == 'rtx_multitick' and any(i.type == 'rgb' for i in s.instances):
        periods['sensors.rgb.profiles'] = round(c.timeline.updates_hz / s.rgb.profiles.live.fps)
    if rl.enabled and periods:
        period = max(periods.values())
        # Period 2 is pinned by an odd hold_updates: the on and off changes then fall on different
        # phases. Period 3 and above cannot be pinned by two changes at all (two lags differ by at most
        # one, so the bounds [m-k+1, m] never intersect in a single integer), so the probe steps the
        # cart once per phase instead -- RenderLatencyProbe.event_updates. Nothing to require of
        # hold_updates there; the probe derives its own gaps. Only the warm-up has to be long enough,
        # which latency_window_check verifies with the same period.
        if period >= 3:
            # One pose change per phase pushes the last event later, so re-check the warm-up budget
            # against the same event schedule the probe will use.
            last = probe_event_updates(rl.step_update, rl.hold_updates, period)[-1]
            need = last + rl.max_latency_updates
            require(need < warmup_updates, 'capture.render_latency',
                    f'multi-tick frames every {period} updates ({", ".join(periods)}) need {period + 1} probe pose '
                    f'changes, finishing at update {need}, which must stay below the {warmup_updates} warm-up updates')
        if period == 2:
            require(rl.hold_updates % 2, 'capture.render_latency.hold_updates',
                    f'multi-tick frames every 2 updates ({", ".join(periods)}): the two probe changes must fall on '
                    'different update phases, so hold_updates must be odd')


def _validate_ports(cfg: Config) -> None:
    """Live, control and gateway ports: distinct and never the Isaac python_server port."""
    live, gw = cfg.runtime.live, cfg.runtime.gateway
    for key, port in (('runtime.live.port', live.port), ('runtime.live.control_port', live.control_port),
                      ('runtime.gateway.port', gw.port)):
        require(port != ISAAC_PYTHON_SERVER_PORT, key, 'reserved for Isaac python_server')
    require(len({live.port, live.control_port, gw.port}) == 3, 'runtime.live.control_port',
            'live, control and gateway ports must differ')


def _validate_rig_geometry(cfg: Config) -> None:
    """Measured gauge, posts around the track, rail profile and the fusion corridor against the cart height."""
    p, lab = cfg.portal, cfg.lab_room
    require(lab.measured.gauge_center_to_center == p.rail.gauge, 'lab_room.measured.gauge_center_to_center',
            'does not match portal.rail.gauge used to derive cart_model.wheel.center_y')
    require(p.portal.post_inner_y.right < -p.rail.gauge / 2 < p.rail.gauge / 2 < p.portal.post_inner_y.left,
            'portal.portal.post_inner_y', 'posts must enclose the track')
    profile = p.rail.profile
    if profile is not None:
        require(profile.head_thickness + profile.foot_thickness < p.rail.height, 'portal.rail.profile', 'head and foot exceed rail height')
    require(cfg.fusion.lidar_online.corridor_z_floor_m < p.cart.height + p.envelope.vertical_tolerance,
            'fusion.lidar_online.corridor_z_floor_m', 'must be below the top of the corridor')


def _validate_views_and_viewer(cfg: Config) -> None:
    """Presentation presets, browser point budget, profile-panel keys and validation views."""
    require(cfg.presentation.default_preset in cfg.presentation.presets, 'presentation.default_preset', 'unknown preset')
    vb = cfg.viewer.browser
    require(vb.min_points_per_scan <= vb.max_points_per_scan <= vb.max_points_per_scan_cap,
            'viewer.browser.max_points_per_scan',
            f'must lie in [{vb.min_points_per_scan}, {vb.max_points_per_scan_cap}]')
    require(vb.points_per_scan_step <= vb.max_points_per_scan_cap,
            'viewer.browser.points_per_scan_step',
            f'must not exceed max_points_per_scan_cap ({vb.max_points_per_scan_cap})')
    require(set(cfg.viewer.profile_panel.stack_colors) == set(STACK_KEYS), 'viewer.profile_panel.stack_colors',
            f'expected exactly the update parts {list(STACK_KEYS)}')
    require(set(cfg.viewer.profile_panel.segment_colors) == set(SEGMENT_KEYS), 'viewer.profile_panel.segment_colors',
            f'expected exactly the delay segments {list(SEGMENT_KEYS)}')
    require(bool(cfg.cart_validation.views), 'cart_validation.views', 'expected at least one view')
    for key, views in (('presentation.presets', cfg.presentation.presets), ('cart_validation.views', cfg.cart_validation.views)):
        for name, view in views.items():
            require(view.eye != view.target, f'{key}.{name}.target', 'must differ from eye')
    # A preset follows one thing or nothing: the cart moves along +X and the robot moves in X and Y, so
    # "both" has no meaning and would silently pick one.
    for name, preset in cfg.presentation.presets.items():
        require(not (preset.follow_cart and getattr(preset, 'follow_robot', False)),
                f'presentation.presets.{name}.follow_robot',
                'a preset follows the cart or the robot, not both')
        if getattr(preset, 'follow_robot', False):
            require(cfg.robot.enabled, f'presentation.presets.{name}.follow_robot',
                    'follows the inspection robot, which robot.enabled turns off')


def _validate_cart_model(cfg: Config) -> None:
    """Wheel profile segment and the materials every cart part needs."""
    rec = cfg.cart_model.reconstruction
    require(rec.tread_profile_segment < len(rec.wheel_profile) - 1, 'cart_model.reconstruction.tread_profile_segment',
            'outside the wheel profile')
    for name in get_args(MaterialName):
        require(name in rec.appearance.materials, f'cart_model.reconstruction.appearance.materials.{name}', 'missing')


def _validate_lab_edits(cfg: Config) -> None:
    """Selection boxes of the 3DGS edits and the boxes excluded from the LiDAR room proxy."""
    lab = cfg.lab_room
    for edit_name in ('hollow_cart', 'background_cleanup'):
        edit = getattr(lab, edit_name)
        groups = {'boxes': edit.boxes}
        if edit_name == 'background_cleanup':
            groups['restored_for_display'] = edit.restored_for_display
        for name, boxes in groups.items():
            base = f'lab_room.{edit_name}.{name}'
            require(len({b.name for b in boxes}) == len(boxes), base, 'duplicate box name')
            for i, box in enumerate(boxes):
                require(all(a < b for a, b in zip(box.min, box.max)), f'{base}.{i}.max', 'must exceed min on each axis')
                if box.only_color is not None:
                    require(box.only_color in edit.colors, f'{base}.{i}.only_color', 'unknown colour filter')
    _validate_room_unified(cfg)


def _validate_room_unified(cfg: Config) -> None:
    """The unified room asset: its named groups are what hit classes and thermal rules select by."""
    ru = cfg.lab_room.room_unified
    require(_PRIM_PATH.fullmatch(ru.root_prim) is not None, 'lab_room.room_unified.root_prim',
            f'invalid USD prim path {ru.root_prim!r}')
    seen: dict[str, str] = {}
    for group, meshes in ru.groups.items():
        for mesh in meshes:
            require('/' not in mesh, f'lab_room.room_unified.groups.{group}',
                    f'{mesh!r} must be a mesh name, not a path')
            require(mesh not in seen, f'lab_room.room_unified.groups.{group}',
                    f'{mesh!r} is already in group {seen.get(mesh)!r}; a mesh belongs to one group')
            seen[mesh] = group


def _validate_lidar_returns(cfg: Config) -> None:
    """LiDAR return-processing chain, hit classes and what replacing 3DGS returns requires."""
    c, lab = cfg.capture, cfg.lab_room
    steps = c.lidar.return_processing
    require(len(set(steps)) == len(steps), 'capture.lidar.return_processing', 'duplicate step')
    # capture.lidar.gs_returns (replace / keep) is applied by this step and recorded in capture_diagnostics.gs_returns.
    for step, key in (('gs_returns', 'gs_returns'), ('lidar_bodies', 'lidar_bodies')):
        # The step applies capture.lidar.<key> and records manifest capture_diagnostics.<step>.
        require(step in steps, 'capture.lidar.return_processing', f'must include {step} (applies capture.lidar.{key}; manifest diagnostics need it)')
    # Bodies occlude the re-cast 3DGS returns, and must be compared with the noise-free truth ranges: noise comes last.
    canonical = ('gs_returns', 'lidar_bodies', 'range_noise')
    present = [s for s in canonical if s in steps]
    require([s for s in steps if s in canonical] == present, 'capture.lidar.return_processing',
            f'steps must keep the order {" -> ".join(present)} (lidar_bodies after gs_returns and before range_noise)')
    require(len(set(c.lidar.other_sensor_bodies)) == len(c.lidar.other_sensor_bodies), 'capture.lidar.other_sensor_bodies', 'duplicate type')
    _validate_hit_classes(cfg)
    if c.lidar.gs_returns == 'replace':
        require(cfg.scene.room_splat, 'capture.lidar.gs_returns', 'replacement requires scene.room_splat')
        # The rays that hit the 3DGS are re-cast against these roots; without the room mesh among them the
        # whole room would stop returning, so the replacement would silently drop most of the scan.
        require(cfg.scene.paths.room_unified in c.lidar.replace_static_roots, 'capture.lidar.replace_static_roots',
                f'must include scene.paths.room_unified ({cfg.scene.paths.room_unified}) when gs_returns is replace')


def _validate_asset_paths(cfg: Config) -> None:
    """Source-scan files and derived lab assets resolve inside their configured roots."""
    lab = cfg.lab_room
    source = cfg.resources.source_path(lab.source.dir, 'lab_room.source.dir')
    for name in ('scene', 'gaussians', 'cameras'):
        path = resolve_path(source, getattr(lab.source, name), f'lab_room.source.{name}')
        require(is_under(path, source), f'lab_room.source.{name}', 'must be inside the source scan directory')
    for name in ('cart_display', 'hollow_cart', 'background_cleanup'):
        asset = getattr(lab, name)
        if asset is not None:
            cfg.resources.lab_path(asset.output, f'lab_room.{name}.output')
    # The unified room mesh is committed, not generated, but lives in the same lab asset directory.
    cfg.resources.lab_path(lab.room_unified.source, 'lab_room.room_unified.source')


def _require_suffixes_precede_catch_all(rules: list[tuple[str, tuple[str, ...] | None]], key: str) -> None:
    """A rule with suffixes must come before the plain rule on the same scene path.

    Both hit classes and thermal part rules match in order, so a plain rule listed first would swallow
    every hit in the subtree and the narrower rule would never fire. Silent when wrong, hence a rule.
    """
    seen_catch_all: set[str] = set()
    for i, (scene_path, suffixes) in enumerate(rules):
        if suffixes is None:
            seen_catch_all.add(scene_path)
        else:
            require(scene_path not in seen_catch_all, f'{key}.{i}.suffixes',
                    f'must precede the rule without suffixes on scene_path {scene_path!r}, which would match first')


def _require_known_group_meshes(cfg: Config, rules: list[tuple[str, tuple[str, ...] | None]], key: str) -> None:
    """Suffixes may only name meshes the unified room asset declares as a group (lab_room.room_unified.groups)."""
    known = {m for meshes in cfg.lab_room.room_unified.groups.values() for m in meshes}
    for i, (scene_path, suffixes) in enumerate(rules):
        if suffixes is None:
            continue
        require(scene_path == 'room_unified', f'{key}.{i}.suffixes',
                f'only scene_path room_unified has named mesh groups (got {scene_path!r})')
        for mesh in suffixes:
            require(mesh in known, f'{key}.{i}.suffixes',
                    f'{mesh!r} is not in lab_room.room_unified.groups (known: {sorted(known)})')


def _validate_hit_classes(cfg: Config) -> None:
    hc = cfg.hit_classes
    scene_keys = {f.name for f in fields(cfg.scene.paths)}
    for i, cls in enumerate(hc.prefixed):
        require(cls.scene_path in scene_keys, f'hit_classes.prefixed.{i}.scene_path',
                f'unknown scene path {cls.scene_path!r} (expected one of {sorted(scene_keys)})')
    for i, cls in enumerate(hc.prefixed):
        require(cls.sensor_child is None or cls.sensor_type is not None, f'hit_classes.prefixed.{i}.sensor_child',
                'needs sensor_type')
        require(cls.suffixes is None or cls.sensor_type is None, f'hit_classes.prefixed.{i}.suffixes',
                'cannot be combined with sensor_type')
    require(any(c.scene_path == 'cart' and c.sensor_type is None for c in hc.prefixed), 'hit_classes.prefixed',
            "needs a class with scene_path 'cart' (evaluation cart metrics, viewer cart cloud)")
    _require_suffixes_precede_catch_all([(c.scene_path, c.suffixes) for c in hc.prefixed], 'hit_classes.prefixed')
    _require_known_group_meshes(cfg, [(c.scene_path, c.suffixes) for c in hc.prefixed], 'hit_classes.prefixed')
    labels = [hc.unmapped.label, *(c.label for c in hc.prefixed), hc.other.label]
    require(len(set(labels)) == len(labels), 'hit_classes', 'duplicate label')
    names = [v.name for v in hc.viewer_palette]
    require(len(set(names)) == len(names), 'hit_classes.viewer_palette', 'duplicate name')
    for key, cls in (('unmapped', hc.unmapped), ('other', hc.other), *((f'prefixed.{i}', c) for i, c in enumerate(hc.prefixed))):
        require(cls.viewer in names, f'hit_classes.{key}.viewer', f'{cls.viewer!r} is not in viewer_palette')
    # The viewer's background toggle hides class index 0.
    require(names[0] == hc.unmapped.viewer, 'hit_classes.viewer_palette', f'first entry must be {hc.unmapped.viewer!r}')


_PRIM_PATH = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def _under_prim(path: str, parent: str) -> bool:
    return path.startswith(parent + '/')


def _validate_instances(s: SensorsConfig) -> None:
    ids = [i.id for i in s.instances]
    require(len(set(ids)) == len(ids), 'sensors.instances', 'duplicate instrument id')
    for k, inst in enumerate(s.instances):
        key = f'sensors.instances.{k}'
        require(inst.frame == f'{s.frames.prefix}/{inst.id}', f'{key}.frame', f'expected {s.frames.prefix}/{inst.id}')
        supported = sorted(t for t in SUPPORTED_MOUNTS[inst.mount])
        require(inst.type in SUPPORTED_MOUNTS[inst.mount], f'{key}.mount',
                f'{inst.mount} cannot place type {inst.type!r} (supported: {supported})')
        if inst.mount == 'post_inner_face':
            require(inst.side is not None, f'{key}.side', 'required for post_inner_face')
        else:
            require(inst.side is None, f'{key}.side', f'not used by mount {inst.mount}')
    # Same type, mount and side read the same parameter block, i.e. the same pose and housing.
    seen = {}
    for k, inst in enumerate(s.instances):
        pose = (inst.type, inst.mount, inst.side)
        require(pose not in seen, f'sensors.instances.{k}', f'same type, mount and side as sensors.instances.{seen.get(pose)}')
        seen[pose] = k


def _validate_thermal(cfg: Config) -> None:
    """M3: thermal optics vs spec FOV, preview, temperature rules, injected defects and nominal parts."""
    th = cfg.sensors.thermal
    intr = thermal_intrinsics(th.resolution, th.fov_deg, asdict(th.distortion), cfg.sensors.camera_defaults.horizontal_aperture_mm)
    require(abs(intr['vfov_deg'] - th.fov_deg[1]) <= 0.5, 'sensors.thermal.distortion',
            f"implies a vertical FOV of {intr['vfov_deg']:.2f} deg, spec fov_deg[1] is {th.fov_deg[1]} (tolerance 0.5)")
    xe, ye = (math.tan(math.radians(a) / 2) for a in th.fov_deg)
    d = th.distortion
    r2 = xe * xe + ye * ye                                  # image corner: the radial map must still be increasing
    require(1 + r2 * (3 * d.k1 + r2 * (5 * d.k2 + 7 * d.k3 * r2)) > 0, 'sensors.thermal.distortion',
            'radial distortion folds over before the image corner')
    w, h = th.resolution
    gw, gh = th.preview.grid
    require(w % gw == 0 and h % gh == 0, 'sensors.thermal.preview.grid', f'must divide the resolution {w}x{h}')
    require(th.preview.rate_hz <= th.fps, 'sensors.thermal.preview.rate_hz', 'must not exceed sensors.thermal.fps')
    require(th.preview.palette in th.palettes, 'sensors.thermal.preview.palette', 'must be a key of sensors.thermal.palettes')
    for name, stops in th.palettes.items():
        ts = [s[0] for s in stops]
        require(len(ts) >= 2 and ts[0] == 0.0 and ts[-1] == 1.0 and all(a < b for a, b in zip(ts, ts[1:])),
                f'sensors.thermal.palettes.{name}', 'stops need t from 0 to 1, strictly increasing')
    require(th.fps <= cfg.capture.timeline.updates_hz, 'sensors.thermal.fps', 'must not exceed capture.timeline.updates_hz')
    tp = cfg.temperatures
    require('*' in tp.cart_parts[-1].match, f'temperatures.cart_parts.{len(tp.cart_parts) - 1}.match',
            "the last rule must match every cart prim ('*')")
    names = [r.name for r in tp.cart_parts] + [r.name for r in tp.static_parts] + ['background']
    require(len(set(names)) == len(names), 'temperatures', 'part rule names must be unique')
    paths = asdict(cfg.scene.paths)
    for k, r in enumerate(tp.static_parts):
        require(r.scene_path in paths, f'temperatures.static_parts.{k}.scene_path', f'not a scene.paths key {sorted(paths)}')
    rules = [(r.scene_path, r.suffixes) for r in tp.static_parts]
    _require_suffixes_precede_catch_all(rules, 'temperatures.static_parts')
    _require_known_group_meshes(cfg, rules, 'temperatures.static_parts')
    for name in tp.batch.types:
        require(name in tp.faults, 'temperatures.batch.types', f'{name} has no temperatures.faults entry')
    n_axles = len(cfg.cart_model.axle.x)
    for k, axle in enumerate(tp.batch.axles):
        require(axle <= n_axles, f'temperatures.batch.axles.{k}', f'the cart has {n_axles} axles')
    for k, dfx in enumerate(cfg.capture.pass_.defects):
        key = f'capture.pass.defects.{k}'
        require(dfx.type in tp.faults, f'{key}.type', 'no temperatures.faults entry')
        lo, hi = tp.faults[dfx.type].delta_c
        require(lo <= dfx.delta_c <= hi, f'{key}.delta_c', f'outside temperatures.faults.{dfx.type}.delta_c [{lo}, {hi}]')
        require(dfx.axle <= n_axles, f'{key}.axle', f'the cart has {n_axles} axles')
    parts = [q.name for q in cfg.fusion.thermal.nominal_parts]
    require(len(set(parts)) == len(parts), 'fusion.thermal.nominal_parts', 'names must be unique')


def _validate_scene_paths(cfg: Config) -> None:
    paths = cfg.scene.paths
    for name in fields(paths):
        value = getattr(paths, name.name)
        require(_PRIM_PATH.fullmatch(value) is not None, f'scene.paths.{name.name}', f'invalid USD prim path {value!r}')
    require(paths.world.count('/') == 1, 'scene.paths.world', 'expected a single root prim')
    for name in fields(paths):
        if name.name != 'world':
            require(_under_prim(getattr(paths, name.name), paths.world), f'scene.paths.{name.name}', f'must be under {paths.world}')
    for child, parent in (('sensors', 'portal'),):
        require(_under_prim(getattr(paths, child), getattr(paths, parent)), f'scene.paths.{child}', f'must be under scene.paths.{parent}')
    # The unified room mesh is hidden from the cameras: the picture comes from the 3DGS, and the closed
    # proxy shell would otherwise block the dome and sun light (2026-12-12 measurement, see scene.yaml).
    require(paths.room_unified in cfg.scene.camera_hidden_paths, 'scene.camera_hidden_paths',
            f'must include scene.paths.room_unified ({paths.room_unified})')
    require(paths.room_unified in cfg.scene.shadow_excluded_paths, 'scene.shadow_excluded_paths',
            f'must include scene.paths.room_unified ({paths.room_unified})')
    # The cart Xform holds exactly one child, the component (sim/scene_builder/checks.py check_single_mesh_cart).
    require(paths.cart_component.rsplit('/', 1)[0] == paths.cart, 'scene.paths.cart_component',
            f'must be a direct child of scene.paths.cart ({paths.cart}/<name>)')
    for key, values in (('scene.camera_hidden_paths', cfg.scene.camera_hidden_paths),
                        ('scene.shadow_excluded_paths', cfg.scene.shadow_excluded_paths),
                        ('capture.lidar.replace_static_roots', cfg.capture.lidar.replace_static_roots),
                        ('presentation.camera_path', (cfg.presentation.camera_path,))):
        for path in values:
            require(_PRIM_PATH.fullmatch(path) is not None, key, f'invalid USD prim path {path!r}')
            require(_under_prim(path, paths.world), key, f'{path!r} must be under {paths.world}')
    missing = {i.type for i in cfg.sensors.instances} - set(cfg.scene.display_colors.sensor)
    require(not missing, 'scene.display_colors.sensor', f'missing colours for {sorted(missing)}')


def _validate_robot(cfg: Config) -> None:
    """Inspection robot: waypoints inside the room, clear of the fusion corridor, and no accidental portal transit.

    The robot walks on a dynamically simulated gait, so every pose is approximate; these rules reject a geometry
    that cannot work at all, not an imprecise one. Bounds come from the measured room, not from assumptions.
    """
    r = cfg.robot
    if not r.enabled:
        return
    p = cfg.portal
    floor_z = p.ground_z
    # The usable floor is the LiDAR room proxy's extent in the portal frame (lab_room.measured, registration).
    # -Y is a wall right next to the track, so a waypoint there is a configuration error, not a tight fit.
    reg = cfg.lab_room.registration.origin_in_room
    rail_x = cfg.lab_room.measured.usable_rail_x
    require(bool(r.waypoints), 'robot.waypoints', 'at least one waypoint is required while robot.enabled')
    ids = [w.id for w in r.waypoints]
    require(len(set(ids)) == len(ids), 'robot.waypoints', f'duplicate waypoint id in {ids}')
    require(any(w.capture for w in r.waypoints), 'robot.waypoints', 'at least one waypoint must have capture: true')

    # PTZ payload (R4). A zoom the lens cannot reach would silently render a different field of view than
    # the one the waypoint was planned for, so the image would not show what the plan says it shows.
    if r.ptz.enabled:
        lo, hi = r.ptz.zoom_range
        for w in r.waypoints:
            require(lo <= w.ptz.zoom <= hi, f'robot.waypoints.{w.id}.ptz.zoom',
                    f'must lie in robot.ptz.zoom_range [{lo}, {hi}]')
            require(abs(w.ptz.tilt_deg) <= 90.0, f'robot.waypoints.{w.id}.ptz.tilt_deg',
                    'must lie within +/-90 degrees of the body horizontal')
        require(r.ptz.rgb.hfov_deg is not None, 'robot.ptz.rgb.hfov_deg',
                'the RGB camera needs a horizontal field of view')
        require(r.ptz.thermal.fov_deg is not None, 'robot.ptz.thermal.fov_deg',
                'the thermal camera needs a horizontal x vertical field of view')
        # The camera must be clear of the robot's own shell. A mount inside the trunk renders the inside
        # of it -- a flat pale image that reads as a blank wall, which is what the first R4 run produced
        # with a placeholder mount 0.19 m behind the trunk's front face. The test uses the measured
        # trunk, not body_size_xyz_m: that is a conservative clearance box (1.10 x 0.50 x 0.70) more
        # than four times the trunk's real volume, so it would reject mounts that are perfectly fine.
        t = r.trunk_bounds_m
        mx, my, mz = r.ptz.mount_xyz_m
        inside = (t.x[0] <= mx <= t.x[1]) and (t.y[0] <= my <= t.y[1]) and (t.z[0] <= mz <= t.z[1])
        require(not inside, 'robot.ptz.mount_xyz_m',
                f'({mx}, {my}, {mz}) lies inside the measured trunk (robot.trunk_bounds_m: '
                f'x {t.x}, y {t.y}, z {t.z}): the camera would render the inside of the robot shell')

    half_w = r.body_size_xyz_m[1] / 2
    corridor_y = p.cart.width_y / 2 + p.envelope.lateral_tolerance
    posts = p.portal.post_inner_y
    for name, pos, yaw in [('robot.dock', r.dock.position_xyz_m, r.dock.yaw_deg)] + \
                          [(f'robot.waypoints.{w.id}', w.position_xyz_m, w.yaw_deg) for w in r.waypoints]:
        x, y, z = pos
        require(abs(z - floor_z) < 1e-6, f'{name}.position_xyz_m',
                f'z must be the floor {floor_z} (portal.ground_z), got {z}')
        # Until 2026-12-18 a rule here forced every robot position outside the fusion corridor, because
        # standing inside it put the robot's returns into the fused cart cloud: the pipeline decided what
        # was cart by subtracting an empty-track background, and a robot that was not there during the
        # empty-track pass had nothing to subtract. That made a weakness in fusion into a constraint on
        # where the robot may stand. fusion/lidar/segmentation.py now identifies the cart as an object,
        # so a robot in the corridor is clustered separately and refused on its own merits (measured
        # 2026-12-18: injected quadruped returns left the fused cart at 0.755 m, against 3.291 m through
        # the old path). Robot placement is now governed by physical reach alone, which is the rule
        # below and `_validate_waypoint_standing_room`.
        # Beside the track the room is only open on +Y: -Y is a wall about 2 cm out
        # (wip/explore/room_bounds.py, 2026-12-17), and the user confirmed the same day that "below the
        # cart" in the sketch means the side away from the wall. Past the ends of the track bed that no
        # longer holds -- measured 2026-12-18 on the unified mesh, at x = -2.367 and -1.8 the floor runs
        # unbroken from y = -1.5 to +2.0 with nothing standing in the body band, which is what lets a
        # waypoint look along the length of the cart from its end.
        # Whether there is floor at all is a question about this spot, so the bed's own extent decides
        # it -- not the extent widened by the gait error, which is about leaving room to stand *beside*
        # the bed and belongs to `_validate_waypoint_standing_room`.
        bed_x0, bed_x1 = cfg.lab_room.measured.track_bed_x
        if bed_x0 <= x <= bed_x1:
            require(y > 0, f'{name}.position_xyz_m',
                    f'must be on +Y alongside the track bed (x {bed_x0} .. {bed_x1}, '
                    'lab_room.measured.track_bed_x): the measured room has no floor on -Y there')

    # Squeezing a ~0.5 m body with a ~0.6 m gait error between posts 1.716 m apart is a real risk, so a
    # route through the portal has to be chosen deliberately. The test is only meaningful for a route
    # that is actually a straight line between the commanded positions: with mission.route_planning the
    # robot follows a planned path around the obstacles, and where that path goes is decided by the
    # occupancy map at run time, not by the endpoints here. Measured 2026-12-18 for the configured
    # points: the planner routes around the END of the track bed at x = -1.9 and never approaches the
    # portal, which the straight-line test would have rejected. `sim/scene_builder/robot/physics_stage.py`
    # reports the planned route, so a path that does pass between the posts is visible in the run log.
    if not r.mission.route_planning:
        route = [r.dock.position_xyz_m] + [w.position_xyz_m for w in r.waypoints] + \
                ([r.dock.position_xyz_m] if r.mission.return_to_dock else [])
        crosses = any((a[0] > 0) != (b[0] > 0) for a, b in zip(route, route[1:]))
        inner = min(posts.left, -posts.right)
        require(r.allow_portal_transit or not crosses, 'robot.allow_portal_transit',
                f'the straight route crosses the portal plane (inner width {inner * 2:.3f} m, body '
                f'{r.body_size_xyz_m[1]} m, gait error ~0.6 m): set it deliberately, keep every waypoint '
                'on one side of x = 0, or enable robot.mission.route_planning')

    require(r.mission.refine_speed_mps <= r.mission.speed_mps, 'robot.mission.refine_speed_mps',
            'the refining approach must not be faster than the travel speed')
    require(r.mission.refine_within_m > r.mission.arrive_tolerance_m, 'robot.mission.refine_within_m',
            'must exceed arrive_tolerance_m, otherwise refining never starts')
    require(r.mission.mission_timeout_s > r.mission.arrive_timeout_s * len(r.waypoints),
            'robot.mission.mission_timeout_s', 'must exceed arrive_timeout_s times the number of waypoints')
    # The wall ceiling only exists to stop a stuck robot holding the session, so it must be no tighter
    # than the simulated budget: a live pass renders nine instruments and runs well below real time, so
    # a wall budget under the simulated one ends healthy missions mid-route (measured 2026-12-18).
    require(r.mission.mission_wall_timeout_s >= r.mission.mission_timeout_s,
            'robot.mission.mission_wall_timeout_s',
            'must be at least mission_timeout_s: the simulation runs slower than real time, so a '
            'tighter wall budget ends missions that are progressing normally')
    # The payload video samples whole timeline updates, so a rate above the timeline's own cannot be
    # delivered: it would silently record at updates_hz and the manifest would claim otherwise.
    require(r.ptz.video.rate_hz <= cfg.capture.timeline.updates_hz, 'robot.ptz.video.rate_hz',
            f'cannot exceed capture.timeline.updates_hz ({cfg.capture.timeline.updates_hz:g} Hz): the '
            'video samples whole timeline updates')
    # The bundled policy was trained at 500 Hz (physx_env.yaml dt = 0.002, measured 2026-12-17). 500 does not
    # divide the 60 Hz timeline, so the rate is necessarily approximate; keep it within 10 % of what the policy
    # expects, and record the deviation rather than let it drift silently.
    rate = cfg.capture.timeline.updates_hz * r.physics.substeps_per_update
    require(not r.physics.enabled or rate >= 200.0, 'robot.physics.substeps_per_update',
            f'{cfg.capture.timeline.updates_hz} Hz x {r.physics.substeps_per_update} = {rate} Hz is below the '
            '200 Hz an RL quadruped gait needs')
    require(not r.physics.enabled or abs(rate - POLICY_TRAINED_HZ) / POLICY_TRAINED_HZ <= 0.10,
            'robot.physics.substeps_per_update',
            f'{cfg.capture.timeline.updates_hz} Hz x {r.physics.substeps_per_update} = {rate} Hz deviates more '
            f'than 10 % from the {POLICY_TRAINED_HZ:.0f} Hz the bundled policy was trained at')
    ob_ids = [o.id for o in r.scenario.obstacles]
    require(len(set(ob_ids)) == len(ob_ids), 'robot.scenario.obstacles', f'duplicate obstacle id in {ob_ids}')
    for obstacle in r.scenario.obstacles:
        require(all(s > 0 for s in obstacle.size_xyz_m), f'robot.scenario.obstacles.{obstacle.id}.size_xyz_m',
                'every side must be positive')
    # Travel beyond the scanned rails has no measured floor under it.
    for w in r.waypoints:
        require(rail_x[0] - 1.5 <= w.position_xyz_m[0] - reg[0] <= rail_x[1] + 1.5,
                f'robot.waypoints.{w.id}.position_xyz_m', 'x lies far outside the scanned room')
    _validate_waypoint_standing_room(cfg)


def _validate_waypoint_standing_room(cfg: Config) -> None:
    """Standing room beside the track for each inspection waypoint.

    Until 2026-12-18 the robot's contact geometry was generated from the cleaned 3DGS, and most of this
    function checked the generator's parameters (voxel size against the LiDAR proxy, the flattened floor
    band, the crop around the route). The unified room mesh is authored in Blender and committed, so
    there are no parameters left to check; what survives is the rule the waypoints must still obey.

    The rule applies **alongside the track bed only**. It used to be a blanket `|y|` test, which silently
    assumed the bed runs the length of the room: it does not. Measured 2026-12-18 on the unified mesh, in
    0.3 m slices through the body band, the centreline carries geometry for x = -1.5 .. +1.5 and is bare
    floor outside it (lab_room.measured.track_bed_x). Beyond the ends the robot may stand on the
    centreline and look down the length of the cart -- a head-on inspection view the old rule refused.
    """
    r = cfg.robot
    if not (r.enabled and r.physics.enabled):
        return
    # Facing the cart, the body's extent toward the track is half its width swept by the yaw tolerance --
    # not half the diagonal, which would assume an arbitrary standing orientation.
    sweep = math.radians(r.mission.arrive_yaw_tolerance_deg)
    half_toward = 0.5 * (r.body_size_xyz_m[1] * math.cos(sweep) + r.body_size_xyz_m[0] * math.sin(sweep))
    clearance = half_toward + r.mission.arrive_tolerance_m
    corridor_y = cfg.portal.cart.width_y / 2 + cfg.portal.envelope.lateral_tolerance
    bed_x0, bed_x1 = cfg.lab_room.measured.track_bed_x
    # Whether the bed is beside this stance is a question about where the body stands, so the body's own
    # footprint decides it -- not the footprint widened by the gait error. The gait error is already
    # inside `clearance` below, where it belongs: it widens how much room the stance needs, not how far
    # away the bed counts as being. Measured 2026-12-18: wp_2 at x = -2.367 has the bed 0.87 m away and
    # nothing at all within its body footprint.
    half_len = 0.5 * r.body_size_xyz_m[0]
    for w in r.waypoints:
        x, y = w.position_xyz_m[0], w.position_xyz_m[1]
        if not (bed_x0 - half_len <= x <= bed_x1 + half_len):
            continue        # past the end of the bed: the centreline is floor, nothing to keep clear of
        require(abs(y) >= corridor_y + clearance, f'robot.waypoints.{w.id}.position_xyz_m',
                f'|y| must be at least {corridor_y + clearance:.3f} m (corridor {corridor_y:.3f} + body half-extent '
                f'{half_toward:.3f} + gait error {r.mission.arrive_tolerance_m}) for a waypoint beside the track '
                f'bed (x {bed_x0} .. {bed_x1}, lab_room.measured.track_bed_x): closer leaves no standing room')
