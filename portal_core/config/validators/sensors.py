"""Rules about the portal instruments: optics, acquisition rates, instance table and LiDAR returns.

These are the gantry's nine instruments. The robot's PTZ payload has its own optics and its own rates,
and they are checked in `validators.robot`, which reads `sensors.ptz`.
"""
from __future__ import annotations

import math
import re
from dataclasses import asdict, fields

from portal_core.config.errors import ConfigError, require
from portal_core.config.model import Config
from portal_core.config.schema.sensors import SUPPORTED_MOUNTS, SensorsConfig
from portal_core.config.validators.common import require_known_group_meshes, require_suffixes_precede_catch_all
from portal_core.sensors.image_stream import probe_event_updates
from portal_core.sensors.rgb import RGB_PROFILES, check_rgb_resolution, rgb_sensor_size_mm
from portal_core.sensors.thermal import thermal_intrinsics


def validate_rgb(cfg: Config) -> None:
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


def validate_lidar_hardware(cfg: Config) -> None:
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


def validate_instances(s: SensorsConfig) -> None:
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


def validate_thermal(cfg: Config) -> None:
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
    require_suffixes_precede_catch_all(rules, 'temperatures.static_parts')
    require_known_group_meshes(cfg, rules, 'temperatures.static_parts')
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


def validate_pass_timing(cfg: Config) -> None:
    """Render-latency measure mode inside warm-up, travel direction and step size of the pass."""
    s, c = cfg.sensors, cfg.capture
    rl = c.render_latency
    measure = rl.mode == 'measure'
    warmup_updates = int(math.floor(c.pass_.warmup_s * c.timeline.updates_hz + 1e-9))
    need = rl.step_update + rl.hold_updates + rl.max_latency_updates
    require(not measure or need < warmup_updates, 'capture.render_latency',
            f'step_update + hold_updates + max_latency_updates = {need} must stay below the {warmup_updates} warm-up updates')
    cams = {i.id for i in s.instances if i.type in ('rgb', 'thermal')}
    require(not measure or not cams or bool(set(rl.probe_cameras) & cams), 'capture.render_latency.probe_cameras',
            'none is a configured camera instrument (the probe copies the optics and pose of the first configured one)')
    require(not measure or c.pass_.cart_present, 'capture.render_latency.mode',
            'measure needs a cart pass (capture.pass.cart_present: true): the probe watches the cart move')
    require(c.pass_.x_start != c.pass_.x_end, 'capture.pass.x_end', 'must differ from x_start (travel direction = sign)')
    require(c.pass_.motion.step_m <= abs(c.pass_.x_end - c.pass_.x_start), 'capture.pass.motion.step_m', 'larger than the travel')
    # Longest multi-tick frame period of this run, over every sensor that renders at its own rate.
    periods = {}
    th = s.thermal
    if th.render_mode == 'rtx_multitick' and any(i.type == 'thermal' for i in s.instances):
        periods['sensors.thermal.fps'] = round(c.timeline.updates_hz / th.fps)
    if s.rgb.render_mode == 'rtx_multitick' and any(i.type == 'rgb' for i in s.instances):
        periods['sensors.rgb.profiles'] = round(c.timeline.updates_hz / s.rgb.profiles.live.fps)
    if measure and periods:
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


def validate_seal(cfg: Config) -> None:
    """The two `capture.seal` switches: one is meaningless without the other.

    `pause_camera_rendering` stops rendering the five gantry cameras *once the recording is sealed*, so
    with `enabled: false` there is no seal to hang it on and the runtime would simply never pause -- a
    configuration that reads as a performance setting and does nothing. Rejected here rather than
    ignored at runtime, because a silently inert switch is how a fast_smoke or A/B run ends up measuring
    the unpaused cost and reporting it as the paused one (capture.seal, [USER 2026-12-20]).
    """
    seal = cfg.capture.seal
    require(seal.enabled or not seal.pause_camera_rendering, 'capture.seal.pause_camera_rendering',
            'needs capture.seal.enabled: true -- it pauses the gantry cameras after the recording is '
            'sealed, so with sealing off it would never take effect. Set seal.enabled: true to pause '
            'the cameras on a seal, or pause_camera_rendering: false to keep all seven streams '
            'recording through a dispatch')


def validate_lidar_returns(cfg: Config) -> None:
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
    validate_hit_classes(cfg)
    if c.lidar.gs_returns == 'replace':
        require(cfg.scene.room_splat, 'capture.lidar.gs_returns', 'replacement requires scene.room_splat')
        # The rays that hit the 3DGS are re-cast against these roots; without the room mesh among them the
        # whole room would stop returning, so the replacement would silently drop most of the scan.
        require(cfg.scene.paths.room_unified in c.lidar.replace_static_roots, 'capture.lidar.replace_static_roots',
                f'must include scene.paths.room_unified ({cfg.scene.paths.room_unified}) when gs_returns is replace')


def validate_hit_classes(cfg: Config) -> None:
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
    require_suffixes_precede_catch_all([(c.scene_path, c.suffixes) for c in hc.prefixed], 'hit_classes.prefixed')
    require_known_group_meshes(cfg, [(c.scene_path, c.suffixes) for c in hc.prefixed], 'hit_classes.prefixed')
    labels = [hc.unmapped.label, *(c.label for c in hc.prefixed), hc.other.label]
    require(len(set(labels)) == len(labels), 'hit_classes', 'duplicate label')
    names = [v.name for v in hc.viewer_palette]
    require(len(set(names)) == len(names), 'hit_classes.viewer_palette', 'duplicate name')
    for key, cls in (('unmapped', hc.unmapped), ('other', hc.other), *((f'prefixed.{i}', c) for i, c in enumerate(hc.prefixed))):
        require(cls.viewer in names, f'hit_classes.{key}.viewer', f'{cls.viewer!r} is not in viewer_palette')
    # The viewer's background toggle hides class index 0.
    require(names[0] == hc.unmapped.viewer, 'hit_classes.viewer_palette', f'first entry must be {hc.unmapped.viewer!r}')
