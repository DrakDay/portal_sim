"""Load and validate portal configuration before starting simulation or replay.

Precedence: dataclass defaults, base YAML, config/env/<PORTAL_SIM_ENV>.yaml,
PORTAL_SIM_* runtime values, then CLI overrides. Environment names are the
uppercase runtime field paths joined by underscores, e.g.
PORTAL_SIM_GPU_DEVICE, PORTAL_SIM_RUNS_ROOT, PORTAL_SIM_LIVE_CONNECT_TIMEOUT_S.
An environment YAML is a partial mapping keyed by base file stem.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import types
from collections.abc import Mapping
from dataclasses import MISSING, dataclass, fields, is_dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Annotated, Literal, Union, get_args, get_origin, get_type_hints

import yaml

from .config_schema import (
    DEFAULT_RUNS_ROOT, ISAAC_PYTHON_SERVER_PORT, Bounds, CaptureConfig, CartModelConfig, CartValidationConfig,
    EvaluationConfig, FusionConfig, HitClassesConfig, SUPPORTED_MOUNTS, LabRoomConfig, MaterialName, PortalConfig, PresentationConfig,
    RuntimeConfig, SceneConfig, SensorsConfig, TemperaturesConfig, ViewerConfig,
)

ROOT = Path(__file__).resolve().parents[1]


class ConfigError(ValueError):
    """Invalid configuration with a dotted path to the offending value."""


def _require(ok: bool, path: str, message: str) -> None:
    if not ok:
        raise ConfigError(f'{path}: {message}')


def _key(name: str) -> str:
    return name.removesuffix('_')  # YAML 'pass' is a Python keyword


def _convert(value, annotation, path: str):
    origin, args = get_origin(annotation), get_args(annotation)
    if origin is Annotated:
        result = _convert(value, args[0], path)
        for rule in args[1:]:
            if isinstance(rule, Bounds):
                lower = result > rule.minimum if rule.strict_minimum else result >= rule.minimum
                op = '>' if rule.strict_minimum else '>='
                _require(lower and result <= rule.maximum, path, f'expected {op} {rule.minimum} and <= {rule.maximum}')
            elif rule == 'increasing':
                _require(result[0] < result[1], path, 'expected an increasing interval')
            elif rule == 'increasing_edges':
                _require(all(a < b for a, b in zip(result, result[1:])), path, 'expected increasing edges')
            elif rule == 'disjoint_intervals':
                _require(all(a[1] <= b[0] for a, b in zip(result, result[1:])), path,
                         'expected ordered, non-overlapping intervals')
            elif rule == 'profile':
                _require(len(result) >= 2 and all(a[0] < b[0] for a, b in zip(result, result[1:])),
                         path, 'expected at least two profile points with increasing x')
            elif rule == 'nonempty':
                _require(bool(result), path, 'expected at least one item')
            elif rule == 'identifier':
                _require(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', result) is not None, path, 'invalid USD identifier')
            elif rule == 'warp_device':
                _require(re.fullmatch(r'cpu|cuda(?::[0-9]+)?', result) is not None, path, 'expected cpu, cuda or cuda:<index>')
            elif rule == 'hex_color':
                _require(re.fullmatch(r'#[0-9a-fA-F]{6}', result) is not None, path, 'expected a #RRGGBB hex colour')
        return result
    if is_dataclass(annotation):
        _require(isinstance(value, dict), path, 'expected a mapping')
        members = {_key(f.name): f for f in fields(annotation)}
        hints = get_type_hints(annotation, include_extras=True)
        for name in value:
            _require(name in members, f'{path}.{name}', 'unknown key')
        result = {}
        for name, f in members.items():
            child = f'{path}.{name}'
            if name in value:
                result[f.name] = _convert(value[name], hints[f.name], child)
            elif f.default is MISSING:
                raise ConfigError(f'{child}: missing')
        return annotation(**result)
    if origin in (types.UnionType, Union):
        if type(None) in args and value is None:
            return None
        choices = tuple(arg for arg in args if arg is not type(None))
        if len(choices) == 1:
            return _convert(value, choices[0], path)
        # The schema's other union is a scalar height or a left/right mapping.
        return _convert(value, choices[1] if isinstance(value, dict) else choices[0], path)
    if origin is Literal:
        _require(any(type(value) is type(v) and value == v for v in args), path, f'expected one of {args}')
        return value
    if origin is tuple:
        _require(isinstance(value, (list, tuple)), path, 'expected a sequence')
        if args[-1] is not Ellipsis:
            _require(len(value) == len(args), path, f'expected {len(args)} items')
        item_types = [args[0]] * len(value) if args[-1] is Ellipsis else args
        return tuple(_convert(v, t, f'{path}.{i}') for i, (v, t) in enumerate(zip(value, item_types)))
    if origin is dict:
        _require(isinstance(value, dict), path, 'expected a mapping')
        return MappingProxyType({_convert(k, args[0], f'{path}.{k}'): _convert(v, args[1], f'{path}.{k}')
                                 for k, v in value.items()})
    if annotation is float:
        _require(type(value) in (int, float), path, 'expected a finite number')
        try:
            number = float(value)
        except OverflowError as exc:
            raise ConfigError(f'{path}: expected a finite number') from exc
        _require(math.isfinite(number), path, 'expected a finite number')
        return number
    _require(type(value) is annotation, path, f'expected {annotation.__name__}')
    if annotation is str:
        _require(bool(value.strip()) and '\0' not in value, path, 'expected a nonempty string without NUL')
    return value


def _plain(value):
    if is_dataclass(value):
        return {_key(f.name): _plain(getattr(value, f.name)) for f in fields(value)}
    if isinstance(value, Mapping):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, tuple):
        return [_plain(v) for v in value]
    return value


def read_json(path: Path):
    """Read repository metadata as UTF-8, with its filename on failure."""
    try:
        return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError) as exc:
        raise ConfigError(f'{path}: {exc}') from exc


def display_path(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix() if path.is_relative_to(root) else path.as_posix()


def relative_asset_path(path: Path, parent: Path) -> str:
    try:
        return './' + Path(os.path.relpath(path, parent)).as_posix()
    except ValueError:  # Windows asset and stage can be on different drives.
        return path.as_posix()


def load_scene_calibration(root: Path = ROOT) -> dict:
    path = root / 'config' / 'scene_calibration.json'
    data = read_json(path)
    # The instrument set comes from sensors.instances; check_scene_calibration compares names after the build.
    _require(isinstance(data, dict) and isinstance(data.get('sensors'), dict) and bool(data['sensors']),
             str(path), 'expected a non-empty sensors mapping')
    for name, sensor in data['sensors'].items():
        key = f'{path}.sensors.{name}'
        _require(isinstance(sensor, dict) and set(sensor) == {'frame_id', 'origin', 'rpy_deg'}, key,
                 'expected frame_id, origin and rpy_deg')
        _convert(sensor['frame_id'], str, f'{key}.frame_id')
        for field in ('origin', 'rpy_deg'):
            _convert(sensor[field], tuple[float, float, float], f'{key}.{field}')
    return data['sensors']


def check_scene_calibration(sensors: dict, baseline: dict) -> None:
    _require(sensors.keys() == baseline.keys(), 'scene.sensors', 'sensor names differ from the calibration baseline')
    for name, expected in baseline.items():
        for key, value in expected.items():
            _require(sensors[name][key] == value, f'scene.sensors.{name}.{key}', 'differs from the calibration baseline')


def _yaml(path: Path) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise ConfigError(f'{path}: {exc}') from exc
    _require(isinstance(data, dict), str(path), 'expected a mapping')
    return data


def _merge(base: dict, overlay: dict) -> dict:
    result = base.copy()
    for key, value in overlay.items():
        original = result.get(key)
        result[key] = _merge(original, value) if isinstance(original, dict) and isinstance(value, dict) else value
    return result


_ENV_TRUE, _ENV_FALSE = frozenset({'1', 'true', 'yes', 'on'}), frozenset({'0', 'false', 'no', 'off'})


def _env_scalar_type(annotation):
    """Scalar type an environment string converts to: Annotated and Optional are unwrapped (str | None -> str)."""
    while True:
        origin, args = get_origin(annotation), get_args(annotation)
        if origin is Annotated:
            annotation = args[0]
        elif origin in (types.UnionType, Union):
            choices = [a for a in args if a is not type(None)]
            if len(choices) != 1:
                raise TypeError(f'no environment conversion for {annotation}')
            annotation = choices[0]
        else:
            return annotation


def _env_value(raw: str, annotation):
    target = _env_scalar_type(annotation)
    if target is bool:                     # bool('0') is True: parse the usual spellings strictly
        low = raw.strip().lower()
        if low in _ENV_TRUE:
            return True
        if low in _ENV_FALSE:
            return False
        raise ValueError(raw)
    return target(raw)


def _env_runtime(environ: Mapping[str, str]) -> dict:
    def collect(defaults, prefix: str, path: str) -> dict:
        result = {}
        hints = get_type_hints(type(defaults), include_extras=True)
        for f in fields(defaults):
            name = f.name
            v = getattr(defaults, name)
            env_name = f'{prefix}{name.upper()}'
            if is_dataclass(v):
                overrides = collect(v, env_name + '_', f'{path}.{name}')
                if overrides:
                    result[name] = overrides
            elif env_name in environ:
                try:
                    result[name] = _env_value(environ[env_name], hints[name])
                except ValueError as exc:
                    raise ConfigError(f'{path}.{name}: invalid {env_name} value') from exc
        return result

    # Other tools can own PORTAL_SIM_* variables such as PORTAL_SIM_BASELINE.
    return collect(RuntimeConfig(), 'PORTAL_SIM_', 'runtime')


def _under(path: Path, parent: Path) -> bool:
    return path.is_relative_to(parent)


def _overlap(a: Path, b: Path) -> bool:
    return _under(a, b) or _under(b, a)


def _path(root: Path, value: str | Path, key: str) -> Path:
    try:
        p = Path(value)
        _require(not p.anchor or p.is_absolute(), key, 'expected an absolute or repository-relative path')
        return (root / p).resolve()
    except (OSError, ValueError, RuntimeError) as exc:
        if isinstance(exc, ConfigError):
            raise
        raise ConfigError(f'{key}: invalid path ({exc})') from exc


@dataclass(frozen=True)
class ResourceRoots:
    repo: Path
    runs: Path
    output: Path
    lab_assets: Path
    source_scan: Path

    @classmethod
    def from_runtime(cls, root: Path, runtime: RuntimeConfig) -> ResourceRoots:
        def resolve(key: str, value: str) -> Path:
            p = _path(root, value, f'runtime.{key}')
            _require(not p.exists() or p.is_dir(), f'runtime.{key}', 'expected a directory')
            _require(p != Path(p.anchor), f'runtime.{key}', 'must not be a filesystem root')
            return p

        res = cls(root, runs=resolve('runs_root', runtime.runs_root), output=resolve('output_root', runtime.output_root),
                  lab_assets=resolve('lab_assets_root', runtime.lab_assets_root),
                  source_scan=resolve('source_scan_root', runtime.source_scan_root))
        if not res.local_runs:
            _require(not _overlap(res.runs, res.output), 'runtime.output_root', 'overlaps the read-only runs root')
            _require(not _overlap(res.runs, res.lab_assets), 'runtime.lab_assets_root', 'overlaps the read-only runs root')
        for role in ('output', 'lab_assets'):
            _require(not _overlap(res.source_scan, getattr(res, role)), f'runtime.{role}_root', 'overlaps the read-only source scan root')
        return res

    @property
    def local_runs(self) -> bool:
        # Keep the original default layout only for this checkout's own runs folder.
        return self.runs == self.output == self.repo / DEFAULT_RUNS_ROOT

    def run_input(self, value: str | Path) -> Path:
        p = Path(value)
        if not p.anchor and p.parts[:1] == (DEFAULT_RUNS_ROOT,):
            relative = Path(*p.parts[1:])
        elif not p.anchor and len(p.parts) == 1:
            relative = p
        else:
            return _path(self.repo, p, 'run input')
        run = _path(self.runs, relative, 'runtime.runs_root')
        recorded = self.output / relative
        return recorded if not run.exists() and (recorded / 'manifest.json').is_file() else run

    def writable(self, value: str | Path, *, base: Path | None = None) -> Path:
        p = _path(base or self.repo, value, 'output path')
        _require(not _overlap(p, self.source_scan), str(p), 'overlaps the read-only source scan root')
        if not self.local_runs:
            _require(not _overlap(p, self.runs), str(p), 'overlaps the read-only runs root')
        return p

    def result_dir(self, pass_id: str, name: str = '') -> Path:
        _require(re.fullmatch(r'[A-Za-z0-9_-]+', pass_id) is not None, 'manifest.pass_id', 'invalid directory name')
        p = self.writable(self.output / pass_id / name)
        _require(_under(p, self.output / pass_id), str(p), 'escapes the pass output directory')
        return p

    def project_output(self, value: str | Path) -> Path:
        # Scene diagnostics historically live in repo-relative preview/ or reports/.
        base = self.repo if self.output == self.repo / DEFAULT_RUNS_ROOT else self.output
        return self.writable(value, base=base)

    def lab_path(self, value: str, key: str) -> Path:
        return self._asset_path(value, self.lab_assets, Path(RuntimeConfig.lab_assets_root).parts, key, write=True)

    def source_path(self, value: str, key: str) -> Path:
        return self._asset_path(value, self.source_scan, Path(RuntimeConfig.source_scan_root).parts, key)

    def _asset_path(self, value: str, base: Path, prefix: tuple[str, ...], key: str, *, write: bool = False) -> Path:
        p = Path(value)
        if p.parts[:len(prefix)] == prefix:
            p = Path(*p.parts[len(prefix):])
        p = _path(base, p, key)
        _require(_under(p, base), key, f'must resolve inside {base}')
        return self.writable(p) if write else p


@dataclass(frozen=True)
class Config:
    portal: PortalConfig
    scene: SceneConfig
    sensors: SensorsConfig
    capture: CaptureConfig
    fusion: FusionConfig
    evaluation: EvaluationConfig
    hit_classes: HitClassesConfig
    cart_model: CartModelConfig
    lab_room: LabRoomConfig
    presentation: PresentationConfig
    cart_validation: CartValidationConfig
    viewer: ViewerConfig
    temperatures: TemperaturesConfig
    runtime: RuntimeConfig
    resources: ResourceRoots
    files: Mapping[str, Path]

    def as_dict(self, *, resolve_paths: bool = True) -> dict:
        """Resolved, JSON-ready config for existing mapping consumers and manifests.

        resolve_paths=False keeps asset paths as written in YAML. Cache signatures of derived assets use that form,
        so they do not depend on where PORTAL_SIM_LAB_ASSETS_ROOT / PORTAL_SIM_SOURCE_SCAN_ROOT point.
        """
        cfg = {name: _plain(getattr(self, name)) for name in _sections()}
        cfg['cart_model']['wheel']['center_y'] = self.portal.rail.gauge / 2
        # Compatibility view for consumers outside the scene layer that still read portal.scene (evaluation/m1_lidar.py);
        # remove with their P3 migration. config/portal.yaml itself has no scene key.
        cfg['portal']['scene'] = cfg['scene']
        if not resolve_paths:
            return cfg
        for name in ('runs', 'output', 'lab_assets', 'source_scan'):
            cfg['runtime'][f'{name}_root'] = display_path(getattr(self.resources, name), self.resources.repo)
        lab = cfg['lab_room']
        lab['source']['dir'] = display_path(self.resources.source_path(lab['source']['dir'], 'lab_room.source.dir'),
                                            self.resources.repo)
        for name in ('cart_display', 'hollow_cart', 'background_cleanup', 'lidar_room_proxy'):
            if lab[name] is not None:
                lab[name]['output'] = display_path(self.resources.lab_path(lab[name]['output'], f'lab_room.{name}.output'),
                                                   self.resources.repo)
        return cfg

    def hashes(self, *sections: str, length: int | None = None) -> dict[str, str]:
        names = (*sections, 'environment') if sections and 'environment' in self.files else sections or tuple(self.files)
        return {k: hashlib.sha256(self.files[k].read_bytes()).hexdigest()[:length] for k in names}


def _sections() -> dict:
    return {k: v for k, v in get_type_hints(Config).items() if k not in ('resources', 'files')}


def _validate(cfg: Config) -> None:
    p, s, c, lab = cfg.portal, cfg.sensors, cfg.capture, cfg.lab_room
    from portal_core.camera import RGB_PROFILES, check_rgb_resolution, rgb_sensor_size_mm
    sensor = s.rgb.sensor
    _require(sensor.max_fps <= c.timeline.updates_hz, 'sensors.rgb.sensor.max_fps',
             'must not exceed capture.timeline.updates_hz')
    active = rgb_sensor_size_mm(dict(resolution=sensor.resolution, pixel_size_um=sensor.pixel_size_um))
    for k, (nominal, derived) in enumerate(zip(sensor.size_mm, active)):
        _require(abs(nominal - derived) <= 0.01 * nominal, f'sensors.rgb.sensor.size_mm.{k}',
                 f'{nominal} mm differs > 1 % from resolution x pixel_size_um = {derived:.3f} mm')
    diagonal = math.hypot(*active)
    for key, lens in (('sensors.rgb.lens', s.rgb.lens), ('sensors.rgb.side_mount.lens', s.rgb.side_mount.lens)):
        _require(lens.min_image_circle_mm >= diagonal, f'{key}.min_image_circle_mm',
                 f'must cover the sensor diagonal {diagonal:.2f} mm (vignetting)')
    rgb_ids = {i.id for i in s.instances if i.type == 'rgb'}
    for cam_id in s.rgb.camera_overrides:
        _require(cam_id in rgb_ids, f'sensors.rgb.camera_overrides.{cam_id}', f'not an rgb instrument {sorted(rgb_ids)}')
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
            _require(fps <= sensor.max_fps, f'{key}.fps', f'must not exceed sensors.rgb.sensor.max_fps ({sensor.max_fps})')
            _require(s.rgb.exposure_s <= 1.0 / fps, 'sensors.rgb.exposure_s', f'must not exceed the {key} frame period')
    lidar = s.lidar
    variant = re.fullmatch(r'OS0_REV\d+_(\d+)ch(\d+)hz(\d+)res', lidar.sim_variant)
    _require(variant is not None, 'sensors.lidar.sim_variant', 'expected an OS0 revision/channel/rate/resolution profile')
    native, hz, columns = map(int, variant.groups())
    _require(hz == lidar.rotation_hz, 'sensors.lidar.rotation_hz', 'does not match sensors.lidar.sim_variant')
    _require(columns == lidar.horizontal_resolution, 'sensors.lidar.horizontal_resolution', 'does not match sensors.lidar.sim_variant')
    _require(native > 0 and native <= 65536 and native % lidar.channels == 0, 'sensors.lidar.channels',
             'must divide the native channel count in sensors.lidar.sim_variant')
    for field in ('range_precision_m', 'range_accuracy_m'):
        _require(lidar.hardware_revision in getattr(lidar, field), f'sensors.lidar.{field}.{lidar.hardware_revision}', 'missing')
    noise = lidar.range_noise
    if noise is not None:
        _require(noise.knee_m < noise.far_m, 'sensors.lidar.range_noise.far_m', 'must exceed knee_m')
        _require(noise.sigma_near_m <= noise.sigma_far_m, 'sensors.lidar.range_noise.sigma_far_m', 'must be at least sigma_near_m')

    _validate_instances(s)
    lidar_sides = {i.side for i in s.instances if i.type == 'lidar'}
    _require(bool(c.lidar.sides) and len(set(c.lidar.sides)) == len(c.lidar.sides)
             and set(c.lidar.sides) <= lidar_sides, 'capture.lidar.sides', 'expected unique configured LiDAR sides')
    _validate_scene_paths(cfg)
    _validate_thermal(cfg)
    rl = c.render_latency
    warmup_updates = int(math.floor(c.pass_.warmup_s * c.timeline.updates_hz + 1e-9))
    need = rl.step_update + rl.hold_updates + rl.max_latency_updates
    _require(not rl.enabled or need < warmup_updates, 'capture.render_latency',
             f'step_update + hold_updates + max_latency_updates = {need} must stay below the {warmup_updates} warm-up updates')
    cams = {i.id for i in s.instances if i.type in ('rgb', 'thermal')}
    _require(not rl.enabled or not cams or bool(set(rl.probe_cameras) & cams), 'capture.render_latency.probe_cameras',
             'none is a configured camera instrument (the probe copies the optics and pose of the first configured one)')
    _require(c.pass_.x_start != c.pass_.x_end, 'capture.pass.x_end', 'must differ from x_start (travel direction = sign)')
    _require(c.pass_.motion.step_m <= abs(c.pass_.x_end - c.pass_.x_start), 'capture.pass.motion.step_m', 'larger than the travel')
    th = s.thermal
    if rl.enabled and th.render_mode == 'rtx_multitick' and any(i.type == 'thermal' for i in s.instances):
        period = round(c.timeline.updates_hz / th.fps)
        _require(period <= 2 and (period == 1 or rl.hold_updates % period), 'capture.render_latency.hold_updates',
                 f'thermal frames every {period} updates: the two probe changes must fall on different update phases '
                 '(odd hold_updates; periods above 2 need more probe changes)')
    array = s.acoustic.array_geometry
    _require(s.acoustic.channels == array.rows * array.cols, 'sensors.acoustic.channels', 'must equal rows × cols')
    live, gw = cfg.runtime.live, cfg.runtime.gateway
    for key, port in (('runtime.live.port', live.port), ('runtime.live.control_port', live.control_port),
                      ('runtime.gateway.port', gw.port)):
        _require(port != ISAAC_PYTHON_SERVER_PORT, key, 'reserved for Isaac python_server')
    _require(len({live.port, live.control_port, gw.port}) == 3, 'runtime.live.control_port',
             'live, control and gateway ports must differ')
    _require(lab.measured.gauge_center_to_center == p.rail.gauge, 'lab_room.measured.gauge_center_to_center',
             'does not match portal.rail.gauge used to derive cart_model.wheel.center_y')
    _require(p.portal.post_inner_y.right < -p.rail.gauge / 2 < p.rail.gauge / 2 < p.portal.post_inner_y.left,
             'portal.portal.post_inner_y', 'posts must enclose the track')
    profile = p.rail.profile
    if profile is not None:
        _require(profile.head_thickness + profile.foot_thickness < p.rail.height, 'portal.rail.profile', 'head and foot exceed rail height')
    _require(cfg.fusion.lidar_online.corridor_z_floor_m < p.cart.height + p.envelope.vertical_tolerance,
             'fusion.lidar_online.corridor_z_floor_m', 'must be below the top of the corridor')
    _require(cfg.presentation.default_preset in cfg.presentation.presets, 'presentation.default_preset', 'unknown preset')
    vb = cfg.viewer.browser
    _require(vb.min_points_per_scan <= vb.max_points_per_scan <= vb.max_points_per_scan_cap,
             'viewer.browser.max_points_per_scan',
             f'must lie in [{vb.min_points_per_scan}, {vb.max_points_per_scan_cap}]')
    _require(vb.points_per_scan_step <= vb.max_points_per_scan_cap,
             'viewer.browser.points_per_scan_step',
             f'must not exceed max_points_per_scan_cap ({vb.max_points_per_scan_cap})')
    from portal_core.profile_live import SEGMENT_KEYS, STACK_KEYS
    _require(set(cfg.viewer.profile_panel.stack_colors) == set(STACK_KEYS), 'viewer.profile_panel.stack_colors',
             f'expected exactly the update parts {list(STACK_KEYS)}')
    _require(set(cfg.viewer.profile_panel.segment_colors) == set(SEGMENT_KEYS), 'viewer.profile_panel.segment_colors',
             f'expected exactly the delay segments {list(SEGMENT_KEYS)}')
    _require(bool(cfg.cart_validation.views), 'cart_validation.views', 'expected at least one view')
    for key, views in (('presentation.presets', cfg.presentation.presets), ('cart_validation.views', cfg.cart_validation.views)):
        for name, view in views.items():
            _require(view.eye != view.target, f'{key}.{name}.target', 'must differ from eye')
    rec = cfg.cart_model.reconstruction
    _require(rec.tread_profile_segment < len(rec.wheel_profile) - 1, 'cart_model.reconstruction.tread_profile_segment',
             'outside the wheel profile')
    for name in get_args(MaterialName):
        _require(name in rec.appearance.materials, f'cart_model.reconstruction.appearance.materials.{name}', 'missing')
    for edit_name in ('hollow_cart', 'background_cleanup'):
        edit = getattr(lab, edit_name)
        groups = {'boxes': edit.boxes}
        if edit_name == 'background_cleanup':
            groups['restored_for_display'] = edit.restored_for_display
        for name, boxes in groups.items():
            base = f'lab_room.{edit_name}.{name}'
            _require(len({b.name for b in boxes}) == len(boxes), base, 'duplicate box name')
            for i, box in enumerate(boxes):
                _require(all(a < b for a, b in zip(box.min, box.max)), f'{base}.{i}.max', 'must exceed min on each axis')
                if box.only_color is not None:
                    _require(box.only_color in edit.colors, f'{base}.{i}.only_color', 'unknown colour filter')
    if lab.lidar_room_proxy is not None:
        _require(set(lab.lidar_room_proxy.exclude_boxes) <= {b.name for b in lab.background_cleanup.restored_for_display},
                 'lab_room.lidar_room_proxy.exclude_boxes', 'unknown restored box')

    steps = c.lidar.return_processing
    _require(len(set(steps)) == len(steps), 'capture.lidar.return_processing', 'duplicate step')
    # capture.lidar.gs_returns (replace / keep) is applied by this step and recorded in capture_diagnostics.gs_returns.
    for step, key in (('gs_returns', 'gs_returns'), ('lidar_bodies', 'lidar_bodies')):
        # The step applies capture.lidar.<key> and records manifest capture_diagnostics.<step>.
        _require(step in steps, 'capture.lidar.return_processing', f'must include {step} (applies capture.lidar.{key}; manifest diagnostics need it)')
    # Bodies occlude the re-cast 3DGS returns, and must be compared with the noise-free truth ranges: noise comes last.
    canonical = ('gs_returns', 'lidar_bodies', 'range_noise')
    present = [s for s in canonical if s in steps]
    _require([s for s in steps if s in canonical] == present, 'capture.lidar.return_processing',
             f'steps must keep the order {" -> ".join(present)} (lidar_bodies after gs_returns and before range_noise)')
    _require(len(set(c.lidar.other_sensor_bodies)) == len(c.lidar.other_sensor_bodies), 'capture.lidar.other_sensor_bodies', 'duplicate type')
    _validate_hit_classes(cfg)
    if c.lidar.gs_returns == 'replace':
        _require(cfg.scene.room_splat and lab.lidar_room_proxy is not None, 'capture.lidar.gs_returns',
                 'replacement requires scene.room_splat and lab_room.lidar_room_proxy')

    source = cfg.resources.source_path(lab.source.dir, 'lab_room.source.dir')
    for name in ('scene', 'gaussians', 'cameras', 'collision_proxy'):
        path = _path(source, getattr(lab.source, name), f'lab_room.source.{name}')
        _require(_under(path, source), f'lab_room.source.{name}', 'must be inside the source scan directory')
    for name in ('cart_display', 'hollow_cart', 'background_cleanup', 'lidar_room_proxy'):
        asset = getattr(lab, name)
        if asset is not None:
            cfg.resources.lab_path(asset.output, f'lab_room.{name}.output')


def _validate_hit_classes(cfg: Config) -> None:
    hc = cfg.hit_classes
    scene_keys = {f.name for f in fields(cfg.scene.paths)}
    for i, cls in enumerate(hc.prefixed):
        _require(cls.scene_path in scene_keys, f'hit_classes.prefixed.{i}.scene_path',
                 f'unknown scene path {cls.scene_path!r} (expected one of {sorted(scene_keys)})')
        _require(cls.scene_path in hc.legacy_scene_paths, 'hit_classes.legacy_scene_paths', f'missing {cls.scene_path!r}')
    for i, cls in enumerate(hc.prefixed):
        _require(cls.sensor_child is None or cls.sensor_type is not None, f'hit_classes.prefixed.{i}.sensor_child',
                 'needs sensor_type')
    _require(any(c.scene_path == 'cart' and c.sensor_type is None for c in hc.prefixed), 'hit_classes.prefixed',
             "needs a class with scene_path 'cart' (evaluation cart metrics, viewer cart cloud)")
    for key, path in hc.legacy_scene_paths.items():
        _require(key in scene_keys, f'hit_classes.legacy_scene_paths.{key}', f'unknown scene path (expected one of {sorted(scene_keys)})')
        _require(_PRIM_PATH.fullmatch(path) is not None, f'hit_classes.legacy_scene_paths.{key}', f'invalid USD prim path {path!r}')
    labels = [hc.unmapped.label, *(c.label for c in hc.prefixed), hc.other.label]
    _require(len(set(labels)) == len(labels), 'hit_classes', 'duplicate label')
    names = [v.name for v in hc.viewer_palette]
    _require(len(set(names)) == len(names), 'hit_classes.viewer_palette', 'duplicate name')
    for key, cls in (('unmapped', hc.unmapped), ('other', hc.other), *((f'prefixed.{i}', c) for i, c in enumerate(hc.prefixed))):
        _require(cls.viewer in names, f'hit_classes.{key}.viewer', f'{cls.viewer!r} is not in viewer_palette')
    # The viewer's background toggle hides class index 0.
    _require(names[0] == hc.unmapped.viewer, 'hit_classes.viewer_palette', f'first entry must be {hc.unmapped.viewer!r}')


_PRIM_PATH = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def _under_prim(path: str, parent: str) -> bool:
    return path.startswith(parent + '/')


def _validate_instances(s: SensorsConfig) -> None:
    ids = [i.id for i in s.instances]
    _require(len(set(ids)) == len(ids), 'sensors.instances', 'duplicate instrument id')
    for k, inst in enumerate(s.instances):
        key = f'sensors.instances.{k}'
        _require(inst.frame == f'{s.frames.prefix}/{inst.id}', f'{key}.frame', f'expected {s.frames.prefix}/{inst.id}')
        supported = sorted(t for t in SUPPORTED_MOUNTS[inst.mount])
        _require(inst.type in SUPPORTED_MOUNTS[inst.mount], f'{key}.mount',
                 f'{inst.mount} cannot place type {inst.type!r} (supported: {supported})')
        if inst.mount == 'post_inner_face':
            _require(inst.side is not None, f'{key}.side', 'required for post_inner_face')
        else:
            _require(inst.side is None, f'{key}.side', f'not used by mount {inst.mount}')
    # Same type, mount and side read the same parameter block, i.e. the same pose and housing.
    seen = {}
    for k, inst in enumerate(s.instances):
        pose = (inst.type, inst.mount, inst.side)
        _require(pose not in seen, f'sensors.instances.{k}', f'same type, mount and side as sensors.instances.{seen.get(pose)}')
        seen[pose] = k


def _validate_thermal(cfg: Config) -> None:
    """M3: thermal optics vs spec FOV, preview, temperature rules, injected defects and nominal parts."""
    from dataclasses import asdict
    from portal_core.thermal import thermal_intrinsics
    th = cfg.sensors.thermal
    intr = thermal_intrinsics(th.resolution, th.fov_deg, asdict(th.distortion), cfg.sensors.camera_defaults.horizontal_aperture_mm)
    _require(abs(intr['vfov_deg'] - th.fov_deg[1]) <= 0.5, 'sensors.thermal.distortion',
             f"implies a vertical FOV of {intr['vfov_deg']:.2f} deg, spec fov_deg[1] is {th.fov_deg[1]} (tolerance 0.5)")
    xe, ye = (math.tan(math.radians(a) / 2) for a in th.fov_deg)
    d = th.distortion
    r2 = xe * xe + ye * ye                                  # image corner: the radial map must still be increasing
    _require(1 + r2 * (3 * d.k1 + r2 * (5 * d.k2 + 7 * d.k3 * r2)) > 0, 'sensors.thermal.distortion',
             'radial distortion folds over before the image corner')
    w, h = th.resolution
    gw, gh = th.preview.grid
    _require(w % gw == 0 and h % gh == 0, 'sensors.thermal.preview.grid', f'must divide the resolution {w}x{h}')
    _require(th.preview.rate_hz <= th.fps, 'sensors.thermal.preview.rate_hz', 'must not exceed sensors.thermal.fps')
    _require(th.preview.palette in th.palettes, 'sensors.thermal.preview.palette', 'must be a key of sensors.thermal.palettes')
    for name, stops in th.palettes.items():
        ts = [s[0] for s in stops]
        _require(len(ts) >= 2 and ts[0] == 0.0 and ts[-1] == 1.0 and all(a < b for a, b in zip(ts, ts[1:])),
                 f'sensors.thermal.palettes.{name}', 'stops need t from 0 to 1, strictly increasing')
    _require(th.fps <= cfg.capture.timeline.updates_hz, 'sensors.thermal.fps', 'must not exceed capture.timeline.updates_hz')
    tp = cfg.temperatures
    _require('*' in tp.cart_parts[-1].match, f'temperatures.cart_parts.{len(tp.cart_parts) - 1}.match',
             "the last rule must match every cart prim ('*')")
    names = [r.name for r in tp.cart_parts] + [r.name for r in tp.static_parts] + ['background']
    _require(len(set(names)) == len(names), 'temperatures', 'part rule names must be unique')
    paths = asdict(cfg.scene.paths)
    for k, r in enumerate(tp.static_parts):
        _require(r.scene_path in paths, f'temperatures.static_parts.{k}.scene_path', f'not a scene.paths key {sorted(paths)}')
    for name in tp.batch.types:
        _require(name in tp.faults, 'temperatures.batch.types', f'{name} has no temperatures.faults entry')
    n_axles = len(cfg.cart_model.axle.x)
    for k, axle in enumerate(tp.batch.axles):
        _require(axle <= n_axles, f'temperatures.batch.axles.{k}', f'the cart has {n_axles} axles')
    for k, dfx in enumerate(cfg.capture.pass_.defects):
        key = f'capture.pass.defects.{k}'
        _require(dfx.type in tp.faults, f'{key}.type', 'no temperatures.faults entry')
        lo, hi = tp.faults[dfx.type].delta_c
        _require(lo <= dfx.delta_c <= hi, f'{key}.delta_c', f'outside temperatures.faults.{dfx.type}.delta_c [{lo}, {hi}]')
        _require(dfx.axle <= n_axles, f'{key}.axle', f'the cart has {n_axles} axles')
    parts = [q.name for q in cfg.fusion.thermal.nominal_parts]
    _require(len(set(parts)) == len(parts), 'fusion.thermal.nominal_parts', 'names must be unique')


def _validate_scene_paths(cfg: Config) -> None:
    paths = cfg.scene.paths
    for name in fields(paths):
        value = getattr(paths, name.name)
        _require(_PRIM_PATH.fullmatch(value) is not None, f'scene.paths.{name.name}', f'invalid USD prim path {value!r}')
    _require(paths.world.count('/') == 1, 'scene.paths.world', 'expected a single root prim')
    for name in fields(paths):
        if name.name != 'world':
            _require(_under_prim(getattr(paths, name.name), paths.world), f'scene.paths.{name.name}', f'must be under {paths.world}')
    for child, parent in (('portal_frame', 'portal'), ('sensors', 'portal')):
        _require(_under_prim(getattr(paths, child), getattr(paths, parent)), f'scene.paths.{child}', f'must be under scene.paths.{parent}')
    # The cart Xform holds exactly one child, the component (sim/scene/checks.py check_single_mesh_cart).
    _require(paths.cart_component.rsplit('/', 1)[0] == paths.cart, 'scene.paths.cart_component',
             f'must be a direct child of scene.paths.cart ({paths.cart}/<name>)')
    for key, values in (('scene.camera_hidden_paths', cfg.scene.camera_hidden_paths),
                        ('scene.shadow_excluded_paths', cfg.scene.shadow_excluded_paths),
                        ('capture.lidar.replace_static_roots', cfg.capture.lidar.replace_static_roots),
                        ('presentation.camera_path', (cfg.presentation.camera_path,))):
        for path in values:
            _require(_PRIM_PATH.fullmatch(path) is not None, key, f'invalid USD prim path {path!r}')
            _require(_under_prim(path, paths.world), key, f'{path!r} must be under {paths.world}')
    missing = {i.type for i in cfg.sensors.instances} - set(cfg.scene.display_colors.sensor)
    _require(not missing, 'scene.display_colors.sensor', f'missing colours for {sorted(missing)}')


def load_config(root: Path = ROOT, *, environ: Mapping[str, str] | None = None, overrides: dict | None = None) -> Config:
    """Parse the project as a unit so cross-file settings fail before any runtime is started."""
    root = Path(root).resolve()
    environ = os.environ if environ is None else environ
    paths = {name: root / 'config' / f'{name}.yaml' for name in _sections()}
    raw = {name: _yaml(path) for name, path in paths.items()}
    if (name := environ.get('PORTAL_SIM_ENV')) is not None:
        _require(re.fullmatch(r'[A-Za-z0-9_-]+', name) is not None, 'PORTAL_SIM_ENV', 'invalid environment name')
        paths['environment'] = root / 'config' / 'env' / f'{name}.yaml'
        raw = _merge(raw, _yaml(paths['environment']))
    raw['runtime'] = _merge(raw['runtime'], _env_runtime(environ)) if isinstance(raw['runtime'], dict) else raw['runtime']
    if overrides is not None:
        raw = _merge(raw, overrides)
    for name in raw:
        _require(name in _sections(), str(name), 'unknown config section')
    sections = {}
    for name, annotation in _sections().items():
        try:
            sections[name] = _convert(raw[name], annotation, name)
        except ConfigError as exc:
            exc.add_note(f'Base configuration: {paths[name]}')
            if 'environment' in paths:
                exc.add_note(f'Environment overlay: {paths["environment"]}')
            raise
    cfg = Config(**sections, resources=ResourceRoots.from_runtime(root, sections['runtime']), files=MappingProxyType(paths))
    _validate(cfg)
    return cfg


def load_experiment_yaml(path: Path) -> dict:
    """Load an experiment plan YAML under experiments/ through the single YAML loader."""
    return _yaml(Path(path))
