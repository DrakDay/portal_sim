"""Command-line contract of the simulator entry points (sim/capture.py, sim/live.py). No Isaac Sim imports.

One place for what crosses the process boundary into the simulator:
  * the --defect and --sound-defect argument formats (format_* / parse_*),
  * the configuration overrides a set of simulator options stands for (capture_overrides, config_overrides),
  * the options the viewer may choose when it launches sim/live.py (launch_schema, validate_launch_options).

Used by the entry scripts themselves, by the backend launcher (which must not import the simulator package) and by
tools/thermal_batch.py. It reads generation-side configuration (capture.pass, temperatures and sounds faults): it describes
how to *drive* the simulator and is never an input of fusion.
"""
from __future__ import annotations

import math

from portal_core.config import ConfigError

DEFECT_ARG_FORMAT = 'TYPE:AXLE:SIDE:DELTA_C'
SOUND_DEFECT_ARG_FORMAT = 'TYPE:AXLE:SIDE:LEVEL_DB'
LAUNCH_OPTION_KEYS = frozenset({'empty', 'speed_mps', 'rgb', 'defects', 'sound_defects', 'profile'})


def format_defect(defect: dict) -> str:
    """capture.pass.defects item -> the value of --defect."""
    return f"{defect['type']}:{defect['axle']}:{defect['side']}:{defect['delta_c']:g}"


def parse_defect(text: str) -> dict:
    """The value of --defect -> capture.pass.defects item (validated by the config loader)."""
    parts = text.split(':')
    if len(parts) != 4:
        raise SystemExit(f'--defect {text!r}: expected {DEFECT_ARG_FORMAT}')
    return dict(type=parts[0], axle=int(parts[1]), side=parts[2], delta_c=float(parts[3]))


def format_sound_defect(defect: dict) -> str:
    """capture.pass.sound_defects item -> the value of --sound-defect."""
    return f"{defect['type']}:{defect['axle']}:{defect['side']}:{defect['level_db']:g}"


def parse_sound_defect(text: str) -> dict:
    """The value of --sound-defect -> capture.pass.sound_defects item (validated by the config loader)."""
    parts = text.split(':')
    if len(parts) != 4:
        raise SystemExit(f'--sound-defect {text!r}: expected {SOUND_DEFECT_ARG_FORMAT}')
    return dict(type=parts[0], axle=int(parts[1]), side=parts[2], level_db=float(parts[3]))


def capture_overrides(*, empty: bool = False, speed_mps: float | None = None, rgb: bool | None = None,
                      defects: list[dict] | None = None, motion: str | None = None,
                      lidar_bodies: str | None = None, sound_defects: list[dict] | None = None) -> dict:
    """The `capture` configuration override of one simulator invocation; only what was given is set."""
    capture, pass_ = {}, {}
    if empty:
        pass_['cart_present'] = False
    if defects:
        pass_['defects'] = list(defects)
    if sound_defects:
        pass_['sound_defects'] = list(sound_defects)
    if speed_mps is not None:
        pass_['speed_mps'] = float(speed_mps)
    if motion is not None:
        pass_['motion'] = {'profile': motion}
    if pass_:
        capture['pass'] = pass_
    if rgb is not None:
        capture['rgb_enabled'] = bool(rgb)
    if lidar_bodies is not None:
        capture['lidar'] = {'lidar_bodies': lidar_bodies}
    return capture


def config_overrides(args) -> dict:
    """Parsed simulator arguments (sim/capture.py or sim/live.py) -> load_config(overrides=...).

    An entry script that does not define an option simply has no such attribute."""
    def switch(name):                                   # 'on' / 'off' options
        value = getattr(args, name, None)
        return None if value is None else value == 'on'

    runtime = {k: v for k, v in dict(gpu_device=getattr(args, 'gpu_device', None),
                                     output_root=getattr(args, 'output_root', None)).items() if v is not None}
    if getattr(args, 'profile', False):
        runtime['profiling'] = {'enabled': True}
    capture = capture_overrides(
        empty=bool(getattr(args, 'empty', False)), speed_mps=getattr(args, 'speed', None), rgb=switch('rgb'),
        defects=[parse_defect(d) for d in getattr(args, 'defect', None) or []],
        sound_defects=[parse_sound_defect(d) for d in getattr(args, 'sound_defect', None) or []],
        motion=getattr(args, 'motion', None), lidar_bodies=getattr(args, 'lidar_bodies', None))
    overrides = {}
    if runtime:
        overrides['runtime'] = runtime
    if capture:
        overrides['capture'] = capture
    return overrides


def launch_schema(cfg) -> dict:
    """What the viewer may choose when it launches sim/live.py, from configuration."""
    d = cfg.as_dict()
    temps = d['temperatures']
    return dict(
        speed_mps=dict(default=float(d['capture']['pass']['speed_mps'])),
        rgb=dict(default=bool(d['capture']['rgb_enabled'])),
        empty=dict(default=not bool(d['capture']['pass']['cart_present'])),
        profile=dict(default=bool(cfg.runtime.profiling.enabled)),     # 性能记录 (runtime.profiling; backend --profile)
        defects=dict(types={k: dict(delta_c=list(v['delta_c'])) for k, v in temps['faults'].items()},
                     axles=list(temps['batch']['axles']), sides=list(temps['batch']['sides']),
                     default=list(d['capture']['pass']['defects'])),
        sound_defects=dict(types={k: dict(level_db=list(v['level_db'])) for k, v in d['sounds']['faults'].items()},
                           axles=list(range(1, len(d['cart_model']['axle']['x']) + 1)), sides=['left', 'right'],
                           default=list(d['capture']['pass']['sound_defects'])),
    )


def _defect_options(options: dict, key: str, amount: str) -> list[dict]:
    """options[key] as a list of {type, axle, side, <amount>}, checked for type and shape."""
    items = options.get(key) or []
    if not isinstance(items, list):
        raise ValueError(f'{key}: expected a list')
    out = []
    for i, dfx in enumerate(items):
        if not isinstance(dfx, dict) or set(dfx) != {'type', 'axle', 'side', amount}:
            raise ValueError(f'{key}[{i}]: expected type, axle, side, {amount}')
        if not isinstance(dfx['type'], str) or not dfx['type'].isidentifier():
            raise ValueError(f'{key}[{i}].type: invalid')
        if isinstance(dfx['axle'], bool) or not isinstance(dfx['axle'], int):
            raise ValueError(f'{key}[{i}].axle: expected an integer')
        if dfx['side'] not in ('left', 'right'):
            raise ValueError(f'{key}[{i}].side: expected left or right')
        v = dfx[amount]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f'{key}[{i}].{amount}: expected a number')
        out.append({'type': dfx['type'], 'axle': int(dfx['axle']), 'side': dfx['side'], amount: float(v)})
    return out


def validate_launch_options(options, load_config) -> tuple[list[str], dict]:
    """Viewer launch options -> (sim/live.py flags, normalised options). Raises ValueError with a readable reason.

    Values are checked twice: here for type and shape, then by the typed config loader with the overrides the
    simulator will apply (bounds, fault types, delta_c ranges), so a bad launch fails here rather than in Isaac."""
    if not isinstance(options, dict) or set(options) - LAUNCH_OPTION_KEYS:
        raise ValueError(f'options: expected keys among {sorted(LAUNCH_OPTION_KEYS)}')
    flags, norm = [], {}
    if options.get('empty') is not None:
        if not isinstance(options['empty'], bool):
            raise ValueError('empty: expected true or false')
        norm['empty'] = options['empty']
        if options['empty']:
            flags.append('--empty')
    if options.get('speed_mps') is not None:
        v = options['speed_mps']
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError('speed_mps: expected a positive number')
        norm['speed_mps'] = float(v)
        flags += ['--speed', f'{float(v):g}']
    if options.get('rgb') is not None:
        if not isinstance(options['rgb'], bool):
            raise ValueError('rgb: expected true or false')
        norm['rgb'] = options['rgb']
        flags += ['--rgb', 'on' if options['rgb'] else 'off']
    if options.get('profile') is not None:
        if not isinstance(options['profile'], bool):
            raise ValueError('profile: expected true or false')
        norm['profile'] = options['profile']
        if options['profile']:
            flags.append('--profile')
    for key, amount, flag, fmt in (('defects', 'delta_c', '--defect', format_defect),
                                   ('sound_defects', 'level_db', '--sound-defect', format_sound_defect)):
        norm[key] = _defect_options(options, key, amount)
        for item in norm[key]:
            flags += [flag, fmt(item)]
    capture = capture_overrides(empty=norm.get('empty', False), speed_mps=norm.get('speed_mps'), rgb=norm.get('rgb'),
                                defects=norm['defects'], sound_defects=norm['sound_defects'])
    try:
        load_config(overrides={'capture': capture} if capture else None)
    except ConfigError as exc:
        raise ValueError(str(exc)) from exc
    return flags, norm
