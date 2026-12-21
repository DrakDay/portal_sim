"""Command-line contract of the simulator entry points (sim/capture.py, sim/live.py). No Isaac Sim imports.

One place for what crosses the process boundary into the simulator:
  * the --defect argument format (format_defect / parse_defect),
  * the configuration overrides a set of simulator options stands for (capture_overrides, config_overrides),
  * the options the viewer may choose when it launches sim/live.py (launch_schema, validate_launch_options).

Used by the entry scripts themselves, by the backend launcher (which must not import the simulator package) and by
tools/thermal_batch.py. It reads generation-side configuration (capture.pass, temperatures faults / batch): it describes
how to *drive* the simulator and is never an input of fusion.
"""
from __future__ import annotations

import math

from portal_core.config import ConfigError

DEFECT_ARG_FORMAT = 'TYPE:AXLE:SIDE:DELTA_C'
LAUNCH_OPTION_KEYS = frozenset({'empty', 'speed_mps', 'rgb', 'defects', 'profile'})


def format_defect(defect: dict) -> str:
    """capture.pass.defects item -> the value of --defect."""
    return f"{defect['type']}:{defect['axle']}:{defect['side']}:{defect['delta_c']:g}"


def parse_defect(text: str) -> dict:
    """The value of --defect -> capture.pass.defects item (validated by the config loader)."""
    parts = text.split(':')
    if len(parts) != 4:
        raise SystemExit(f'--defect {text!r}: expected {DEFECT_ARG_FORMAT}')
    return dict(type=parts[0], axle=int(parts[1]), side=parts[2], delta_c=float(parts[3]))


def capture_overrides(*, empty: bool = False, speed_mps: float | None = None, rgb: bool | None = None,
                      defects: list[dict] | None = None, render_latency: str | None = None, motion: str | None = None,
                      lidar_bodies: str | None = None) -> dict:
    """The `capture` configuration override of one simulator invocation; only what was given is set."""
    capture, pass_ = {}, {}
    if empty:
        pass_['cart_present'] = False
    if defects:
        pass_['defects'] = list(defects)
    if speed_mps is not None:
        pass_['speed_mps'] = float(speed_mps)
    if motion is not None:
        pass_['motion'] = {'profile': motion}
    if pass_:
        capture['pass'] = pass_
    if rgb is not None:
        capture['rgb_enabled'] = bool(rgb)
    if render_latency is not None:                      # 'apply' | 'measure' (capture.render_latency.mode)
        capture['render_latency'] = {'mode': render_latency}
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
        render_latency=getattr(args, 'render_latency', None),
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
    )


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
    defects = options.get('defects') or []
    if not isinstance(defects, list):
        raise ValueError('defects: expected a list')
    norm['defects'] = []
    for i, dfx in enumerate(defects):
        if not isinstance(dfx, dict) or set(dfx) != {'type', 'axle', 'side', 'delta_c'}:
            raise ValueError(f'defects[{i}]: expected type, axle, side, delta_c')
        if not isinstance(dfx['type'], str) or not dfx['type'].isidentifier():
            raise ValueError(f'defects[{i}].type: invalid')
        if isinstance(dfx['axle'], bool) or not isinstance(dfx['axle'], int):
            raise ValueError(f'defects[{i}].axle: expected an integer')
        if dfx['side'] not in ('left', 'right'):
            raise ValueError(f'defects[{i}].side: expected left or right')
        dc = dfx['delta_c']
        if isinstance(dc, bool) or not isinstance(dc, (int, float)) or not math.isfinite(dc):
            raise ValueError(f'defects[{i}].delta_c: expected a number')
        item = dict(type=dfx['type'], axle=int(dfx['axle']), side=dfx['side'], delta_c=float(dc))
        norm['defects'].append(item)
        flags += ['--defect', format_defect(item)]
    capture = capture_overrides(empty=norm.get('empty', False), speed_mps=norm.get('speed_mps'), rgb=norm.get('rgb'),
                                defects=norm['defects'])
    try:
        load_config(overrides={'capture': capture} if capture else None)
    except ConfigError as exc:
        raise ValueError(str(exc)) from exc
    return flags, norm
