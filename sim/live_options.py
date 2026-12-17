"""Command-line contract of sim/live.py for launching it from the viewer (Isaac-free, side-effect free).

Lives with the simulator because it describes the simulator's own options and reads generation-side configuration
(capture.pass, temperatures faults / batch), which the gateway itself must not read (tests/test_m3_thermal_contract.py).
gateway/sim_launcher.py uses it to show the options and to validate a launch request before starting Isaac.
"""
from __future__ import annotations

import math

OPTION_KEYS = frozenset({'empty', 'speed_mps', 'rgb', 'defects', 'profile'})


def launch_schema(cfg) -> dict:
    """What the viewer may choose, from configuration (capture.pass, temperatures faults/batch)."""
    d = cfg.as_dict()
    temps = d['temperatures']
    return dict(
        speed_mps=dict(default=float(d['capture']['pass']['speed_mps'])),
        rgb=dict(default=bool(d['capture']['rgb_enabled'])),
        empty=dict(default=not bool(d['capture']['pass']['cart_present'])),
        profile=dict(default=bool(cfg.runtime.profiling.enabled)),     # 性能记录 (runtime.profiling; gateway --profile)
        defects=dict(types={k: dict(delta_c=list(v['delta_c'])) for k, v in temps['faults'].items()},
                     axles=list(temps['batch']['axles']), sides=list(temps['batch']['sides']),
                     default=list(d['capture']['pass']['defects'])),
    )


def validate_options(options, load_config) -> tuple[list[str], dict]:
    """(sim/live.py flags, normalised options). Raises ValueError with a readable reason.

    Values are checked twice: here for type and shape, then by the typed config loader with the overrides the
    simulator will apply (bounds, fault types, delta_c ranges), so the launch fails here rather than in Isaac."""
    from portal_core.config import ConfigError
    if not isinstance(options, dict) or set(options) - OPTION_KEYS:
        raise ValueError(f'options: expected keys among {sorted(OPTION_KEYS)}')
    flags, norm, capture = [], {}, {}
    if options.get('empty') is not None:
        if not isinstance(options['empty'], bool):
            raise ValueError('empty: expected true or false')
        norm['empty'] = options['empty']
        if options['empty']:
            flags.append('--empty')
            capture.setdefault('pass', {})['cart_present'] = False
    if options.get('speed_mps') is not None:
        v = options['speed_mps']
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError('speed_mps: expected a positive number')
        norm['speed_mps'] = float(v)
        flags += ['--speed', f'{float(v):g}']
        capture.setdefault('pass', {})['speed_mps'] = float(v)
    if options.get('rgb') is not None:
        if not isinstance(options['rgb'], bool):
            raise ValueError('rgb: expected true or false')
        norm['rgb'] = options['rgb']
        flags += ['--rgb', 'on' if options['rgb'] else 'off']
        capture['rgb_enabled'] = options['rgb']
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
        flags += ['--defect', f"{item['type']}:{item['axle']}:{item['side']}:{item['delta_c']:g}"]
    if norm['defects']:
        capture.setdefault('pass', {})['defects'] = norm['defects']
    try:
        load_config(overrides={'capture': capture} if capture else None)
    except ConfigError as exc:
        raise ValueError(str(exc)) from exc
    return flags, norm
