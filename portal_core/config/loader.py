"""Load and validate portal configuration before starting simulation or replay.

Precedence: dataclass defaults, base YAML, config/env/<PORTAL_SIM_ENV>.yaml,
PORTAL_SIM_* runtime values, then CLI overrides. Environment names are the
uppercase runtime field paths joined by underscores, e.g.
PORTAL_SIM_GPU_DEVICE, PORTAL_SIM_RUNS_ROOT, PORTAL_SIM_LIVE_CONNECT_TIMEOUT_S.
An environment YAML is a partial mapping keyed by base file stem.
"""
from __future__ import annotations

import json
import os
import re
import types
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Annotated, Union, get_args, get_origin, get_type_hints

import yaml

from portal_core.config.conversion import convert
from portal_core.config.errors import ConfigError, require
from portal_core.config.model import Config, section_types
from portal_core.config.resources import ResourceRoots
from portal_core.config.schema.runtime import RuntimeConfig
from portal_core.config.validation import validate


ROOT = Path(__file__).resolve().parents[2]


def read_json(path: Path):
    """Read repository metadata as UTF-8, with its filename on failure."""
    try:
        return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError) as exc:
        raise ConfigError(f'{path}: {exc}') from exc


def _yaml(path: Path) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise ConfigError(f'{path}: {exc}') from exc
    require(isinstance(data, dict), str(path), 'expected a mapping')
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


# Which folder each section's YAML lives in, under config/. Grouped by what the settings DESCRIBE, the
# same split assets/ uses (2026-12-18), so a new site or a new robot adds a file to an existing folder
# instead of another entry in a flat list of sixteen:
#
#   scene/      the world being simulated      subjects/   what is inspected
#   sensors/    what observes it               platforms/  what carries sensors around
#   fusion/     how the observations are processed        ui/  what a person sees
#
# runtime.yaml stays at the top: it is the only one about how THIS machine runs, not about the system
# being simulated. A section absent here sits directly in config/.
SECTION_DIRS = {
    'portal': 'scene', 'scene': 'scene', 'lab_room': 'scene',
    'cart_model': 'subjects', 'cart_validation': 'subjects',
    'sensors': 'sensors', 'temperatures': 'sensors', 'capture': 'sensors',
    'robot': 'platforms',
    'fusion': 'fusion', 'hit_classes': 'fusion', 'evaluation': 'fusion',
    'viewer': 'ui', 'presentation': 'ui',
}


def section_path(root: Path, name: str) -> Path:
    """Where a section's YAML lives: config/<group>/<name>.yaml, or config/<name>.yaml when ungrouped."""
    folder = SECTION_DIRS.get(name)
    return root / 'config' / folder / f'{name}.yaml' if folder else root / 'config' / f'{name}.yaml'


def load_config(root: Path = ROOT, *, environ: Mapping[str, str] | None = None, overrides: dict | None = None) -> Config:
    """Parse the project as a unit so cross-file settings fail before any runtime is started."""
    root = Path(root).resolve()
    environ = os.environ if environ is None else environ
    paths = {name: section_path(root, name) for name in section_types()}
    raw = {name: _yaml(path) for name, path in paths.items()}
    if (name := environ.get('PORTAL_SIM_ENV')) is not None:
        require(re.fullmatch(r'[A-Za-z0-9_-]+', name) is not None, 'PORTAL_SIM_ENV', 'invalid environment name')
        paths['environment'] = root / 'config' / 'env' / f'{name}.yaml'
        raw = _merge(raw, _yaml(paths['environment']))
    raw['runtime'] = _merge(raw['runtime'], _env_runtime(environ)) if isinstance(raw['runtime'], dict) else raw['runtime']
    if overrides is not None:
        raw = _merge(raw, overrides)
    for name in raw:
        require(name in section_types(), str(name), 'unknown config section')
    sections = {}
    for name, annotation in section_types().items():
        try:
            sections[name] = convert(raw[name], annotation, name)
        except ConfigError as exc:
            exc.add_note(f'Base configuration: {paths[name]}')
            if 'environment' in paths:
                exc.add_note(f'Environment overlay: {paths["environment"]}')
            raise
    cfg = Config(**sections, resources=ResourceRoots.from_runtime(root, sections['runtime']), files=MappingProxyType(paths))
    validate(cfg)
    return cfg


def load_experiment_yaml(path: Path) -> dict:
    """Load an experiment plan YAML under experiments/ through the single YAML loader."""
    return _yaml(Path(path))
