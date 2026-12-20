"""Load and validate portal configuration before starting simulation or replay.

Precedence: dataclass defaults, base YAML, config/env/<PORTAL_SIM_ENV>.yaml,
PORTAL_SIM_* runtime values, then CLI overrides. Environment names are the
uppercase runtime field paths joined by underscores, e.g.
PORTAL_SIM_GPU_DEVICE, PORTAL_SIM_RUNS_ROOT, PORTAL_SIM_LIVE_CONNECT_TIMEOUT_S.
An environment YAML is a partial mapping keyed by base file stem.

Which files exist is discovered from config/ itself (`discover`), not listed here: see its docstring.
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


# config/ is grouped by what the settings DESCRIBE, the same split assets/ uses (2026-12-18), so a new
# site, robot or sensor type adds a file to an existing folder:
#
#   scene/      the world being simulated      subjects/   what is inspected
#   sensors/    what observes it               platforms/  what carries sensors around
#   fusion/     how the observations are processed        ui/  what a person sees
#
# runtime.yaml stays at the top: it is the only one about how THIS machine runs, not about the system
# being simulated. There is no table of file locations: `discover` walks config/ and its first-level
# folders, so adding config/sensors/ptz.yaml is adding a file and nothing else (2026-12-19; until then
# a hardcoded SECTION_DIRS mapped fourteen section names to their folders, and a sensor type could not
# have a file of its own at all).
#
# env/ is excluded: its files are overlays selected by PORTAL_SIM_ENV, not sections.
OVERLAY_DIR = 'env'


def discover(root: Path, sections: Mapping[str, type] | None = None) -> dict[str, Path | dict[str, Path]]:
    """Every configuration file under config/, by section name; a duplicate section name is an error.

    A file is a section of its own when its stem names one (`config/runtime.yaml`,
    `config/scene/portal.yaml`). It is a PART of a sibling section when it does not, and the sibling
    section named after its folder declares a field of that stem: `config/sensors/rgb.yaml` becomes
    `sensors.rgb` because `config/sensors/sensors.yaml` is the sensors section and SensorsConfig has an
    `rgb` field. Parts come back as a stem -> path mapping, to be merged into the section.

    So `config/scene/portal.yaml` stays its own section (portal is a section) while
    `config/sensors/ptz.yaml` joins sensors, with no list of either in this function: the sections'
    field names and the files on disk are the whole input, and a file that is neither is an error, as a
    misspelled one should be.
    """
    config = root / 'config'
    require(config.is_dir(), str(config), 'configuration directory not found')
    sections = section_types() if sections is None else sections
    found: dict[str, Path | dict[str, Path]] = {}
    origin: dict[str, Path] = {}

    def claim(key: str, path: Path) -> None:
        if key in origin:
            raise ConfigError(f'{path}: duplicate configuration section {key!r}, '
                              f'already defined by {origin[key]}')
        origin[key] = path

    def part_fields(section: str) -> frozenset[str]:
        annotation = sections.get(section)
        return frozenset(f.name for f in fields(annotation)) if annotation is not None and is_dataclass(annotation) \
            else frozenset()

    for path in sorted(config.glob('*.yaml')):
        claim(path.stem, path)
        found[path.stem] = path
    for directory in sorted(p for p in config.iterdir() if p.is_dir() and p.name != OVERLAY_DIR):
        own = part_fields(directory.name) if (directory / f'{directory.name}.yaml').is_file() else frozenset()
        parts: dict[str, Path] = {}
        for path in sorted(directory.glob('*.yaml')):
            if path.stem in sections:          # a section of its own, which the folder merely groups
                claim(path.stem, path)
                found[path.stem] = path
            elif path.stem in own:             # a part of the section this folder is named after
                claim(f'{directory.name}.{path.stem}', path)
                parts[path.stem] = path
            else:
                raise ConfigError(f'{path}: neither a configuration section nor a field of '
                                  f'{directory.name}; check the file name')
        if parts:
            found[directory.name] = {directory.name: found[directory.name], **parts}
    return found


def _read_section(entry: Path | dict[str, Path], name: str) -> dict:
    """One section's raw mapping: a single file, or a folder's files merged under their stems."""
    if isinstance(entry, Path):
        return _yaml(entry)
    data = _yaml(entry[name])
    for stem, path in entry.items():
        if stem == name:
            continue
        require(stem not in data, f'{name}.{stem}',
                f'also defined in {entry[name].name}; {path.name} is the only source of {name}.{stem}')
        data[stem] = _yaml(path)
    return data


def _section_files(found: Mapping[str, Path | dict[str, Path]]) -> dict[str, Path]:
    """Flat section name -> file map for Config.files, so hashes() covers every discovered part."""
    paths: dict[str, Path] = {}
    for name, entry in found.items():
        if isinstance(entry, Path):
            paths[name] = entry
        else:
            for stem, path in entry.items():
                paths[name if stem == name else f'{name}.{stem}'] = path
    return paths


def load_config(root: Path = ROOT, *, environ: Mapping[str, str] | None = None, overrides: dict | None = None) -> Config:
    """Parse the project as a unit so cross-file settings fail before any runtime is started."""
    root = Path(root).resolve()
    environ = os.environ if environ is None else environ
    found = discover(root)
    for name in section_types():
        require(name in found, f'{name}.yaml', f'no configuration file for this section under {root / "config"}')
    for name in found:
        require(name in section_types(), str(name), 'unknown config section')
    paths = _section_files(found)
    raw = {name: _read_section(found[name], name) for name in section_types()}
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
            entry = found[name]
            exc.add_note('Base configuration: ' + (str(entry) if isinstance(entry, Path)
                                                   else ', '.join(str(p) for p in entry.values())))
            if 'environment' in paths:
                exc.add_note(f'Environment overlay: {paths["environment"]}')
            raise
    cfg = Config(**sections, resources=ResourceRoots.from_runtime(root, sections['runtime']), files=MappingProxyType(paths))
    validate(cfg)
    return cfg


def load_experiment_yaml(path: Path) -> dict:
    """Load an experiment plan YAML under experiments/ through the single YAML loader."""
    return _yaml(Path(path))
