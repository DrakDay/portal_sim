"""Raw YAML mappings -> schema dataclasses, and back to plain mappings.

Unknown keys, missing keys, wrong types and out-of-range values raise ConfigError with the dotted key path.
Bounds and the string tags inside Annotated[...] (schema/field_types.py) are checked here.
"""
from __future__ import annotations

import math
import re
import types
from collections.abc import Mapping
from dataclasses import MISSING, fields, is_dataclass
from types import MappingProxyType
from typing import Annotated, Literal, Union, get_args, get_origin, get_type_hints

from portal_core.config.errors import ConfigError, require
from portal_core.config.schema.field_types import Bounds


def _key(name: str) -> str:
    return name.removesuffix('_')  # YAML 'pass' is a Python keyword


def convert(value, annotation, path: str):
    origin, args = get_origin(annotation), get_args(annotation)
    if origin is Annotated:
        result = convert(value, args[0], path)
        for rule in args[1:]:
            if isinstance(rule, Bounds):
                lower = result > rule.minimum if rule.strict_minimum else result >= rule.minimum
                op = '>' if rule.strict_minimum else '>='
                require(lower and result <= rule.maximum, path, f'expected {op} {rule.minimum} and <= {rule.maximum}')
            elif rule == 'increasing':
                require(result[0] < result[1], path, 'expected an increasing interval')
            elif rule == 'increasing_edges':
                require(all(a < b for a, b in zip(result, result[1:])), path, 'expected increasing edges')
            elif rule == 'disjoint_intervals':
                require(all(a[1] <= b[0] for a, b in zip(result, result[1:])), path,
                        'expected ordered, non-overlapping intervals')
            elif rule == 'profile':
                require(len(result) >= 2 and all(a[0] < b[0] for a, b in zip(result, result[1:])),
                        path, 'expected at least two profile points with increasing x')
            elif rule == 'nonempty':
                require(bool(result), path, 'expected at least one item')
            elif rule == 'identifier':
                require(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', result) is not None, path, 'invalid USD identifier')
            elif rule == 'warp_device':
                require(re.fullmatch(r'cpu|cuda(?::[0-9]+)?', result) is not None, path, 'expected cpu, cuda or cuda:<index>')
            elif rule == 'hex_color':
                require(re.fullmatch(r'#[0-9a-fA-F]{6}', result) is not None, path, 'expected a #RRGGBB hex colour')
        return result
    if is_dataclass(annotation):
        require(isinstance(value, dict), path, 'expected a mapping')
        members = {_key(f.name): f for f in fields(annotation)}
        hints = get_type_hints(annotation, include_extras=True)
        for name in value:
            require(name in members, f'{path}.{name}', 'unknown key')
        result = {}
        for name, f in members.items():
            child = f'{path}.{name}'
            if name in value:
                result[f.name] = convert(value[name], hints[f.name], child)
            elif f.default is MISSING:
                raise ConfigError(f'{child}: missing')
        return annotation(**result)
    if origin in (types.UnionType, Union):
        if type(None) in args and value is None:
            return None
        choices = tuple(arg for arg in args if arg is not type(None))
        if len(choices) == 1:
            return convert(value, choices[0], path)
        # The schema's other union is a scalar height or a left/right mapping.
        return convert(value, choices[1] if isinstance(value, dict) else choices[0], path)
    if origin is Literal:
        require(any(type(value) is type(v) and value == v for v in args), path, f'expected one of {args}')
        return value
    if origin is tuple:
        require(isinstance(value, (list, tuple)), path, 'expected a sequence')
        if args[-1] is not Ellipsis:
            require(len(value) == len(args), path, f'expected {len(args)} items')
        item_types = [args[0]] * len(value) if args[-1] is Ellipsis else args
        return tuple(convert(v, t, f'{path}.{i}') for i, (v, t) in enumerate(zip(value, item_types)))
    if origin is dict:
        require(isinstance(value, dict), path, 'expected a mapping')
        return MappingProxyType({convert(k, args[0], f'{path}.{k}'): convert(v, args[1], f'{path}.{k}')
                                 for k, v in value.items()})
    if annotation is float:
        require(type(value) in (int, float), path, 'expected a finite number')
        try:
            number = float(value)
        except OverflowError as exc:
            raise ConfigError(f'{path}: expected a finite number') from exc
        require(math.isfinite(number), path, 'expected a finite number')
        return number
    require(type(value) is annotation, path, f'expected {annotation.__name__}')
    if annotation is str:
        require(bool(value.strip()) and '\0' not in value, path, 'expected a nonempty string without NUL')
    return value


def plain(value):
    if is_dataclass(value):
        return {_key(f.name): plain(getattr(value, f.name)) for f in fields(value)}
    if isinstance(value, Mapping):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, tuple):
        return [plain(v) for v in value]
    return value
