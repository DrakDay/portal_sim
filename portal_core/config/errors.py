"""Configuration error shared by the loader, the resource roots and the validation rules."""
from __future__ import annotations


class ConfigError(ValueError):
    """Invalid configuration with a dotted path to the offending value."""


def require(ok: bool, path: str, message: str) -> None:
    if not ok:
        raise ConfigError(f'{path}: {message}')
