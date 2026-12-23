"""Command-line helpers shared by every entry point that can redirect the output root.

A script states only whether the flag is required. What an empty or missing value means is decided here.

The module is in portal_core/config/ because tools/ may not import evaluation/ (the layer graph in
tests/architecture/test_layer_dependencies.py), and both layers declare this flag.
"""
from __future__ import annotations

import argparse
from pathlib import Path

OUTPUT_ROOT_HELP = 'override runtime.output_root'


def add_output_root(parser: argparse.ArgumentParser, *, required: bool = False, type=None) -> None:
    """Declare --output-root on a parser with the wording every evaluation entry point uses."""
    parser.add_argument('--output-root', required=required, type=type, help=OUTPUT_ROOT_HELP)


def output_root_overrides(value, base: dict | None = None) -> dict | None:
    """load_config overrides that redirect runtime.output_root, or `base` unchanged when no value was given.

    An explicit empty string is a value the user typed. It is passed to the config layer, which rejects it.
    """
    if value is None:
        return base
    merged = dict(base or {})
    merged['runtime'] = dict(merged.get('runtime') or {}, output_root=str(value) if isinstance(value, Path) else value)
    return merged
