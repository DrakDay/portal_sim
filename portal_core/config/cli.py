"""Command-line helpers shared by every entry point that can redirect the output root.

Before the 2026-12-20 split eight entry points each declared `--output-root` and then rebuilt the same
`{'runtime': {'output_root': ...}}` override by hand, and they disagreed about the edge cases: some tested
`if a.output_root` (so an explicit empty string silently fell back to the configured root), others
`if a.output_root is not None`, and two made the flag required. The helpers below are that one decision, so
a script states only whether the flag is required.

It lives in portal_core/config/ because tools/ may not import evaluation/ (the layer graph in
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

    An explicit empty string is a value the user typed, not an absence, so it is passed through to the config
    layer and rejected there rather than being silently ignored here.
    """
    if value is None:
        return base
    merged = dict(base or {})
    merged['runtime'] = dict(merged.get('runtime') or {}, output_root=str(value) if isinstance(value, Path) else value)
    return merged
