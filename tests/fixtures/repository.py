"""The repository under test: its root directory and the shipped configuration."""
from __future__ import annotations

from pathlib import Path

from portal_core.config import load_config

ROOT = Path(__file__).resolve().parents[2]
CFG = load_config(environ={})             # config/*.yaml as shipped: no overlay, no environment variables


def without_segmentation(online_cfg: dict) -> dict:
    """fusion.lidar_online with object segmentation turned off (fusion/lidar/segmentation.py, 2026-12-18).

    For cases that drive the pipeline with a handful of individually placed returns, or with a synthetic
    point body standing in for the cart. Segmentation needs whole scans: it groups returns into objects
    and measures how fast each one travels, so a sparse synthetic body is either too small to cluster or
    is one undifferentiated blob. Those cases exist to test motion, accumulation and the stages after
    them, and they still do. Segmentation itself is tested against recorded scans in
    tests/unit/fusion/lidar/test_segmentation.py.
    """
    return {**online_cfg, 'segmentation': {**online_cfg['segmentation'], 'enabled': False}}
