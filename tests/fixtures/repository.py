"""The repository under test: its root directory and the shipped configuration."""
from __future__ import annotations

from pathlib import Path

from portal_core.config import load_config

ROOT = Path(__file__).resolve().parents[2]
CFG = load_config(environ={})             # config/*.yaml as shipped: no overlay, no environment variables


def without_segmentation(online_cfg: dict) -> dict:
    """fusion.lidar_online with object segmentation turned off (fusion/lidar/clustering.py).

    For cases that drive the pipeline with a handful of individually placed returns, or with a synthetic point body standing in
    for the cart. Segmentation needs whole scans: a sparse synthetic body is either too small to cluster or is one blob. Those
    cases test motion, accumulation and the stages after them. Segmentation is tested against recorded scans in
    tests/unit/fusion/lidar/test_segmentation.py.
    """
    return {**online_cfg, 'segmentation': {**online_cfg['segmentation'], 'enabled': False}}
