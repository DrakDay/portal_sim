"""The repository under test: its root directory and the shipped configuration."""
from __future__ import annotations

from pathlib import Path

from portal_core.config import load_config

ROOT = Path(__file__).resolve().parents[2]
CFG = load_config(environ={})             # config/*.yaml as shipped: no overlay, no environment variables
