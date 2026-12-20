"""Diagnostics that read what a run left behind. No Isaac Sim imports.

`kit_log` reads Kit's own log file, which until 2026-12-20 nothing in this project looked at: it is
written under ~/.nvidia-omniverse/logs/, away from the run output, and a warning there (a 3DGS asset
that did not load, a VRAM ceiling, a PhysX complaint) was only ever found by someone opening it by hand.
"""
from portal_core.diagnostics.kit_log import format_kit_log_summary, kit_log_args, scan_kit_log

__all__ = ['format_kit_log_summary', 'kit_log_args', 'scan_kit_log']
