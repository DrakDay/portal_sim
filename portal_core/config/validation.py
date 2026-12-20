"""The cross-file validation entry point.

The rules themselves live in `portal_core.config.validators`, split by what they are about; this module
is the name `load_config` and the tests have always imported, kept so the split (2026-12-19) did not
reach every caller.
"""
from __future__ import annotations

from portal_core.config.validators import validate

__all__ = ['validate']
