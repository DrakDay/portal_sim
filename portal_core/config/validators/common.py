"""Helpers shared by more than one validator module.

Kept separate so `sensors` (hit classes) and `scene` (thermal part rules, prim paths) can use the same
rules without importing each other.
"""
from __future__ import annotations

import re

from portal_core.config.errors import require
from portal_core.config.model import Config

PRIM_PATH = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def under_prim(path: str, parent: str) -> bool:
    return path.startswith(parent + '/')


def require_suffixes_precede_catch_all(rules: list[tuple[str, tuple[str, ...] | None]], key: str) -> None:
    """A rule with suffixes must come before the plain rule on the same scene path.

    Both hit classes and thermal part rules match in order, so a plain rule listed first would swallow
    every hit in the subtree and the narrower rule would never fire. Silent when wrong, hence a rule.
    """
    seen_catch_all: set[str] = set()
    for i, (scene_path, suffixes) in enumerate(rules):
        if suffixes is None:
            seen_catch_all.add(scene_path)
        else:
            require(scene_path not in seen_catch_all, f'{key}.{i}.suffixes',
                    f'must precede the rule without suffixes on scene_path {scene_path!r}, which would match first')


def require_known_group_meshes(cfg: Config, rules: list[tuple[str, tuple[str, ...] | None]], key: str) -> None:
    """Suffixes may only name meshes the unified room asset declares as a group (lab_room.room_unified.groups)."""
    known = {m for meshes in cfg.lab_room.room_unified.groups.values() for m in meshes}
    for i, (scene_path, suffixes) in enumerate(rules):
        if suffixes is None:
            continue
        require(scene_path == 'room_unified', f'{key}.{i}.suffixes',
                f'only scene_path room_unified has named mesh groups (got {scene_path!r})')
        for mesh in suffixes:
            require(mesh in known, f'{key}.{i}.suffixes',
                    f'{mesh!r} is not in lab_room.room_unified.groups (known: {sorted(known)})')
