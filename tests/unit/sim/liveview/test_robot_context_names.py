"""Attributes read off the typed Config exist, and the names the robot context exposes resolve.

Both checks close the same gap. A line like `config.root` parses, passes review and fails only when
executed -- and the lines that build the robot's scene-build context execute only when a robot is
actually dispatched. Two of them (`sim/liveview/session.py` and `sim/liveview/mission_phase.py`) carried
`config.root`, which Config does not have, from 2026-12-17 until the first real mission on 2026-12-18,
with the whole suite green. Isaac rejected the dispatch; nothing else could have.

The modules themselves need Isaac Sim and cannot be imported here, so the attribute access is read out
of the syntax tree instead and checked against a real Config.
"""
from __future__ import annotations

import ast
import unittest
from pathlib import Path

from tests.fixtures.repository import CFG, ROOT

# The sections sim/scene_builder/robot/ reads off the context object: physics_stage (cfg, robot),
# occupancy (lab_room, portal), payload (robot, sensors).
SECTIONS = ('robot', 'lab_room', 'portal', 'sensors')
SEARCHED = ('sim', 'tools', 'backend')


def config_attributes():
    """-> [(file, line, name, source line)] for every `<something>.config.<name>` in the searched trees."""
    found = []
    for top in SEARCHED:
        for path in sorted((ROOT / top).rglob('*.py')):
            if '__pycache__' in path.parts:
                continue
            text = path.read_text(encoding='utf-8')
            try:
                tree = ast.parse(text)
            except SyntaxError:
                continue
            lines = text.splitlines()
            for node in ast.walk(tree):
                if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Attribute) \
                        and node.value.attr == 'config':
                    found.append((path.relative_to(ROOT).as_posix(), node.lineno, node.attr,
                                  lines[node.lineno - 1].strip()))
    return found


class ConfigAttributeNames(unittest.TestCase):
    def test_every_attribute_read_off_a_config_exists(self):
        """`x.config.<name>`, anywhere in sim/ tools/ backend/, names a real field of the typed Config."""
        valid = set(dir(CFG))
        offenders = [f'{f}:{n} .config.{name} | {src}'
                     for f, n, name, src in config_attributes() if name not in valid]
        self.assertEqual(offenders, [])

    def test_the_search_finds_something(self):
        """A check that silently matches nothing would pass for ever."""
        self.assertGreater(len(config_attributes()), 10)


class RobotContextNames(unittest.TestCase):
    def test_the_repository_root_comes_off_the_typed_configuration(self):
        """`config.resources.repo`, not `config.root` -- Config has no `root`."""
        self.assertFalse(hasattr(CFG, 'root'),
                         'Config grew a `root`: the robot context may now be reading the wrong one')
        self.assertEqual(Path(CFG.resources.repo).resolve(), Path(ROOT).resolve())

    def test_every_section_the_context_exposes_is_in_the_configuration(self):
        cfg = CFG.as_dict()
        self.assertEqual([s for s in SECTIONS if s not in cfg], [])

    def test_the_robot_asset_resolves_from_the_repository_root(self):
        """What physics_stage does with root: `ctx.root / r['asset']` must name a file that exists."""
        asset = Path(CFG.resources.repo) / CFG.robot.asset
        self.assertTrue(asset.is_file(), f'{asset} is not a file')

    def test_the_room_asset_resolves_from_the_repository_root(self):
        """What mission_phase does with it to build the planning grid (the second site that was wrong)."""
        room = Path(CFG.resources.repo) / CFG.as_dict()['lab_room']['room_unified']['source']
        self.assertTrue(room.is_file(), f'{room} is not a file')


if __name__ == '__main__':
    unittest.main()
