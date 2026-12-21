"""What the mission phase reads off the live session, the live session actually provides.

sim/liveview/mission_phase.py reaches into LiveSession for the stage, the plan, the publisher and more.
Every one of those lines executes only when a robot is dispatched, so a wrong name costs an Isaac run to
find: on 2026-12-18 a single dispatch failed three times in a row, on `config.root` (twice) and then on
`s.paths`, each discovered only after a two-minute restart.

Both modules need Isaac Sim and cannot be imported here, so the names are read out of the syntax tree:
what LiveSession assigns, defines or declares as a property, against what mission_phase asks it for.
This cannot check that a value is of the right type -- only a real mission shows that -- but it does
catch a name that is not there at all, which is the failure that actually happened.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT

SESSION = ROOT / 'sim' / 'liveview' / 'session.py'
MISSION = ROOT / 'sim' / 'liveview' / 'mission_phase.py'


def class_attributes(path, name):
    """Names a class provides: its methods and properties, class-level assignments, and `self.x = ...`."""
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
    provided = {n.name for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    for node in cls.body:
        if isinstance(node, ast.Assign):
            provided |= {t.id for t in node.targets if isinstance(t, ast.Name)}
    for node in ast.walk(cls):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) \
                and node.value.id == 'self' and isinstance(node.ctx, ast.Store):
            provided.add(node.attr)
    return provided


def session_attributes_used(path):
    """-> {name: [line, ...]} for every `s.<name>` and `<...>.session.<name>` in the module."""
    used = {}
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if not isinstance(node, ast.Attribute):
            continue
        value = node.value
        if (isinstance(value, ast.Name) and value.id == 's') \
                or (isinstance(value, ast.Attribute) and value.attr == 'session'):
            used.setdefault(node.attr, []).append(node.lineno)
    return used


class MissionReadsOfTheSession(unittest.TestCase):
    def test_every_name_the_mission_asks_the_session_for_exists(self):
        provided = class_attributes(SESSION, 'LiveSession')
        used = session_attributes_used(MISSION)
        offenders = [f'mission_phase.py:{lines} LiveSession has no {name!r}'
                     for name, lines in sorted(used.items()) if name not in provided]
        self.assertEqual(offenders, [])

    def test_the_search_finds_the_names_it_should(self):
        """A check that matched nothing would pass for ever. These are read on the dispatch path."""
        used = session_attributes_used(MISSION)
        for name in ('stage', 'cap', 'config', 'plan', 'ctx_for_robot', 'publisher'):
            self.assertIn(name, used)

    def test_the_session_is_not_asked_for_paths_directly(self):
        """`paths` lives on the capture session, not on LiveSession: `s.cap.paths`, never `s.paths`.

        This exact line cost an Isaac restart on 2026-12-18.
        """
        self.assertNotIn('paths', session_attributes_used(MISSION))


if __name__ == '__main__':
    unittest.main()
