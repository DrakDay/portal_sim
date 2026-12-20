"""No production module reads a name it never binds.

Isaac Sim's bundled Python ships no linter, and `pytest`/`pyflakes` are not installed, so a name that
exists only on a path needing PhysX and a real articulation is never evaluated by the suite. On
2026-12-20 that cost a full L2 acceptance run: Commit c6e006d moved `collider_faces` out of
MissionPhase._start() onto PhysicsLifecycle, updated the log line beside it and missed the return
statement twelve lines below, so every robot dispatch died with

    NameError: name 'collider_faces' is not defined

and the robot never left the dock. Nothing in L0 could see it; the architecture tests only check that a
module *imports*, not that its statements resolve. This closes that gap for every package at once.

The analyser is tests/fixtures/undefined_names.py. test_the_check_catches_the_regression_it_was_added_for
plants the exact 2026-12-20 defect, so a change that quietly weakens the analyser fails here rather than
in front of the GPU.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import PACKAGES, package_files
from tests.fixtures.undefined_names import check


def production_files() -> list[str]:
    """Every tracked Python source of the product: sim, fusion, backend, portal_core, evaluation, tools, synth."""
    out = []
    for package in PACKAGES + ('synth',):
        out += package_files(package)
    return sorted(set(out))


class UndefinedNames(unittest.TestCase):
    def test_every_production_module_binds_what_it_reads(self):
        files = production_files()
        self.assertGreater(len(files), 200, f'expected the whole product, got {len(files)} files')
        problems = []
        for rel in files:
            tree = ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'), filename=rel)
            problems += check(rel, tree)
        self.assertEqual(problems, [], '\n'.join(problems))

    def test_it_covers_the_package_that_regressed(self):
        """The guard is worth nothing if sim/liveview/ is outside its reach."""
        files = production_files()
        self.assertIn('sim/liveview/mission_phase.py', files)
        for package in ('sim', 'fusion', 'backend', 'portal_core', 'evaluation', 'tools'):
            with self.subTest(package=package):
                self.assertTrue(any(f.startswith(package + '/') for f in files))

    def test_the_check_catches_the_regression_it_was_added_for(self):
        """The 2026-12-20 defect, verbatim: a name moved onto an attribute, one reader left behind."""
        source = (
            'class Phase:\n'
            '    def __init__(self, physics):\n'
            '        self.physics = physics\n'
            '\n'
            '    def _start(self):\n'
            '        physics_dt = self.physics.enter()\n'
            '        return dict(physics_hz=round(1 / physics_dt),\n'
            '                    room_collider_faces=sum(collider_faces.values()))\n'
        )
        problems = check('planted.py', ast.parse(source))
        self.assertEqual(len(problems), 1, problems)
        self.assertIn('collider_faces', problems[0])
        self.assertIn(':8:', problems[0])

    def test_it_does_not_flag_names_that_are_bound(self):
        """A false positive here would be worse than the gap: it would be silenced by weakening the check."""
        source = (
            'import math\n'
            'CONST = 1\n'
            '\n'
            'def f(a, *rest, kw=2, **kwargs):\n'
            '    local = a + CONST + math.pi + kw\n'
            '    squares = [x * x for x in rest]\n'
            '    try:\n'
            '        pass\n'
            '    except ValueError as exc:\n'
            '        local = exc\n'
            '\n'
            '    def inner():\n'
            '        return local + len(kwargs) + len(squares)\n'
            '    return inner()\n'
            '\n'
            'class C:\n'
            '    field = CONST\n'
            '\n'
            '    def method(self):\n'
            '        return self.field + CONST\n'
        )
        self.assertEqual(check('clean.py', ast.parse(source)), [])

    def test_it_catches_a_name_read_before_its_local_assignment(self):
        """The shadowing mistake that broke tools/audit_scene.py during the 2026-12-17 restructure."""
        source = (
            'import gaussians\n'
            '\n'
            'def f(lab):\n'
            '    sha = gaussians.sha256(lab)\n'
            '    gaussians = lab["source"]["gaussians"]\n'
            '    return sha, gaussians\n'
        )
        problems = check('shadow.py', ast.parse(source))
        self.assertTrue(problems, 'reading an import before rebinding it locally must be reported')
        self.assertIn('gaussians', problems[0])


if __name__ == '__main__':
    unittest.main()
