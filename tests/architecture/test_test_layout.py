"""The test tree itself: everything in it is found by `python -m unittest discover -s tests`.

unittest skips a directory without __init__.py and a file not named test*.py without saying so; these checks turn
that silence into a failure.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT

TESTS = ROOT / 'tests'
CATEGORIES = ('architecture', 'unit', 'integration', 'regression')


def python_files():
    return sorted(p for p in TESTS.rglob('*.py') if '__pycache__' not in p.parts)


def defines_tests(tree) -> bool:
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef):
            bases = [ast.unparse(b) for b in node.bases]
            if any(b.split('.')[-1] == 'TestCase' for b in bases):
                return True
            if any(isinstance(b, ast.FunctionDef) and b.name.startswith('test') for b in node.body):
                return True
    return False


class TestLayout(unittest.TestCase):
    def test_every_directory_with_tests_is_a_package(self):
        missing = set()
        for path in python_files():
            directory = path.parent
            while directory != TESTS.parent:
                if not (directory / '__init__.py').is_file():
                    missing.add(directory.relative_to(ROOT).as_posix())
                directory = directory.parent
        self.assertEqual(sorted(missing), [], 'unittest discovery skips a directory without __init__.py')

    def test_tests_live_only_in_test_modules_of_the_four_categories(self):
        offenders = []
        for path in python_files():
            rel = path.relative_to(TESTS)
            has_tests = defines_tests(ast.parse(path.read_text(encoding='utf-8')))
            is_test_module = path.name.startswith('test_')
            if has_tests and not (is_test_module and rel.parts[0] in CATEGORIES):
                offenders.append(f'{rel.as_posix()}: defines tests that discovery does not run')
            if is_test_module and not has_tests:
                offenders.append(f'{rel.as_posix()}: named like a test module but defines no test')
        self.assertEqual(offenders, [])

    def test_test_modules_share_code_only_through_fixtures(self):
        """A test module is never imported: helpers that several tests need live in tests/fixtures/."""
        offenders = []
        for path in python_files():
            tree = ast.parse(path.read_text(encoding='utf-8'))
            for node in ast.walk(tree):
                names = [a.name for a in node.names] if isinstance(node, ast.Import) else \
                    [node.module or ''] if isinstance(node, ast.ImportFrom) else []
                if isinstance(node, ast.ImportFrom) and node.level:
                    offenders.append(f'{path.relative_to(ROOT).as_posix()}:{node.lineno} relative import')
                for name in names:
                    parts = name.split('.')
                    if parts[0] in CATEGORIES + ('fixtures',) or parts[-1].startswith('test_') \
                            or (parts[0] == 'tests' and parts[1:2] != ['fixtures']):
                        offenders.append(f'{path.relative_to(ROOT).as_posix()}:{node.lineno} imports {name}')
        self.assertEqual(offenders, [])

    def test_unit_tests_mirror_the_source_tree(self):
        """tests/unit/<package>/<sub-package>/ exists only for a source directory of the same name."""
        offenders = []
        for directory in sorted(p for p in (TESTS / 'unit').rglob('*') if p.is_dir() and p.name != '__pycache__'):
            source = ROOT / directory.relative_to(TESTS / 'unit')
            if not source.is_dir():
                offenders.append(f'{directory.relative_to(ROOT).as_posix()} has no source directory {source.relative_to(ROOT).as_posix()}')
        self.assertEqual(offenders, [])
        self.assertTrue((TESTS / 'unit' / 'portal_core' / 'live').is_dir())
