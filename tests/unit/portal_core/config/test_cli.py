"""portal_core/config/cli.py: the --output-root flag, declared once.

Eight entry points each declared this flag and rebuilt the same override by hand before 2026-12-20, and they
disagreed on the edge cases: `if a.output_root` in four of them, `if a.output_root is not None` in two, and
required in two more. These tests pin the single answer, and that every entry point now uses it.
"""
from __future__ import annotations

import argparse
import ast
import unittest
from pathlib import Path

from portal_core.config.cli import add_output_root, output_root_overrides
from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import source_files


class Overrides(unittest.TestCase):
    def test_no_value_leaves_the_base_untouched(self):
        self.assertIsNone(output_root_overrides(None))
        base = {'fusion': {'compute': {'backend': 'numpy'}}}
        self.assertIs(output_root_overrides(None, base), base)

    def test_a_value_lands_under_runtime_output_root(self):
        self.assertEqual(output_root_overrides('/tmp/out'), {'runtime': {'output_root': '/tmp/out'}})

    def test_a_path_is_passed_on_as_a_string(self):
        """Two callers passed type=Path; the config layer reads a string."""
        got = output_root_overrides(Path('out') / 'x')
        self.assertIsInstance(got['runtime']['output_root'], str)

    def test_it_merges_instead_of_replacing_a_sibling_section(self):
        """tools/run_fusion.py also sets runtime.live; clobbering it would drop the connect timeout."""
        base = {'runtime': {'live': {'fusion_connect_timeout_s': 5.0}}, 'fusion': {'x': 1}}
        got = output_root_overrides('/tmp/out', base)
        self.assertEqual(got['runtime'], {'live': {'fusion_connect_timeout_s': 5.0}, 'output_root': '/tmp/out'})
        self.assertEqual(got['fusion'], {'x': 1})
        self.assertNotIn('output_root', base['runtime'], 'the caller\'s own dict must not be mutated')

    def test_an_empty_string_is_a_value_the_user_typed(self):
        """`if a.output_root` treated --output-root '' as absent and silently used the configured root."""
        self.assertEqual(output_root_overrides(''), {'runtime': {'output_root': ''}})


class Flag(unittest.TestCase):
    def test_it_is_optional_by_default_and_required_on_request(self):
        ap = argparse.ArgumentParser()
        add_output_root(ap)
        self.assertIsNone(ap.parse_args([]).output_root)
        self.assertEqual(ap.parse_args(['--output-root', 'x']).output_root, 'x')

        req = argparse.ArgumentParser()
        add_output_root(req, required=True)
        with self.assertRaises(SystemExit):
            req.parse_args([])

    def test_a_type_is_honoured(self):
        ap = argparse.ArgumentParser()
        add_output_root(ap, type=Path)
        self.assertEqual(ap.parse_args(['--output-root', 'out']).output_root, Path('out'))


class EveryEntryPointUsesIt(unittest.TestCase):
    """Derived, so a new entry point that hand-rolls the flag is caught rather than quietly joining the eight."""

    def declaring_files(self) -> list[str]:
        """Files that DECLARE the flag on a parser. Passing it on a subprocess command line, as
        tools/thermal_batch.py does when it starts sim/capture.py, is not a declaration."""
        out = []
        for rel in source_files():
            if rel == 'portal_core/config/cli.py':
                continue
            tree = ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'))
            for node in ast.walk(tree):
                if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                        and node.func.attr == 'add_argument' and node.args
                        and isinstance(node.args[0], ast.Constant)
                        and node.args[0].value == '--output-root'):
                    out.append(rel)
                    break
        return out

    def test_nothing_declares_the_flag_by_hand_any_more(self):
        self.assertEqual(self.declaring_files(), [],
                         'declare --output-root with portal_core.config.cli.add_output_root')

    def test_nothing_hand_builds_the_override_any_more(self):
        offenders = []
        for rel in source_files():
            if rel == 'portal_core/config/cli.py':
                continue
            source = (ROOT / rel).read_text(encoding='utf-8-sig')
            if "'output_root':" in source and 'output_root_overrides' not in source:
                offenders.append(rel)
        self.assertEqual(offenders, [],
                         'build the override with portal_core.config.cli.output_root_overrides')

    def test_the_helper_is_actually_reached_from_several_layers(self):
        users = [rel for rel in source_files()
                 if 'portal_core.config.cli' in (ROOT / rel).read_text(encoding='utf-8-sig')]
        self.assertGreaterEqual(len(users), 6, f'expected the eight former copies to use it: {users}')
        self.assertTrue(any(u.startswith('tools/') for u in users))
        self.assertTrue(any(u.startswith('evaluation/') for u in users))


if __name__ == '__main__':
    unittest.main()
