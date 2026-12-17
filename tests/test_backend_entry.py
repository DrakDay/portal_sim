"""Command-line entry of the web backend: `python -m backend`, and the former name `python -m gateway` kept as an alias."""
from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OPTIONS = ('--live', '--replay', '--rate', '--background', '--no-fusion', '--port', '--profile')


def run_module(name: str, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, '-m', name, *args], cwd=ROOT, capture_output=True, text=True, encoding='utf-8',
                          errors='replace', timeout=120)


class BackendEntry(unittest.TestCase):
    def test_help_lists_every_option(self):
        proc = run_module('backend', '--help')
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        for option in OPTIONS:
            self.assertIn(option, proc.stdout)

    def test_a_source_is_required(self):
        proc = run_module('backend')
        self.assertEqual(proc.returncode, 2)                         # argparse usage error, before anything starts
        self.assertIn('--live', proc.stderr)

    def test_former_command_still_starts_the_backend_and_says_so(self):
        old, new = run_module('gateway', '--help'), run_module('backend', '--help')
        self.assertEqual(old.returncode, 0, old.stderr[-2000:])
        self.assertIn('deprecated alias', old.stdout + old.stderr)
        self.assertIn('python -m backend', old.stdout + old.stderr)
        self.assertEqual(old.stdout[old.stdout.index('usage:'):], new.stdout[new.stdout.index('usage:'):])


if __name__ == '__main__':
    unittest.main()
