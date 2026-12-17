"""backend/__main__.py: the command line of `python -m backend`."""
from __future__ import annotations

import subprocess
import sys
import unittest

from tests.fixtures.repository import ROOT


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
