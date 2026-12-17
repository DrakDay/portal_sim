"""Run frontend JavaScript under Node. Node is an optional test dependency: without it these tests are skipped."""
from __future__ import annotations

import json
import shutil
import subprocess
import unittest

from tests.fixtures.repository import ROOT


def run_node(script: str, *args: str, stdin_data: str | None = None):
    """Run `script` with Node from the repository root and return the JSON it prints."""
    node = shutil.which('node')
    if node is None:
        raise unittest.SkipTest('node not on PATH (optional test dependency for viewer JS unit tests)')
    proc = subprocess.run([node, '-e', script, *args], input=stdin_data, capture_output=True, text=True,
                          encoding='utf-8', errors='strict', check=False, cwd=ROOT)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or '').strip()
        raise AssertionError(f'node exited with code {proc.returncode}: {detail}')
    return json.loads(proc.stdout)
