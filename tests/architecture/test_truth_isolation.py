"""Truth stays on the generation and evaluation side: fusion, the backend and the observation readers never
import it, load it or name its files, and they do not read generation-only data either.
"""
from __future__ import annotations

import subprocess
import sys
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import imports_of, module_name, package_files, parse, source_files, string_constants

TRUTH_MODULE = 'portal_core.runs.truth'
# Code allowed to import the truth module: the truth writer, capture-side labelling, evaluation, the allowlisted
# diagnostic viewer.
TRUTH_IMPORTERS = ('portal_core/runs/writer.py', 'sim/', 'evaluation/', 'tools/pointcloud_view.py')
# Observation side (PROJECT_STRUCTURE §1): every module of these packages, and the fusion
# entry script. Importing them must not load the truth module.
OBSERVATION_PACKAGES = ('portal_core', 'fusion', 'decision', 'orchestration', 'backend')
OBSERVATION_SCRIPTS = ('tools.run_fusion',)
# Not imported by that check: the truth module itself, and the GPU kernels, which need NVIDIA Warp.
NOT_IMPORTED = {TRUTH_MODULE, 'fusion.compute.warp_kernels'}
# The generation-side half of the run layout: the only modules of portal_core that name files under truth/.
TRUTH_FILE_MODULES = ('portal_core/runs/writer.py', 'portal_core/runs/truth.py')


def observation_modules() -> list[str]:
    names = {module_name(rel) for package in OBSERVATION_PACKAGES for rel in package_files(package)}
    return sorted(names - NOT_IMPORTED) + list(OBSERVATION_SCRIPTS)


class TruthIsolationTests(unittest.TestCase):
    def test_only_allowlisted_code_imports_the_truth_module(self):
        offenders = []
        for rel in source_files():
            mods = imports_of(rel)
            if any(m == TRUTH_MODULE or m.startswith(TRUTH_MODULE + '.') for m in mods) and rel != 'portal_core/runs/truth.py':
                if not rel.startswith(TRUTH_IMPORTERS):
                    offenders.append(rel)
        self.assertEqual(offenders, [])

    def test_observation_imports_do_not_load_the_truth_module(self):
        modules = observation_modules()
        for expected in ('portal_core.runs.reader', 'fusion.online', 'fusion.thermal.hotspots', 'backend.fusion_worker'):
            self.assertIn(expected, modules)
        code = '\n'.join([
            'import importlib, sys',
            f'sys.path.insert(0, {str(ROOT)!r})',
            f'for name in {modules!r}: importlib.import_module(name)',
            f'print({TRUTH_MODULE!r} in sys.modules)',
        ])
        proc = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, cwd=ROOT, timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        self.assertEqual(proc.stdout.strip().splitlines()[-1], 'False')

    def test_observation_code_never_names_truth_files(self):
        """portal_core (apart from the truth writer and the truth module) and fusion hold no path into truth/."""
        offenders = []
        for package in ('portal_core', 'fusion'):
            for rel in package_files(package):
                if rel in TRUTH_FILE_MODULES:
                    continue
                for line, value in string_constants(parse(rel)):
                    text = value.replace('\\', '/')
                    if value == 'truth' or 'truth/' in text or 'labels.json' in text:
                        offenders.append(f'{rel}:{line} {value!r}')
        self.assertEqual(offenders, [])
        self.assertTrue(all((ROOT / rel).is_file() for rel in TRUTH_FILE_MODULES))


class GenerationTemperatures(unittest.TestCase):
    """config/sensors/temperatures.yaml and sounds.yaml describe what the synthesis generates; inference must measure
    it, not read it."""

    def test_fusion_and_gateway_never_read_generation_temperatures(self):
        offenders = []
        for package in ('fusion', 'backend'):
            for rel in package_files(package):
                tree = parse(rel)
                for line, value in string_constants(tree):
                    if value in ('temperatures', 'temperatures.yaml', 'sounds', 'sounds.yaml'):
                        offenders.append(f'{rel}:{line} {value!r}')
                offenders += [f'{rel} reads .{node}' for node in _attributes(tree) if node in ('temperatures', 'sounds')]
                offenders += [f'{rel} imports {name}' for name in sorted(imports_of(rel)) if name.split('.')[0] == 'synth']
        self.assertEqual(offenders, [])


def _attributes(tree) -> list[str]:
    import ast
    return [node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)]
