"""Isaac Sim, Kit and USD are needed only by sim/ and tools/; everything else imports without them, and the modules
that do need them start nothing when they are imported.
"""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import ISAAC_PREFIXES, module_name, package_files, parse

# Every module of these packages is imported by the check below. The GPU kernels need NVIDIA Warp and are left out.
PURE_PACKAGES = ('portal_core', 'fusion', 'evaluation', 'backend', 'gateway', 'synth')
NEEDS_WARP = {'fusion.compute.warp_kernels'}
# The parts of sim/ that run without Isaac Sim, Kit or USD; the unit tests of tests/unit/sim/ rely on it.
PURE_SIM_MODULES = ('sim.runtime', 'sim.scene_builder', 'sim.scene_builder.context',
                    'sim.scene_builder.authoring.geometry', 'sim.scene_builder.authoring.prim_paths',
                    'sim.scene_builder.environment.signatures', 'sim.scene_builder.environment.lidar_proxy',
                    'sim.scene_builder.portal.placement', 'sim.scene_builder.cart.frozen_asset',
                    'sim.acquisition.plan', 'sim.acquisition.render_latency', 'sim.acquisition.lidar.returns',
                    'sim.acquisition.lidar.rtx_attributes')
# Entry points that start Isaac Sim only when run, never when imported.
GUARDED_ENTRYPOINTS = ('sim/scene.py', 'sim/capture.py', 'sim/live.py', 'tools/audit_scene.py', 'tools/open_scene.py')
# Isaac-side tools owned by the scene layer.
SCENE_TOOLS = ('tools/audit_scene.py', 'tools/validate_cart.py', 'tools/open_scene.py')
# Entry scripts that still run at import time: validate_cart is an offline one-shot script.
SCRIPT_ENTRYPOINTS = {'tools/validate_cart.py'}
# Module-level calls allowed in import-safe modules (pure constructors; getLogger only creates the module's logger,
# the form ENGINEERING_STANDARDS §5 prescribes).
PURE_CALLS = {'Path', 'frozenset', 'set', 'dict', 'tuple', 'list', 'compile', 'TypeVar', 'getLogger'}


def pure_modules() -> list[str]:
    names = {module_name(rel) for package in PURE_PACKAGES for rel in package_files(package)}
    return sorted(names - NEEDS_WARP) + list(PURE_SIM_MODULES)


def scene_layer_files() -> list[str]:
    return package_files('sim') + list(SCENE_TOOLS)


class SideEffectFreeImportTests(unittest.TestCase):
    def test_importing_scene_layer_starts_no_isaac(self):
        """Pure modules and guarded entry points import without loading Isaac Sim, Kit or USD."""
        modules = pure_modules()
        for expected in ('portal_core.config.loader', 'fusion.online', 'backend.__main__', 'evaluation.m1_lidar'):
            self.assertIn(expected, modules)
        code = '\n'.join([
            'import importlib, importlib.util, json, sys',
            f'sys.path.insert(0, {str(ROOT)!r})',
            f'for name in {modules!r}: importlib.import_module(name)',
            f'for k, rel in enumerate({GUARDED_ENTRYPOINTS!r}):',
            f'    spec = importlib.util.spec_from_file_location(f"entry_{{k}}", {str(ROOT)!r} + "/" + rel)',
            '    spec.loader.exec_module(importlib.util.module_from_spec(spec))',
            f'print(json.dumps(sorted(m for m in sys.modules if m.split(".")[0] in {ISAAC_PREFIXES!r})))',
        ])
        proc = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, cwd=ROOT, timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        self.assertEqual(json.loads(proc.stdout.strip().splitlines()[-1]), [])

    def test_usd_modules_have_no_module_level_side_effects(self):
        """Modules that need pxr cannot be imported here; their top level may only define things."""
        def allowed(stmt) -> bool:
            if isinstance(stmt, (ast.Import, ast.ImportFrom, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                return True
            if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Constant):
                return True                                    # docstring
            if isinstance(stmt, ast.If):
                test = ast.unparse(stmt.test)
                if test == "__name__ == '__main__'":
                    return True
                if test == '__package__':                       # dual package / path imports
                    return all(isinstance(s, (ast.Import, ast.ImportFrom)) for s in stmt.body + stmt.orelse)
                return False
            if isinstance(stmt, (ast.Assign, ast.AnnAssign)):
                calls = [n for n in ast.walk(stmt) if isinstance(n, ast.Call)]
                names = {c.func.id if isinstance(c.func, ast.Name) else c.func.attr if isinstance(c.func, ast.Attribute) else ''
                         for c in calls}
                # Path(__file__).resolve().parents[1] style chains are pure.
                return names <= PURE_CALLS | {'resolve', 'parent', 'parents'}
            return False

        offenders = []
        for rel in scene_layer_files():
            if rel in SCRIPT_ENTRYPOINTS:
                continue
            offenders += [f'{rel}:{s.lineno} {ast.unparse(s)[:80]}' for s in parse(rel).body if not allowed(s)]
        self.assertEqual(offenders, [])
