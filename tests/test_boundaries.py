"""P2 boundary checks (docs/ENGINEERING_STANDARDS.md §7): centralised USD paths and side-effect-free imports."""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PATH_MODULE = 'sim/usd_paths.py'
# Isaac-side tools owned by the scene layer. fusion/, evaluation/ and tools/pointcloud_view.py, run_fusion.py keep
# their '/World' class tables until P3 (audit B5) and are outside this check.
SCENE_TOOLS = ('tools/audit_scene.py', 'tools/validate_cart.py', 'tools/open_scene.py')
# Entry scripts that still run at import time: capture's CaptureSession split is P3 (audit A4/A5);
# validate_cart is an offline one-shot script kept unchanged apart from bootstrap/paths.
SCRIPT_ENTRYPOINTS = {'sim/capture.py', 'tools/validate_cart.py'}
# Importable without Isaac Sim / pxr; checked by actually importing them.
PURE_MODULES = ('sim.geometry', 'sim.usd_paths', 'sim.runtime', 'sim.asset_signatures', 'sim.lidar_settings',
                'sim.room_proxy', 'sim.scene', 'sim.scene.context', 'sim.scene.placement',
                'sim.scene.cart_sources')
GUARDED_ENTRYPOINTS = ('sim/scene.py', 'tools/audit_scene.py', 'tools/open_scene.py')
ISAAC_PREFIXES = ('isaacsim', 'omni', 'pxr', 'carb')
# Module-level calls allowed in import-safe modules (pure constructors).
PURE_CALLS = {'Path', 'frozenset', 'set', 'dict', 'tuple', 'list', 'compile', 'TypeVar'}


def scene_layer_files():
    files = sorted(p for p in (ROOT / 'sim').rglob('*.py'))
    return [p.relative_to(ROOT).as_posix() for p in files] + list(SCENE_TOOLS)


def docstring_nodes(tree) -> set[int]:
    ids = set()
    for node in [tree] + [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef))]:
        body = getattr(node, 'body', [])
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
            ids.add(id(body[0].value))
    return ids


class UsdPathConventionTests(unittest.TestCase):
    def test_no_world_literals_outside_path_module(self):
        offenders = []
        for rel in scene_layer_files():
            if rel == PATH_MODULE:
                continue
            tree = ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'))
            docs = docstring_nodes(tree)
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docs:
                    if node.value.startswith('/World'):
                        offenders.append(f'{rel}:{node.lineno} {node.value!r}')
        self.assertEqual(offenders, [], 'build prim paths through sim/usd_paths.py (config scene.paths)')

    def test_path_module_is_pure_and_matches_schema(self):
        from dataclasses import fields

        from portal_core.config_schema import ScenePaths as SchemaPaths
        from sim.usd_paths import ScenePaths
        self.assertEqual([f.name for f in fields(ScenePaths)], [f.name for f in fields(SchemaPaths)])
        tree = ast.parse((ROOT / PATH_MODULE).read_text(encoding='utf-8'))
        imported = {a.name.split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        imported |= {n.module.split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
        self.assertFalse(imported & set(ISAAC_PREFIXES), imported)


class SideEffectFreeImportTests(unittest.TestCase):
    def test_importing_scene_layer_starts_no_isaac(self):
        """Pure modules and guarded entry points import without loading Isaac Sim, Kit or USD."""
        code = '\n'.join([
            'import importlib, importlib.util, json, sys',
            f'sys.path.insert(0, {str(ROOT)!r})',
            f'for name in {PURE_MODULES!r}: importlib.import_module(name)',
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
            tree = ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'))
            offenders += [f'{rel}:{s.lineno} {ast.unparse(s)[:80]}' for s in tree.body if not allowed(s)]
        self.assertEqual(offenders, [])


if __name__ == '__main__':
    unittest.main()
