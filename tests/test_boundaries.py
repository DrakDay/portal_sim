"""Boundary checks (docs/ENGINEERING_STANDARDS.md §7): centralised USD paths (whole repo since P3), truth isolation and side-effect-free imports."""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PATH_MODULE = 'sim/scene_builder/authoring/prim_paths.py'
# Isaac-side tools owned by the scene layer.
SCENE_TOOLS = ('tools/audit_scene.py', 'tools/validate_cart.py', 'tools/open_scene.py')
# Entry scripts that still run at import time: validate_cart is an offline one-shot script kept unchanged apart from
# bootstrap/paths.
SCRIPT_ENTRYPOINTS = {'tools/validate_cart.py'}
# Importable without Isaac Sim / pxr; checked by actually importing them.
PURE_MODULES = ('sim.scene_builder.authoring.geometry', 'sim.scene_builder.authoring.prim_paths', 'sim.runtime', 'sim.scene_builder.environment.signatures', 'sim.acquisition.lidar.rtx_attributes',
                'sim.scene_builder.environment.lidar_proxy', 'sim.scene_builder', 'sim.scene_builder.context', 'sim.scene_builder.portal.placement',
                'sim.scene_builder.cart.frozen_asset', 'sim.acquisition.plan', 'portal_core.simulator_cli', 'sim.acquisition.lidar.returns', 'sim.acquisition.render_latency',
                'portal_core.calibration.pinhole', 'portal_core.calibration.presentation', 'portal_core.sensors.rgb',
                'portal_core.sensors.instruments', 'portal_core.live.control', 'portal_core.live.metrics',
                'backend', 'backend.state', 'backend.api.hub', 'backend.app', 'backend.api.server', 'backend.sources.live',
                'backend.sources.replay', 'backend.fusion_worker', 'backend.sim_launcher', 'backend.profile_history',
                'backend.client_config', 'backend.__main__')
GUARDED_ENTRYPOINTS = ('sim/scene.py', 'sim/capture.py', 'sim/live.py', 'tools/audit_scene.py', 'tools/open_scene.py')
ISAAC_PREFIXES = ('isaacsim', 'omni', 'pxr', 'carb')
# Module-level calls allowed in import-safe modules (pure constructors; getLogger only creates the module's logger,
# the form ENGINEERING_STANDARDS §5 prescribes).
PURE_CALLS = {'Path', 'frozenset', 'set', 'dict', 'tuple', 'list', 'compile', 'TypeVar', 'getLogger'}
# Top-level directories that hold no tracked source (generated, local or test data).
NON_SOURCE_DIRS = {'.git', '.claude', 'assets', 'runs', 'preview', 'reports', 'wip', '__pycache__'}
TRUTH_MODULE = 'portal_core.runs.truth'
# Observation side (PROJECT_STRUCTURE §1, ENGINEERING_STANDARDS §4): importing these must not load the truth module.
OBSERVATION_MODULES = ('portal_core', 'portal_core.runs.reader', 'portal_core.live', 'portal_core.sensors.lidar', 'portal_core.config',
                       'fusion.online', 'fusion.decision', 'fusion.projection', 'fusion.voxel_grid',
                       'fusion.lidar.merge', 'fusion.lidar.background', 'fusion.lidar.preprocessing', 'fusion.lidar.motion',
                       'fusion.lidar.accumulation', 'fusion.rgb.frames', 'fusion.rgb.colouring', 'fusion.thermal.frames',
                       'fusion.thermal.mapping', 'fusion.thermal.hotspots', 'fusion.compute.dispatch',
                       'fusion.compute.numpy_kernels',
                       'tools.run_fusion', 'portal_core.calibration.pinhole', 'portal_core.calibration.presentation',
                       'portal_core.sensors.rgb', 'portal_core.sensors.instruments', 'portal_core.sensors.thermal',
                       'portal_core.sensors.image_stream', 'portal_core.live.control', 'portal_core.live.metrics',
                       'backend.state', 'backend.api.hub', 'backend.app', 'backend.api.server', 'backend.sources.live',
                       'backend.sources.replay', 'backend.fusion_worker', 'backend.sim_launcher', 'backend.profile_history',
                       'backend.client_config', 'backend.__main__')
# Code allowed to import the truth module: the truth writer, capture-side labelling, evaluation, the allowlisted
# diagnostic viewer.
TRUTH_IMPORTERS = ('portal_core/runs/writer.py', 'sim/', 'evaluation/', 'tools/pointcloud_view.py')


def scene_layer_files():
    files = sorted(p for p in (ROOT / 'sim').rglob('*.py'))
    return [p.relative_to(ROOT).as_posix() for p in files] + list(SCENE_TOOLS)


def source_files():
    """Every Python source of the repository except tests (test fixtures name prim paths on purpose)."""
    out = []
    for p in sorted(ROOT.rglob('*.py')):
        rel = p.relative_to(ROOT)
        if rel.parts[0] in NON_SOURCE_DIRS | {'tests'} or '__pycache__' in rel.parts:
            continue
        out.append(rel.as_posix())
    return out


def imported_modules(tree, package: str = '') -> set[str]:
    names = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    for n in ast.walk(tree):
        if isinstance(n, ast.ImportFrom):
            base = n.module or ''
            if n.level:
                base = '.'.join(package.split('.')[:len(package.split('.')) - n.level + 1] + ([base] if base else []))
            names.add(base)
            names |= {f'{base}.{a.name}' for a in n.names}
    return names


def docstring_nodes(tree) -> set[int]:
    ids = set()
    for node in [tree] + [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef))]:
        body = getattr(node, 'body', [])
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
            ids.add(id(body[0].value))
    return ids


class UsdPathConventionTests(unittest.TestCase):
    def test_no_world_literals_outside_path_module(self):
        """Whole repository (audit B5): prim paths come from config scene.paths via sim/scene_builder/authoring/prim_paths.py or the truth module."""
        offenders = []
        for rel in source_files():
            if rel == PATH_MODULE:
                continue
            tree = ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'))
            docs = docstring_nodes(tree)
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docs:
                    if node.value.startswith('/World'):
                        offenders.append(f'{rel}:{node.lineno} {node.value!r}')
        self.assertEqual(offenders, [], 'build prim paths through sim/scene_builder/authoring/prim_paths.py (config scene.paths)')
        self.assertIn('evaluation/m1_lidar.py', source_files())
        self.assertIn('tools/pointcloud_view.py', source_files())

    def test_path_module_is_pure_and_matches_schema(self):
        from dataclasses import fields

        from portal_core.config.schema.scene import ScenePaths as SchemaPaths
        from sim.scene_builder.authoring.prim_paths import ScenePaths
        self.assertEqual([f.name for f in fields(ScenePaths)], [f.name for f in fields(SchemaPaths)])
        tree = ast.parse((ROOT / PATH_MODULE).read_text(encoding='utf-8'))
        imported = {a.name.split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        imported |= {n.module.split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
        self.assertFalse(imported & set(ISAAC_PREFIXES), imported)


class TruthIsolationTests(unittest.TestCase):
    def test_only_allowlisted_code_imports_the_truth_module(self):
        offenders = []
        for rel in source_files():
            package = '.'.join(Path(rel).parts[:-1])          # relative imports resolve against the file's directory
            mods = imported_modules(ast.parse((ROOT / rel).read_text(encoding='utf-8-sig')), package)
            if any(m == TRUTH_MODULE or m.startswith(TRUTH_MODULE + '.') for m in mods) and rel != 'portal_core/runs/truth.py':
                if not rel.startswith(TRUTH_IMPORTERS):
                    offenders.append(rel)
        self.assertEqual(offenders, [])

    def test_observation_imports_do_not_load_the_truth_module(self):
        code = '\n'.join([
            'import importlib, sys',
            f'sys.path.insert(0, {str(ROOT)!r})',
            f'for name in {OBSERVATION_MODULES!r}: importlib.import_module(name)',
            f'print({TRUTH_MODULE!r} in sys.modules)',
        ])
        proc = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, cwd=ROOT, timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        self.assertEqual(proc.stdout.strip().splitlines()[-1], 'False')


class GatewayBoundaryTests(unittest.TestCase):
    def test_gateway_and_viewer_never_name_truth_or_the_python_server(self):
        """backend/ reads observations only (ENGINEERING_STANDARDS §4); the frontend talks only to the backend."""
        offenders = []
        for p in sorted((ROOT / 'backend').rglob('*.py')) + sorted((ROOT / 'frontend').rglob('*')):
            if not p.is_file() or '__pycache__' in p.parts:
                continue
            text = p.read_text(encoding='utf-8')
            for needle in ('truth/', 'labels.json', 'portal_core.runs.truth', 'cart_trajectory', '8226', '0.0.0.0'):
                if needle in text:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: {needle}')
            if p.suffix == '.py':
                mods = imported_modules(ast.parse(text), 'backend')
                offenders += [f'{p.name}: imports {m}' for m in mods if m.split('.')[0] in ISAAC_PREFIXES]
        self.assertEqual(offenders, [])

    def test_viewer_has_no_external_resources(self):
        for p in sorted((ROOT / 'frontend').rglob('*')):
            if p.is_file():
                text = p.read_text(encoding='utf-8')
                self.assertNotRegex(text, r'(src|href)=["\']https?://', p.name)
                self.assertNotRegex(text, r'fetch\(["\']https?://', p.name)

    def test_gateway_and_viewer_do_not_compute_fusion_dimensions_or_displacement(self):
        """All fusion quantities (v_est, robust L/W/H, portal bbox, window displacement) come from fusion/."""
        offenders = []
        forbidden_defs = {'cloud_dimensions', 'cart_bbox_portal', '_display_displacement'}
        for p in sorted((ROOT / 'backend').rglob('*.py')):
            if '__pycache__' in p.parts:
                continue
            tree = ast.parse(p.read_text(encoding='utf-8'))
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name in forbidden_defs:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: defines {node.name}')
                if isinstance(node, ast.Attribute) and node.attr == 'percentile':
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: calls .percentile()')
        for p in sorted((ROOT / 'frontend').rglob('*.js')):
            text = p.read_text(encoding='utf-8')
            for needle in ('cloud_dimensions', 'cart_bbox_portal', '_display_displacement', 'percentile'):
                if needle in text:
                    offenders.append(f'{p.relative_to(ROOT).as_posix()}: {needle}')
        self.assertEqual(offenders, [])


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
