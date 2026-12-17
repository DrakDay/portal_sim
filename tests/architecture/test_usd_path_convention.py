"""Prim paths come from config scene.paths through sim/scene_builder/authoring/prim_paths.py (whole repository)."""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import ISAAC_PREFIXES, source_files


PATH_MODULE = 'sim/scene_builder/authoring/prim_paths.py'


def docstring_nodes(tree) -> set[int]:
    ids = set()
    for node in [tree] + [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef))]:
        body = getattr(node, 'body', [])
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
            ids.add(id(body[0].value))
    return ids


class UsdPathConventionTests(unittest.TestCase):
    def test_no_world_literals_outside_path_module(self):
        """Whole repository: prim paths come from config scene.paths via sim/scene_builder/authoring/prim_paths.py or the truth module."""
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
