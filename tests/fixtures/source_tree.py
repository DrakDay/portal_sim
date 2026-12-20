"""The Python sources of the repository, for the architecture tests."""
from __future__ import annotations

import ast
from pathlib import Path

from tests.fixtures.repository import ROOT

# Top-level directories that hold no tracked source (generated, local or test data).
NON_SOURCE_DIRS = {'.git', '.claude', 'assets', 'runs', 'preview', 'reports', 'wip', '__pycache__'}
ISAAC_PREFIXES = ('isaacsim', 'omni', 'pxr', 'carb')
# The importable packages of the product. tools/ holds entry scripts.
PACKAGES = ('portal_core', 'fusion', 'evaluation', 'backend', 'sim', 'synth', 'tools')

# The parts of sim/ that run without Isaac Sim, Kit or USD; the unit tests of tests/unit/sim/ rely on it, and the
# Isaac-only set (everything else in sim/ and tools/) is its complement.
PURE_SIM_MODULES = ('sim.runtime', 'sim.scene_builder', 'sim.scene_builder.context',
                    'sim.scene_builder.authoring.geometry', 'sim.scene_builder.authoring.prim_paths',
                    'sim.scene_builder.environment.signatures',
                    'sim.scene_builder.portal.placement', 'sim.scene_builder.cart.frozen_asset',
                    'sim.scene_builder.cart.uv_atlas',
                    'sim.acquisition.camera_common', 'sim.acquisition.payload_accounting',
                    'sim.acquisition.plan', 'sim.acquisition.render_latency', 'sim.acquisition.lidar.returns',
                    'sim.acquisition.lidar.rtx_attributes', 'sim.acquisition.lidar.transforms',
                    'sim.acquisition.lidar.worker', 'sim.liveview.pose_track', 'sim.liveview.recording',
                    'sim.liveview.commands', 'sim.liveview.manifest')


def source_files():
    """Every Python source of the repository except tests (test fixtures name prim paths on purpose)."""
    out = []
    for p in sorted(ROOT.rglob('*.py')):
        rel = p.relative_to(ROOT)
        if rel.parts[0] in NON_SOURCE_DIRS | {'tests'} or '__pycache__' in rel.parts:
            continue
        out.append(rel.as_posix())
    return out


def package_files(package: str) -> list[str]:
    """Every Python file of one top-level package, sub-packages included."""
    return [rel for rel in source_files() if rel.split('/')[0] == package]


def parse(rel: str) -> ast.Module:
    return ast.parse((ROOT / rel).read_text(encoding='utf-8-sig'))


def module_name(rel: str) -> str:
    """Dotted module name of a source file; a package's __init__.py is the package."""
    return rel[:-3].replace('/', '.').removesuffix('.__init__')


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


def imports_of(rel: str) -> set[str]:
    """Dotted names a source file imports, at module level or inside functions; relative imports resolved."""
    return imported_modules(parse(rel), '.'.join(Path(rel).parts[:-1]))


def imported_project_modules(rel: str, modules: set[str]) -> set[str]:
    """The project modules a source file imports. `from a.b import c` is a.b.c when that is a module, else a.b; a
    name that is no module itself counts as the nearest module above it."""
    package = '.'.join(Path(rel).parts[:-1]).split('.')
    out = set()
    for n in ast.walk(parse(rel)):
        if isinstance(n, ast.Import):
            names = [a.name for a in n.names]
        elif isinstance(n, ast.ImportFrom):
            base = n.module or ''
            if n.level:
                base = '.'.join(package[:len(package) - n.level + 1] + ([base] if base else []))
            names = [f'{base}.{a.name}' if f'{base}.{a.name}' in modules else base for a in n.names]
        else:
            continue
        for name in names:
            while name and name not in modules:
                name = name.rpartition('.')[0]
            if name:
                out.add(name)
    return out


def string_constants(tree) -> list[tuple[int, str]]:
    """(line, value) of every string in the code. Docstrings and other bare string statements are not code."""
    bare = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Expr) and isinstance(n.value, ast.Constant)}
    return [(n.lineno, n.value) for n in ast.walk(tree)
            if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in bare]
