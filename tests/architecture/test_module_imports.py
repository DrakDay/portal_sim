"""Every module of the repository still imports, and its names still mean what they say.

The modules that only run inside Isaac Sim have no other automated check: they cannot be imported here, and
tools/ has almost no tests. A rename therefore used to break them silently -- on 2026-12-17 the restructure left
tools/audit_scene.py raising AttributeError on its first line of work, with the whole suite green. The checks
below close the two gaps that caused it:

  * IsaacOnlyModules imports each of them in a subprocess with isaacsim, omni, carb, pxr and warp replaced by
    stubs, so a moved or misspelled *project* import fails here instead of in front of the GPU. It says nothing
    about whether the Isaac API itself is used correctly: only a real run shows that.
  * ShadowedImports finds a local variable that hides a module of the same name, which is what actually broke
    audit_scene after sim/gs_edit.py became sim/scene_builder/environment/gaussians.py.
"""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import tempfile
import unittest

from tests.fixtures.repository import ROOT
from tests.fixtures.source_tree import PURE_SIM_MODULES, module_name, package_files, parse, source_files

# Entry points that parse their arguments before starting Isaac Sim: --help must work without it.
ENTRY_POINTS = ('sim/scene.py', 'sim/capture.py', 'sim/live.py', 'tools/run_fusion.py', 'tools/pointcloud_view.py',
                'tools/bench_fusion.py', 'tools/profile_report.py', 'tools/check_render_latency.py',
                'tools/thermal_batch.py', 'tools/export_colour_reference.py', 'tools/validate_cart.py',
                'tools/sim_probe.py')
# Scripts that run at import time. Empty since 2026-12-20: validate_cart.py was the last one, and it now
# parses arguments and starts Isaac inside main(), so importing it starts nothing.
RUNS_AT_IMPORT: set[str] = set()
# Modules whose import must keep working although they need Isaac Sim, Kit, USD or Warp at run time.
EXTRA_ISAAC_ONLY = ('fusion.compute.warp_kernels',)

STUB_IMPORT = r'''
import importlib, importlib.abc, importlib.machinery, json, sys, types, traceback

ROOTS = {'isaacsim', 'omni', 'carb', 'pxr', 'warp'}


class Stub(types.ModuleType):
    """Stands in for an Isaac Sim module: any attribute is another stub, and any call returns one."""

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        child = Stub(f'{self.__name__}.{name}')
        setattr(self, name, child)
        return child

    def __call__(self, *args, **kwargs):
        return Stub(f'{self.__name__}()')

    def __mro_entries__(self, bases):
        return (object,)                              # `class Writer(rep.Writer)`: a stub used as a base class


class Loader(importlib.abc.Loader):
    def create_module(self, spec):
        return Stub(spec.name)

    def exec_module(self, module):
        pass


class Finder(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] not in ROOTS:
            return None
        spec = importlib.machinery.ModuleSpec(fullname, Loader())
        spec.submodule_search_locations = []          # a package, so submodules resolve to stubs as well
        return spec


sys.path.insert(0, sys.argv[1])
sys.meta_path.insert(0, Finder())
failed = {}
for name in json.loads(sys.argv[2]):
    try:
        importlib.import_module(name)
    except Exception:
        failed[name] = traceback.format_exc(limit=4).strip().split('\n')[-1]
print(json.dumps(failed))
'''


def isaac_only_modules() -> list[str]:
    """Every module of sim/ and tools/ that is not known to import without Isaac Sim."""
    free = set(PURE_SIM_MODULES)
    out = []
    for rel in package_files('sim') + package_files('tools'):
        if rel in RUNS_AT_IMPORT or rel.endswith('__init__.py'):
            continue
        name = module_name(rel)
        if name not in free and name not in {module_name(e) for e in ENTRY_POINTS}:
            out.append(name)
    return sorted(set(out) | set(EXTRA_ISAAC_ONLY))


class IsaacOnlyModules(unittest.TestCase):
    def test_the_set_is_the_complement_of_the_isaac_free_one(self):
        names = isaac_only_modules()
        for expected in ('sim.acquisition.session', 'sim.acquisition.rgb', 'sim.acquisition.thermal',
                         'sim.acquisition.lidar.raycast', 'sim.liveview.session', 'sim.scene_builder.build',
                         'sim.scene_builder.cart.refinement', 'sim.scene_builder.environment.gaussians',
                         'tools.audit_scene', 'tools.open_scene'):
            self.assertIn(expected, names)
        for free in PURE_SIM_MODULES:
            self.assertNotIn(free, names)
        self.assertGreaterEqual(len(names), 20)

    def test_every_isaac_only_module_imports_against_stubs(self):
        names = isaac_only_modules()
        proc = subprocess.run([sys.executable, '-c', STUB_IMPORT, str(ROOT), json.dumps(names)],
                              capture_output=True, text=True, cwd=ROOT, timeout=300)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        failed = json.loads(proc.stdout.strip().splitlines()[-1])
        self.assertEqual(failed, {}, f'{len(failed)} of {len(names)} modules did not import')

    def test_entry_points_print_usage_without_isaac(self):
        """--help must be answered by argparse, before any module starts Isaac Sim or opens the stage.

        Run from a directory that is NOT the repository root, because that is how a user starts these:
        `python E:\work\portal_sim\sim\capture.py --help` from wherever they happen to be. With cwd=ROOT
        the root is on sys.path already, so a script that imports the project above its own path guard still
        passed -- which is exactly how sim/capture.py and sim/live.py were broken on 2026-12-20 and not caught.
        """
        offenders = []
        with tempfile.TemporaryDirectory() as elsewhere:
            for rel in ENTRY_POINTS:
                proc = subprocess.run([sys.executable, str(ROOT / rel), '--help'], capture_output=True,
                                      text=True, cwd=elsewhere, timeout=180, encoding='utf-8', errors='replace')
                if proc.returncode != 0 or 'usage:' not in proc.stdout:
                    offenders.append(f'{rel}: exit {proc.returncode}, {(proc.stderr or proc.stdout)[-300:]}')
        self.assertEqual(offenders, [])


def local_assignments(fn: ast.AST) -> dict[str, int]:
    """Names assigned directly in this function body (not in a nested function), and the first line."""
    out: dict[str, int] = {}
    stack = list(fn.body)
    while stack:
        n = stack.pop()
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Lambda)):
            continue
        if isinstance(n, (ast.Import, ast.ImportFrom)):
            continue                                   # a local import is the module itself, not a shadow
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name) \
                and isinstance(n.value, ast.Attribute) and n.value.attr == n.targets[0].id:
            continue                                   # `np = self.np`: a local alias of the same module
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store):
            out[n.id] = min(out.get(n.id, n.lineno), n.lineno)
        stack += list(ast.iter_child_nodes(n))
    return out


def shadowed_imports(rel: str) -> list[str]:
    """Locals that hide an imported name of the same module and are then used with attribute access."""
    tree = parse(rel)
    imports: dict[str, int] = {}
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for a in node.names:
                imports.setdefault((a.asname or a.name).split('.')[0], node.lineno)
    found = []
    for fn in [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]:
        for name, line in sorted(local_assignments(fn).items()):
            if name not in imports:
                continue
            used = [n.lineno for n in ast.walk(fn)
                    if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == name]
            if used:
                found.append(f'{rel}:{line}: local `{name}` in {fn.name}() hides the import at line '
                             f'{imports[name]}, which is used as a module at {used}')
    return found


class ShadowedImports(unittest.TestCase):
    def test_no_local_variable_hides_an_imported_module(self):
        offenders = [problem for rel in source_files() for problem in shadowed_imports(rel)]
        self.assertEqual(offenders, [])

    def test_the_check_reports_the_bug_it_was_written_for(self):
        """tools/audit_scene.py of 2026-12-17: `gaussians = lab['source']['gaussians']` hid the module."""
        source = '\n'.join([
            'from sim.scene_builder.environment import gaussians',
            'def audit(lab, source_dir):',
            "    gaussians = lab['source']['gaussians']",
            '    return gaussians.sha256(source_dir / gaussians)',
        ])
        path = ROOT / 'wip' / 'shadowed_import_probe.py'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(source, encoding='utf-8', newline='\n')
        self.addCleanup(path.unlink)
        found = shadowed_imports('wip/shadowed_import_probe.py')
        self.assertEqual(len(found), 1, found)
        self.assertIn('local `gaussians` in audit() hides the import', found[0])
