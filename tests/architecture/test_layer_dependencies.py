"""The layer graph of docs/PROJECT_STRUCTURE.md, checked on the imports of every source file.

Generation (sim, synth) and inference (fusion) meet only in the contracts of portal_core, so fusion runs on
recorded or real sensor data without the simulator; evaluation is the only consumer of truth; the backend relays.
Imports inside functions count like imports at module level.
"""
from __future__ import annotations

import unittest

from tests.fixtures.source_tree import (ISAAC_PREFIXES, PACKAGES, imported_project_modules, imports_of, module_name,
                                        package_files, source_files)

# package -> the other project packages it may import. tools/ holds entry scripts and may use every package.
ALLOWED = {
    'portal_core': set(),
    'synth': {'portal_core'},
    'fusion': {'portal_core'},
    'evaluation': {'portal_core', 'fusion'},
    'decision': {'portal_core'},
    'orchestration': {'portal_core'},
    'backend': {'portal_core', 'fusion', 'decision', 'orchestration'},
    'sim': {'portal_core', 'synth'},
}
# The simulator's command-line contract: for the entry points and for the backend, which starts the simulator.
SIMULATOR_CLI = 'portal_core.simulator_cli'
SIMULATOR_CLI_USERS = ('sim', 'backend', 'tools')


class LayerDependencies(unittest.TestCase):
    def test_every_package_has_a_rule(self):
        self.assertEqual(set(ALLOWED) | {'tools'}, set(PACKAGES))
        for package in PACKAGES:
            self.assertTrue(package_files(package), f'{package}/ holds no Python source')

    def test_packages_import_only_the_layers_below(self):
        offenders = []
        for package, allowed in ALLOWED.items():
            for rel in package_files(package):
                for name in sorted(imports_of(rel)):
                    top = name.split('.')[0]
                    if top in PACKAGES + ('tests',) and top != package and top not in allowed:
                        offenders.append(f'{rel} imports {name}')
        self.assertEqual(offenders, [])

    def test_inference_does_not_depend_on_the_simulator_command_line(self):
        offenders = [f'{rel} imports {SIMULATOR_CLI}' for rel in source_files()
                     if rel.split('/')[0] not in SIMULATOR_CLI_USERS and rel != 'portal_core/simulator_cli.py'
                     and any(name == SIMULATOR_CLI or name.startswith(SIMULATOR_CLI + '.') for name in imports_of(rel))]
        self.assertEqual(offenders, [])

    def test_isaac_is_imported_only_by_sim_and_tools(self):
        offenders = [f'{rel} imports {name}' for rel in source_files() if rel.split('/')[0] not in ('sim', 'tools')
                     for name in sorted(imports_of(rel)) if name.split('.')[0] in ISAAC_PREFIXES]
        self.assertEqual(offenders, [])

    def test_no_import_cycles(self):
        """No group of modules imports each other, not even through imports inside functions.

        An edge is the module a statement names (`from a.b import c` is a.b.c when that is a module, else a.b);
        the implicit import of parent packages is not an edge.
        """
        modules = {module_name(rel): rel for rel in source_files()}
        graph = {name: imported_project_modules(rel, set(modules)) - {name} for name, rel in modules.items()}
        self.assertGreater(sum(len(targets) for targets in graph.values()), 300)       # the graph is not empty
        self.assertEqual(strongly_connected(graph), [])


def strongly_connected(graph: dict[str, set[str]]) -> list[list[str]]:
    """Groups of more than one node that can all reach each other (Tarjan, iterative)."""
    index, low, on_stack, stack, groups = {}, {}, set(), [], []
    for root in sorted(graph):
        if root in index:
            continue
        work = [(root, iter(sorted(graph[root])))]
        index[root] = low[root] = len(index)
        stack.append(root)
        on_stack.add(root)
        while work:
            node, successors = work[-1]
            advanced = False
            for nxt in successors:
                if nxt not in index:
                    index[nxt] = low[nxt] = len(index)
                    stack.append(nxt)
                    on_stack.add(nxt)
                    work.append((nxt, iter(sorted(graph.get(nxt, ())))))
                    advanced = True
                    break
                if nxt in on_stack:
                    low[node] = min(low[node], index[nxt])
            if advanced:
                continue
            work.pop()
            if work:
                low[work[-1][0]] = min(low[work[-1][0]], low[node])
            if low[node] == index[node]:
                group = []
                while True:
                    member = stack.pop()
                    on_stack.discard(member)
                    group.append(member)
                    if member == node:
                        break
                if len(group) > 1:
                    groups.append(sorted(group))
    return sorted(groups)


class CycleDetection(unittest.TestCase):
    """The check above reports nothing today; these show that it would."""

    def test_finds_a_cycle_and_ignores_a_chain(self):
        self.assertEqual(strongly_connected({'a': {'b'}, 'b': {'c'}, 'c': set()}), [])
        self.assertEqual(strongly_connected({'a': {'b'}, 'b': {'c'}, 'c': {'a'}, 'd': {'a'}}), [['a', 'b', 'c']])
        self.assertEqual(strongly_connected({'a': {'b'}, 'b': {'a'}, 'c': {'d'}, 'd': {'c'}}), [['a', 'b'], ['c', 'd']])
