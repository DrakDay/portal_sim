"""Names a module reads but never binds: a pure-AST stand-in for pyflakes, which is not installed.

Isaac Sim's bundled Python has no linter, so a name that only exists on a path requiring PhysX and a real
articulation is never evaluated by the test suite. On 2026-12-20 that cost a full L2 acceptance run: Commit
c6e006d moved `collider_faces` from a local of MissionPhase._start() onto PhysicsLifecycle and updated the
log line beside it but not the return statement twelve lines further down, so every robot dispatch died with

    NameError: name 'collider_faces' is not defined

The analyser below reads each file's scopes directly. For every function it treats as visible: its
parameters, every name stored in it (but not in a nested function), the names of enclosing functions,
module-level names and the builtins -- anything else read there is reported. It also reports a name read
before a function-local assignment when the same name is a module-level import, the shadowing mistake that
broke tools/audit_scene.py during the 2026-12-17 restructure.

Promoted from wip/explore/refactor/undefined_names.py, where it was written for that restructure and then
left outside the suite -- which is why it was not running when the regression above landed.
"""

import ast
import builtins

BUILTINS = set(dir(builtins)) | {'__file__', '__name__', '__doc__', '__package__', '__spec__', '__builtins__'}


def stores(node, *, top: bool):
    """Names bound directly in this scope (function or module)."""
    out = set()
    stack = list(ast.iter_child_nodes(node))
    while stack:
        n = stack.pop()
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            out.add(n.name)
            if isinstance(n, ast.ClassDef) and top is not None:
                stack += [c for c in n.body if isinstance(c, (ast.Assign, ast.AnnAssign))]
            for d in n.decorator_list:
                stack.append(d)
            continue
        if isinstance(n, ast.Lambda):
            continue
        if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store, ast.Del)):
            out.add(n.id)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            for a in n.names:
                out.add((a.asname or a.name).split('.')[0])
        elif isinstance(n, ast.ExceptHandler) and n.name:
            out.add(n.name)
        elif isinstance(n, (ast.Global, ast.Nonlocal)):
            out.update(n.names)
        elif isinstance(n, ast.MatchAs) and n.name:
            out.add(n.name)
        stack += list(ast.iter_child_nodes(n))
    return out


def params(fn):
    a = fn.args
    names = [x.arg for x in a.posonlyargs + a.args + a.kwonlyargs]
    if a.vararg:
        names.append(a.vararg.arg)
    if a.kwarg:
        names.append(a.kwarg.arg)
    return set(names)


def check(path: str, tree) -> list[str]:
    problems = []
    module_names = stores(tree, top=True)
    imported = set()
    for n in tree.body:
        if isinstance(n, (ast.Import, ast.ImportFrom)):
            imported |= {(a.asname or a.name).split('.')[0] for a in n.names}

    def visit(node, visible, class_names=frozenset()):
        for child in ast.iter_child_nodes(node):
            if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
                local = params(child) | (stores(child, top=False) if not isinstance(child, ast.Lambda) else set())
                inner = visible | local
                if not isinstance(child, ast.Lambda):
                    shadowed = (local - params(child)) & imported
                    for name in shadowed:              # read before the local assignment?
                        first_store = min((n.lineno for n in ast.walk(child) if isinstance(n, ast.Name) and n.id == name
                                           and isinstance(n.ctx, ast.Store)), default=None)
                        first_load = min((n.lineno for n in ast.walk(child) if isinstance(n, ast.Name) and n.id == name
                                          and isinstance(n.ctx, ast.Load)), default=None)
                        if first_store and first_load and first_load < first_store:
                            problems.append(f'{path}:{first_load}: {name} is read before its local assignment (line '
                                            f'{first_store}) and shadows a module-level import')
                    for d in child.decorator_list + child.args.defaults + [x for x in child.args.kw_defaults if x]:
                        visit_expr(d, visible | class_names)
                    for stmt in child.body:
                        visit_stmt(stmt, inner)
                else:
                    visit_expr(child.body, inner)
            elif isinstance(child, ast.ClassDef):
                names = visible | stores(child, top=None) | {n.id for b in child.body for n in ast.walk(b)
                                                              if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
                for b in child.bases + child.decorator_list:
                    visit_expr(b, visible)
                for stmt in child.body:
                    if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                        visit(ast.Module(body=[stmt], type_ignores=[]), visible, frozenset(names))
                    else:
                        visit_stmt(stmt, names)
            else:
                visit_node(child, visible)

    def visit_stmt(stmt, visible):
        visit(ast.Module(body=[stmt], type_ignores=[]), visible)

    def visit_expr(expr, visible):
        visit_node(expr, visible)

    def visit_node(node, visible):
        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load) and node.id not in visible:
            problems.append(f'{path}:{node.lineno}: {node.id}')
        if isinstance(node, (ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)):
            extra = {n.id for g in node.generators for n in ast.walk(g.target) if isinstance(n, ast.Name)}
            extra |= {n.id for n in ast.walk(node) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
            visit(node, visible | extra)
            return
        visit(node, visible)

    visit(tree, BUILTINS | module_names)
    return problems
