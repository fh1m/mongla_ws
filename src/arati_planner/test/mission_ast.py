"""Shared AST helpers for the SAUVC mission guards.

These exist so a guard asserts on a mission's ACTUAL call arguments rather than
on its prose. Earlier rounds shipped guards that passed against injected code
because the string they matched survived in an import line or a comment, so
every helper here resolves a real value: a literal, a module-level constant in
the mission, or a name in `competition_config`.

One copy, two test files. A second copy of a lookup is how the geometry table's
host-specific path bug happened.
"""

import ast
import os
from pathlib import Path

from arati_planner.missions import competition_config as CFG

MISSIONS = Path(__file__).resolve().parents[1] / 'arati_planner' / 'missions'
SRC_ROOT = Path(__file__).resolve().parents[2]      # .../src


def tree(name):
    """Parse `missions/<name>.py`."""
    return ast.parse((MISSIONS / f'{name}.py').read_text())


def module_consts(node):
    """Top-level `NAME = <literal>` assignments."""
    out = {}
    for stmt in node.body:
        if isinstance(stmt, ast.Assign) and isinstance(stmt.value, ast.Constant):
            for tgt in stmt.targets:
                if isinstance(tgt, ast.Name):
                    out[tgt.id] = stmt.value.value
    return out


def resolve(node, consts):
    """Resolve an argument node to its value, or raise."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.Name):
        if node.id in consts:
            return consts[node.id]
        if hasattr(CFG, node.id):
            return getattr(CFG, node.id)
    if isinstance(node, ast.List):
        return [name for e in node.elts for name in (
            resolve(e.value, consts) if isinstance(e, ast.Starred) else [resolve(e, consts)])]
    raise AssertionError(f'cannot resolve argument {ast.dump(node)}')


def literal_pool(node):
    """Every string in top-level dict/tuple/list/set literals of the module.

    For a call whose class argument is a VARIABLE (a loop over a colour->class
    map): the guard cannot know which value flows in, so it assumes any of them
    can. Over-approximating is the safe direction for a "never steers on X" sweep.
    """
    out = set()
    for stmt in node.body:
        if isinstance(stmt, ast.Assign) and isinstance(
                stmt.value, (ast.Dict, ast.Tuple, ast.List, ast.Set)):
            for sub in ast.walk(stmt.value):
                if isinstance(sub, ast.Constant) and isinstance(sub.value, str):
                    out.add(sub.value)
    return out


def calls(node, attr):
    """Every `<anything>.<attr>(...)` call under `node`."""
    return [n for n in ast.walk(node)
            if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute)
            and n.func.attr == attr]


def kw(call, name):
    for k in call.keywords:
        if k.arg == name:
            return k.value
    return None


def func(node, name):
    return next(n for n in node.body
                if isinstance(n, ast.FunctionDef) and n.name == name)


def emits(side: dict) -> set:
    """Every class name a model's sidecar lets it say: its own, those they are called by, and the colours of its reader."""
    out = set()
    for name in side['names'].values():
        called = (side.get('calls') or {}).get(name, name)
        kinds = {'flare': ('red', 'yellow', 'blue'), 'drum': ('red', 'blue')}.get(name, ()) if side.get('colours') else ()
        out |= {name, *([called] if isinstance(called, str) else called), *(f'{name}_{c}' for c in kinds)}
    return out


def sidecar(stem):
    """Find `<stem>.yaml` where the DETECTOR would find it, not where I looked.

    Class labels come from the sidecar beside the model file, and that lives in a
    different place per host: the dev box keeps it in the source models
    directory, the vehicle in `ARATI_HEF_DIR` (~/hailo_models) beside the HEF.
    Pinning one path made a guard pass on the dev box and fail on the vehicle --
    the same defect as the geometry table's `parents[2]`. Weights and sidecars
    are gitignored, so a fresh clone has none and callers skip.
    """
    hefdir = os.environ.get('ARATI_HEF_DIR') or str(Path.home() / 'hailo_models')
    for d in (Path(hefdir),
              SRC_ROOT / 'arati_vision' / 'models',
              SRC_ROOT.parent / 'install' / 'arati_vision' / 'share'
              / 'arati_vision' / 'models'):
        cand = d / f'{stem}.yaml'
        if cand.is_file():
            return cand
    return None


def sauvc_mission_names():
    """Every SAUVC mission module stem, so a sweep cannot miss a new one."""
    return sorted(p.stem for p in MISSIONS.glob('sauvc_*.py'))
