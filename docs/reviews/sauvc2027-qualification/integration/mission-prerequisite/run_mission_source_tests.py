#!/usr/bin/env python3
"""Run mission recorder tests using actual source and explicit ROS import boundaries.

The planner package initializer normally imports ROS. This harness supplies its
package path, loads the real client exception definitions, and supplies only the
Move.Result integer constants parsed from the real action definition. It does
not run a ROS node, action server, serial link, camera, or vehicle. Mission
function bodies and the recorder tests are imported unchanged.
"""
import ast
from pathlib import Path
import re
import sys
import types


def main():
    root = Path(sys.argv[1]).resolve()
    package = root / 'src/mongla_planner/mongla_planner'
    planner = types.ModuleType('mongla_planner')
    planner.__path__ = [str(package)]
    sys.modules['mongla_planner'] = planner

    action_text = (root / 'src/mongla_interfaces/action/Move.action').read_text()
    result_text = re.split(r'^---\s*$', action_text, flags=re.M)[1]
    constants = {name: int(value) for name, value in re.findall(
        r'^uint8\s+([A-Z_]+)\s*=\s*(\d+)', result_text, re.M)}
    assert 'ABORTED' in constants and 'FAILED' in constants
    move = types.SimpleNamespace(Result=type('Result', (), constants))
    interfaces = types.ModuleType('mongla_interfaces')
    action = types.ModuleType('mongla_interfaces.action')
    action.Move = move
    sys.modules['mongla_interfaces'] = interfaces
    sys.modules['mongla_interfaces.action'] = action

    client_path = package / 'client.py'
    tree = ast.parse(client_path.read_text(), filename=str(client_path))
    selected = []
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name in {
                'MoveRejected', 'MoveFailed', 'MoveTimeout', 'TaskAbandoned'}:
            selected.append(node)
        elif isinstance(node, ast.Assign) and any(
                isinstance(target, ast.Name) and target.id == '_CODE_NAME'
                for target in node.targets):
            selected.append(node)
    client = types.ModuleType('mongla_planner.client')
    client.Move = move
    exec(compile(ast.Module(body=selected, type_ignores=[]), str(client_path), 'exec'),
         client.__dict__)
    sys.modules['mongla_planner.client'] = client
    sys.path.insert(0, str(root / 'src/mongla_planner/test'))
    print('Scope: unchanged mission bodies and real client exception definitions; '
          'ROS package imports/generated message constants substituted; no hardware.')
    import pytest
    return pytest.main(sys.argv[2:])


if __name__ == '__main__':
    raise SystemExit(main())
