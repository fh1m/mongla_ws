"""Let the node tests run without a built `mongla_interfaces`.

WHY. `localization_node` subscribes to `/mongla/state`, so it imports
`MonglaState` at module scope. On a dev box `mongla_interfaces` is not built,
so `test_localization_node.py` could not even be COLLECTED -- roughly fifty node
tests that only ever ran on the vehicle, which is the opposite of what a unit
test is for.

The stub is installed only if the real package is absent. On the vehicle, and
in any built workspace, the generated message wins and nothing here runs.

And it is parsed from the `.msg` / `.action` files, not hand-written. The
first version was a bare attribute bag, and it broke a `mongla_control` test
that legitimately introspects `Move.Goal.get_fields_and_field_types()` -- turning
a clean "module not found" into a confusing AttributeError, which is worse than
what it replaced. `sys.modules` is global, so no amount of conftest scoping
contains that.

Reading the interface definitions instead means the stub cannot drift from them:
it IS them. A field added to `Move.action` appears here on the next run with no
edit, and a test that asserts the field list keeps working on a dev box.
"""
import re
import sys
import types
from pathlib import Path

_IFACE = Path(__file__).resolve().parents[2] / 'mongla_interfaces'


_CONST_RE = re.compile(r'^(\S+)\s+([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$')


def _value(rostype: str, text: str):
    text = text.strip()
    if rostype == 'string':
        return text.strip('"\'')
    if rostype == 'bool':
        return text.lower() in ('true', '1')
    return float(text) if rostype.startswith('float') else int(text, 0)


def _parse_fields(text: str) -> tuple:
    """(fields, constants) for one interface section.

    `type NAME=value` is a constant (a class attribute in rosidl), never a
    field: the first version listed `MODE=1` as a field and dropped
    `Move.Result.SUCCEEDED` (issue #351).
    """
    fields, consts = {}, {}
    for line in text.splitlines():
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        const = _CONST_RE.match(line)
        if const:
            consts[const[2]] = _value(const[1], const[3])
            continue
        parts = line.split()
        if len(parts) >= 2:
            fields[parts[1]] = parts[0]
    return fields, consts


def _sections(path: Path) -> list:
    """An .action is Goal / Result / Feedback, split on lines that are exactly
    `---` once comments are stripped. Move.action uses `---` as a rule inside
    its comments, and a substring split made seven sections (issue #413)."""
    if not path.exists():
        return [({}, {})]
    chunks, cur = [], []
    for line in path.read_text().splitlines():
        if line.split('#', 1)[0].strip() == '---':
            chunks.append(cur)
            cur = []
        else:
            cur.append(line)
    chunks.append(cur)
    return [_parse_fields('\n'.join(c)) for c in chunks]


def _make(name: str, fields: dict, consts: dict | None = None):
    """A message double that answers the introspection rosidl provides."""
    def get_fields_and_field_types(self=None, _f=dict(fields)):
        return dict(_f)

    ns = {'_IS_TEST_STUB': True,
          'get_fields_and_field_types': staticmethod(get_fields_and_field_types)}
    for fname in fields:
        ns[fname] = None                      # so `Msg().field` does not raise
    ns.update(consts or {})
    return type(name, (), ns)


def _install_stub() -> None:
    try:
        import mongla_interfaces.msg  # noqa: F401
        return                        # the real thing is built -- use it
    except Exception:                 # noqa: BLE001
        pass

    pkg = types.ModuleType('mongla_interfaces')
    # `__path__` MATTERS. Without it Python refuses `mongla_interfaces.action`
    # with "not a package", which breaks collection of every sibling test that
    # reaches the action -- a stub that fixes one import and breaks another.
    pkg.__path__ = []
    msg = types.ModuleType('mongla_interfaces.msg')
    action = types.ModuleType('mongla_interfaces.action')

    for f in sorted((_IFACE / 'msg').glob('*.msg')):
        setattr(msg, f.stem, _make(f.stem, *_sections(f)[0]))

    for f in sorted((_IFACE / 'action').glob('*.action')):
        parts = _sections(f)
        top = _make(f.stem, {})
        for label, (fields, consts) in zip(('Goal', 'Result', 'Feedback'), parts):
            setattr(top, label, _make(f'{f.stem}_{label}', fields, consts))
        setattr(action, f.stem, top)

    pkg.msg = msg
    pkg.action = action
    sys.modules.setdefault('mongla_interfaces', pkg)
    sys.modules.setdefault('mongla_interfaces.msg', msg)
    sys.modules.setdefault('mongla_interfaces.action', action)


_install_stub()
