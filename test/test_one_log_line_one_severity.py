"""No logging call switches severity by condition (rclpy raises on the second).

`(log.info if ok else log.warning)(msg)` is one source line, and rclpy refuses a
line that changes severity between calls: ValueError, "Logger severity cannot
be changed between calls". Write two calls in an if/else instead.
"""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEVELS = {'debug', 'info', 'warn', 'warning', 'error', 'fatal', 'critical'}


def _is_level(node):
    return isinstance(node, ast.Attribute) and node.attr in LEVELS


def _switches(node):
    """An IfExp (nested ones too) that chooses between logger methods."""
    if not isinstance(node, ast.IfExp):
        return False
    branches = [node.body, node.orelse]
    return all(_is_level(b) or _switches(b) for b in branches)


def offenders():
    out = []
    for path in sorted((ROOT / 'src').rglob('*.py')) + sorted((ROOT / 'tools').rglob('*.py')):
        if '/test/' in str(path) or 'install' in path.parts:
            continue
        try:
            tree = ast.parse(path.read_text(), str(path))
        except SyntaxError:
            continue
        for n in ast.walk(tree):
            if isinstance(n, ast.Call) and _switches(n.func):
                out.append(f'{path.relative_to(ROOT)}:{n.lineno}')
    return out


def test_no_call_picks_its_log_level_by_condition():
    assert offenders() == []


def test_the_guard_sees_the_pattern():
    src = "(log.info if ok else log.warning)('x')\n(a.info if p else a.warn if q else a.error)('y')"
    calls = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call)]
    assert sum(_switches(c.func) for c in calls) == 2
    ok = "if ok:\n    log.info('x')\nelse:\n    log.warning('x')"
    assert not any(_switches(c.func) for c in ast.walk(ast.parse(ok)) if isinstance(c, ast.Call))
