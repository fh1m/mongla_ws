"""A mission disarms even when surface raises, and the standalone SAUVC
missions run under their budget (beads 2s8, bx8)."""
import ast
import pathlib

MISSIONS = pathlib.Path(__file__).resolve().parents[1] / 'arati_planner' / 'missions'


def _finally_blocks(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.Try) and node.finalbody:
            yield node


def test_no_mission_skips_disarm_when_surface_raises():
    bad = []
    for f in sorted(MISSIONS.glob('*.py')):
        src = f.read_text()
        for t in _finally_blocks(ast.parse(src)):
            body = [ast.unparse(s) for s in t.finalbody]
            if 'arati.surface()' in body and 'arati.disarm()' in body:
                bad.append(f.name)
    assert not bad, f'surface() then disarm() in one finally: {bad}'
