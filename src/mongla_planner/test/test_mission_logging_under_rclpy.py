"""A mission's own logging must survive a success followed by a failure.

rclpy identifies a logging call by its source line and refuses one line that
changes severity: `(log.info if ok else log.warning)(...)` raises ValueError
the second time it logs at the other level. The mission runner hands the DSL
`node.get_logger()`, so a verb that failed after one that succeeded raised
inside the mission's own outcome line, and so did a failed note after a good
one. The tests here use a real rclpy logger; a Python stub cannot see it.
"""
from types import SimpleNamespace as NS

import pytest

rclpy_logging = pytest.importorskip('rclpy.logging')

from mongla_planner import mongla_dsl as md          # noqa: E402


def _mission():
    m = object.__new__(md.MonglaMission)
    m.log = rclpy_logging.get_logger('mission_logging_probe')
    m._scoreboard = []
    outcomes = iter([True, False, True, False])
    m.client = NS(send=lambda cmd, **f: NS(success=next(outcomes), message='m',
                                           final_value=0.0, error_value=0.0,
                                           elapsed_s=0.0, code=0))
    return m


def test_a_failed_verb_after_a_good_one_is_logged_not_raised():
    m = _mission()
    for _ in range(4):
        m._send('pause', duration=0.1)
    assert [r['success'] for r in m._scoreboard] == [True, False, True, False]


def test_a_failed_note_after_a_good_one_is_logged_not_raised():
    m = _mission()
    m.note('gate', 'passed')
    m.note('drum', 'ball held', success=False)
    m.note('gate', 'passed again')
    assert [r['success'] for r in m._scoreboard] == [True, False, True]
