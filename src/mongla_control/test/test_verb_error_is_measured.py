"""A board verb's error is how far it ended from what it was asked, never a 0.0.

At the pool on 2026-12-15 every `set_depth` logged `err=+0.000`, one of them
11 cm off its target, because `_board` never set `error_value`. A plausible
zero standing in for an absent measurement is this codebase's recurring defect
(CLAUDE.md, safety rule 6).
"""
import math
from contextlib import nullcontext
from types import SimpleNamespace

import pytest

from mongla_control import mongla as M


class _Board:
    """`Mongla._board` against a board that ends wherever the test says."""

    def __init__(self, depth=math.nan, headings=(math.nan, math.nan)):
        self.depth = depth
        self.headings = list(headings)
        self.fc = SimpleNamespace(move=self._move)

    _board = M.Mongla._board
    _relative_turn_legs = M.Mongla._relative_turn_legs

    def _move(self, cmd, on_progress=None, abort_fn=None, **kw):
        if len(self.headings) > 1:
            self.headings.pop(0)
        return SimpleNamespace(ok=True, reason='done', code=0)

    def _command_scope(self, _cmd):
        return nullcontext()

    def _abort_fn(self):
        return False

    def _current_heading(self):
        return self.headings[0]

    def _current_depth(self):
        return self.depth

    def _make_result(self, success, message, final_value=None, error_value=0.0, code=None):
        return SimpleNamespace(success=success, message=message,
                               final_value=final_value, error_value=error_value)


def test_set_depth_reports_how_far_off_it_ended():
    r = _Board(depth=-0.31)._board('set_depth', target=-0.2)
    assert r.error_value == pytest.approx(-0.11)


def test_an_absolute_turn_reports_its_overshoot_across_north():
    r = _Board(headings=(350.0, 2.0))._board('turn', target=358.0)
    assert r.error_value == pytest.approx(4.0)


@pytest.mark.parametrize('verb, start, end, target, err', [
    ('yaw_right', 9.7, 102.9, 90.0, 3.2),
    ('yaw_left', 106.5, 13.4, 90.0, -3.1),
])
def test_a_relative_turn_is_measured_from_where_it_started(verb, start, end, target, err):
    r = _Board(headings=(start, end))._board(verb, target=target)
    assert r.error_value == pytest.approx(err)


def test_a_half_turn_in_legs_is_measured_against_its_start_not_the_last_leg():
    # The 2026-12-15 video run: two 90s from 277.6 ended at 101.2, 3.6 past its start + 180
    b = _Board(headings=(277.6, 9.4, 101.2))
    r = b._relative_turn_legs('yaw_right', 180.0, 30.0, 0.0, None)
    assert r.error_value == pytest.approx(_wrap(101.2 - (277.6 + 180.0)))


def _wrap(d):
    return (d + 180.0) % 360.0 - 180.0


@pytest.mark.parametrize('cmd, kw', [
    ('move_forward', {'duration': 2.0, 'gain': 20.0}),
    ('set_depth', {'target': -0.2}),          # no depth reading: NaN, not 0
    ('turn', {'target': 90.0}),               # no heading
])
def test_an_error_nobody_measured_is_nan(cmd, kw):
    assert math.isnan(_Board()._board(cmd, **kw).error_value)
