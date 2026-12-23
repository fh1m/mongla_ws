"""Every turn verb adds to one measurement of the lens's place, through the manager's own path."""
import math
import sys
from pathlib import Path

import pytest

pytest.importorskip('rclpy')

import test_a_move_says_what_the_camera_saw as saw  # noqa: E402
from test_flow_path_live import _flow, _history  # noqa: E402

_Manager, clock = saw._Manager, saw.clock
RATE = math.radians(45)


def _turning(**kw):
    n = _Manager(history=_history(lambda t: math.degrees(RATE) * (t - 100.0)), **kw)
    n._rate_history = [(t, 0.0, 0.0, RATE) for t, _ in n._yaw_history]
    n.fc.hold_reports_since = lambda t0: []
    return n


def _turn(n, ahead, right, t0=100.0, seconds=4.0):
    began = n._turn_begin('yaw_right')
    for k in range(int(seconds * 30)):
        n._flow_path_take(_flow(t0 + 0.2 + k / 30, -RATE * right, RATE * ahead))
    return n._offset_from_turn(began)


def test_the_result_names_the_offset_and_the_one_in_use(clock):
    said = _turn(_turning(arm=(0.01, 0.0, 0.119)), 0.08, -0.04)
    assert 'lens +8.0 cm ahead, -4.0 cm right' in said and 'in use +1.0, +0.0' in said


def test_a_turn_the_board_held_on_the_camera_is_not_evidence(clock):
    n = _turning()
    n.fc.hold_reports_since = lambda t0: [(t0, {'kind': 'move'})]
    assert _turn(n, 0.08, -0.04) == ''


def test_a_verb_that_does_not_turn_keeps_nothing_and_a_fault_does_not_fail_the_turn(clock):
    n = _turning()
    assert n._turn_begin('move_forward') is None and n._offset_from_turn(None) == ''
    n._turn_begin = n._turn_end = lambda _: 1 / 0
    assert n._offset_begin('yaw_right') is None and len(n.warned) == 1
    assert n._offset_from_turn(1.0) == '' and len(n.warned) == 2


def test_the_rehearsals_lens_rides_the_circle_the_fit_assumes():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools' / 'bench'))
    from rehearse_board import lens_place
    # Bow east: ahead is east, right is south.
    x, y = lens_place([1.0, 2.0], math.pi / 2, (0.08, 0.03))
    assert abs(x - 1.08) < 1e-9 and abs(y - 1.97) < 1e-9
