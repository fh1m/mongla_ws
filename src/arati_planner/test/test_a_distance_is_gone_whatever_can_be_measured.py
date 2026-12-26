"""`swim`, `on_a_clock` and `go_on`: a distance is gone, measured where it can be and by the clock where not."""
import logging
from types import SimpleNamespace as NS

import pytest

from arati_control.flow_path import Leg
from arati_interfaces.action import Move
from arati_planner import swim
from arati_planner.client import MoveFailed

R = Move.Result


class _Travel:
    def __init__(self, at, right=0.0):
        self.at, self.right = at, right

    def since(self, mark):
        return Leg(self.at - mark.at, self.right - mark.right, 0.0, 0.0, 0.0)


class _Hull:
    """`stops`: `(metres gone, code)` of each measured leg that ends early; the camera counts unless blind."""

    def __init__(self, stops=(), sees=True, true=1.0):
        self.stops, self.sees, self.true = list(stops), sees, true      # `true`: how fast against what the clock thinks
        self.log, self.at, self.right, self.sent = logging.getLogger('t'), 0.0, 0.0, []

    def travel(self):
        return _Travel(self.at, self.right) if self.sees else None

    def move_distance(self, target, speed_mps, timeout, target_name='surge'):
        self.sent.append((target_name, round(target, 2)))
        went, code = self.stops.pop(0) if self.stops else (target, None)
        if target_name == 'surge':
            self.at += went
        else:
            self.right += went
        if code is not None:
            raise MoveFailed('stopped', code)

    def move_forward(self, seconds, gain):
        self.sent.append('timed')
        self.at += self.true * seconds * swim.clock_mps(gain)


@pytest.fixture(autouse=True)
def no_waiting(monkeypatch):
    monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)
    monkeypatch.setattr(swim._time, 'sleep', lambda s: None)


@pytest.mark.parametrize('axis, first', [('surge', -0.3), ('sway', -0.3)])
def test_a_leg_that_is_stopped_is_asked_for_the_rest(axis, first):
    hull = _Hull([(first, R.FAILED)])
    assert swim.swim(hull, -0.8, axis=axis) == (0.0, False)
    assert hull.sent == [(axis, -0.8), (axis, -0.5)] and hull.at + hull.right == pytest.approx(-0.8)


@pytest.mark.parametrize('metres, axis, verb', [(0.7, 'surge', 'forward'), (-1.4, 'surge', 'back'), (0.7, 'sway', 'right'), (-1.4, 'sway', 'left')])
def test_a_step_the_board_refuses_goes_by_the_clock_the_same_way(metres, axis, verb):
    hull, pushed = _Hull([(0.0, R.DENIED)] * 99), []
    for name in ('forward', 'back', 'right', 'left'):
        setattr(hull, f'move_{name}', lambda seconds, gain, name=name: pushed.append((name, seconds * swim.clock_mps(gain))))
    assert swim.nudge(hull, metres, 0.2, axis, wait=False) is False
    assert pushed == [(verb, pytest.approx(abs(metres)))] and len(hull.sent) == 1
    hull = _Hull()
    assert swim.nudge(hull, metres, 0.2, axis) is True and hull.at + hull.right == pytest.approx(metres)


def test_a_cancel_is_not_argued_with():
    with pytest.raises(MoveFailed):
        swim.swim(_Hull([(0.2, R.ABORTED)]), 2.0)


def test_a_push_on_a_clock_ends_where_the_camera_says_and_not_the_clock():
    """The hull goes twice as fast as the clock thinks: 6.9 m became 13.1 and passed a flare unseen."""
    hull = _Hull(true=2.0)
    assert swim.on_a_clock(hull, 6.9) == 0.0
    assert 6.8 < hull.at < 6.9 + swim.PUSH_M


def test_a_push_on_a_clock_stops_short_of_what_must_not_be_touched():
    hull = _Hull()
    clear = NS(look=lambda: None, blocked=lambda metres: hull.at + metres > 3.5)
    assert swim.on_a_clock(hull, 6.0, clear=clear) == pytest.approx(3.0) and hull.at == pytest.approx(3.0)


def test_going_on_gets_there_measured_or_not():
    hull = _Hull()
    swim.go_on(hull, 3.0)
    assert hull.sent == [('surge', 3.0)]
    hull = _Hull([(0.0, R.DENIED)], sees=False)                  # no floor camera at all: by the clock
    swim.go_on(hull, 3.0)
    assert hull.sent[1:] == ['timed'] * 3 and hull.at == pytest.approx(3.0)


def test_the_range_uses_the_width_it_is_given():
    """`range_to` had only `target_geometry`'s widths, and neither SAUVC gate has one there."""
    from arati_planner.dsl_position import WhereMixin
    see = NS(camera='forward', _subscribe_detections=lambda c: None,
             _pump_detections=lambda c: None, _img_size={'forward': (640.0, 360.0)},
             _cam_k={'forward': (500.0, 500.0, 320.0, 180.0)},
             _records=lambda c, s: [('qual_gate', 320.0, 180.0, 300.0, 200.0)])
    one = WhereMixin.range_to(see, 'qual_gate', width_m=1.5)
    two = WhereMixin.range_to(see, 'qual_gate', width_m=3.0)
    assert two[0] == pytest.approx(2 * one[0])
    assert 1.333 * 500 * 1.5 / 300 == pytest.approx(one[0], rel=0.08)
