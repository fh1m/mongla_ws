"""`vision.through`: centre in front of a gate, then a measured leg past it.

The gate leaves the picture before the hull reaches it, so what carries the hull through is
the leg. These hold how long it is, and what happens when the board will not fly it or stops
part way: never a second blind drive on top of a leg already driven, and never an estimated
crossing for metres nobody measured.
"""
import logging
import time
from types import SimpleNamespace as NS

import pytest

from arati_control.flow_path import Leg
from arati_interfaces.action import Move
from arati_planner.client import MoveFailed, MoveRejected
from arati_planner import swim
from arati_planner.vision_dsl import VisionResult, _VisionDSL

R = Move.Result


class _Travel:
    def __init__(self, at):
        self.at = at

    def since(self, mark):
        return Leg(self.at - mark.at, 0.0, 0.0, 0.0, 0.0)


class _Hull:
    """Each planned leg goes `(metres, error)`; the camera counts the metres unless blind."""
    camera, target = 'forward', 'gate'

    def __init__(self, legs, seen_m=2.0, camera_sees=True):
        self.legs, self.seen_m, self.sees = list(legs), seen_m, camera_sees
        self.log, self.at, self.sent = logging.getLogger('t'), 0.0, []

    def range_to(self, name, camera, width_m):
        self.ranged = (name, camera, width_m)
        return (self.seen_m, 0.01) if self.seen_m else None

    def focal_px(self, width_px, camera):
        return 1.2 * width_px

    def _calibrated(self, camera):
        return True

    def _record_vision(self, *a):
        self.sent.append(('row', a[0], a[3].reason))

    def travel(self):
        return _Travel(self.at) if self.sees else None

    def move_distance(self, target, speed_mps, timeout):
        self.sent.append(('leg', round(target, 2)))
        went, error = self.legs.pop(0)
        self.at += target if error is None else went
        if error is not None:
            raise error

    def move_forward(self, seconds, gain):
        self.sent.append(('timed', round(seconds, 1)))


@pytest.fixture
def fly(monkeypatch):
    def _fly(hull, near=None):
        near = VisionResult(True, 'ALIGNED', saw_target=True) if near is None else near
        monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)
        monkeypatch.setattr(swim._time, 'sleep', lambda s: None)
        monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: hull.sent.append('align') or near)
        monkeypatch.setattr(_VisionDSL, 'move', lambda s, *a, **k: hull.sent.append(
            ('move', k['fwd'], k['maintain'])) or VisionResult(True, 'ESTIMATED_CROSSING'))
        return _VisionDSL(hull).through('gate', width=1.5)
    return _fly


_wait = time.sleep


def _stop(code):
    return MoveFailed('stopped', code)


def test_the_leg_is_the_range_to_the_gate_and_one_metre(fly):
    hull = _Hull([(0, None)])
    res = fly(hull)
    assert res and res.reason == 'ESTIMATED_CROSSING' and res.committed
    assert hull.sent == ['align', ('leg', 3.0), ('row', 'through', 'ESTIMATED_CROSSING')]
    assert hull.ranged == ('gate', 'forward', 1.5)


def test_a_box_gone_again_is_ranged_by_the_fill_it_was_centred_at(fly):
    hull = _Hull([(0, None)], seen_m=None)
    assert fly(hull)
    assert hull.sent[1] == ('leg', round(1.5 * 1.2 / 0.75 + 1.0, 2))


def test_a_gate_never_centred_is_not_driven_at(fly):
    hull = _Hull([])
    res = fly(hull, VisionResult(False, 'TIMEOUT'))
    assert not res and not res.committed and hull.sent == ['align']


def test_time_up_with_the_gate_dead_ahead_starts_the_leg_from_there(fly):
    hull = _Hull([(0, None)], seen_m=5.5)
    res = fly(hull, VisionResult(False, 'TIMEOUT', x_px=4.0, saw_target=True))
    assert res and hull.sent[1] == ('leg', 6.5)


@pytest.mark.parametrize('near, seen_m', [
    (VisionResult(False, 'TIMEOUT', x_px=60.0, saw_target=True), 5.5),
    (VisionResult(False, 'TIMEOUT', x_px=4.0, saw_target=True), None),
    (VisionResult(False, 'LOST', x_px=4.0, saw_target=True), 5.5)])
def test_off_to_the_side_gone_or_lost_it_does_not(fly, near, seen_m):
    hull = _Hull([], seen_m=seen_m)
    assert fly(hull, near) is near and hull.sent == ['align']


@pytest.mark.parametrize('refusal', [_stop(R.DENIED), MoveRejected('no')])
def test_a_refused_leg_goes_through_on_vision(fly, refusal):
    hull = _Hull([(0.0, refusal)])
    assert fly(hull)
    assert hull.sent == ['align', ('leg', 3.0), ('move', None, 0)]


def test_a_leg_that_keeps_stopping_is_asked_for_the_rest_each_time(fly):
    hull = _Hull([(1.2, _stop(R.FAILED)), (0.8, _stop(R.TIMEOUT)), (0, None)])
    assert fly(hull)
    assert hull.sent[1:4] == [('leg', 3.0), ('leg', 1.8), ('leg', 1.0)]


def test_time_up_part_way_ends_on_a_clock_and_claims_nothing(fly, monkeypatch):
    monkeypatch.setattr(swim, 'leg_budget_s', lambda *_: 0.05)
    hull = _Hull([(0.5, _stop(R.FAILED))])
    hull.move_distance = lambda real=hull.move_distance, **k: (_wait(0.06), real(**k))
    res = fly(hull)
    assert not res and res.reason == 'COMMIT_UNVERIFIED' and res.committed
    assert hull.sent[2] == ('timed', 12.5)


def test_a_denial_after_part_of_the_leg_never_starts_a_second_pass(fly):
    hull = _Hull([(1.2, _stop(R.FAILED)), (0.0, _stop(R.DENIED))])
    res = fly(hull)
    assert not res and res.committed
    assert not any(s[0] == 'move' for s in hull.sent)


def test_a_leg_nobody_measured_is_not_called_a_crossing(fly):
    hull = _Hull([(3.0, _stop(R.TIMEOUT))], camera_sees=False)
    res = fly(hull)
    assert not res and res.reason == 'COMMIT_UNVERIFIED'


def test_a_cancel_ends_the_mission_step_at_once(fly):
    hull = _Hull([(0.5, _stop(R.ABORTED))])
    with pytest.raises(MoveFailed):
        fly(hull)
    assert hull.sent == ['align', ('leg', 3.0)]


# ── the search, and the blind leg after it ────────────────────────────────────

def _ahead(hull, limit, **kw):
    return swim.Ahead(hull, limit, **kw)


def test_the_search_goes_a_metre_at_a_time_and_no_further_than_its_limit():
    hull = _Hull([(0, None)] * 4)
    look = _ahead(hull, 2.5)
    for _ in range(4):
        look(hull)
    assert hull.sent == [('leg', 1.0), ('leg', 1.0), ('leg', 0.5)]


class _Turns(_Hull):
    """A hull that turns, and one that is told a target is in sight after so many looks."""

    def __init__(self, legs, heading=350.0, seen_on_look=None):
        super().__init__(legs)
        self.heading, self.looks, self.seen_on_look = heading, 0, seen_on_look

    def head(self):
        return self.heading

    def yaw_right(self, by):
        self.heading = (self.heading + by) % 360.0
        self.sent.append(('turn', round(by)))

    def yaw_left(self, by):
        self.heading = (self.heading - by) % 360.0
        self.sent.append(('turn', -round(by)))

    def pause(self, _s):
        self.looks += 1
        self.sent.append(('look', round(self.heading)))

    def seen(self):
        return self.looks == self.seen_on_look


def test_it_looks_to_each_side_before_every_metre_and_swims_straight_on():
    hull = _Turns([(0, None)] * 2)
    ahead = _ahead(hull, 1.0, look_deg=40.0)
    ahead(hull, hull.seen)
    assert hull.sent == [('turn', 40), ('look', 30), ('turn', -80), ('look', 310), ('turn', 40), ('leg', 1.0)]


def test_a_sighting_to_the_side_ends_the_look_there_and_the_lane_is_found_again():
    hull = _Turns([(0, None)] * 2, seen_on_look=1)
    ahead = _ahead(hull, 4.0, look_deg=40.0)
    ahead(hull, hull.seen)
    assert hull.sent == [('turn', 40), ('look', 30)], 'nothing more is flown: it is in sight'
    hull.heading, hull.sent = 47.0, []          # and the verb followed it further round
    ahead.face_on()
    assert hull.sent == [('turn', -57)] and hull.heading == 350.0


def test_without_a_heading_it_only_goes_ahead():
    hull = _Turns([(0, None)] * 2, heading=float('nan'))
    _ahead(hull, 1.0, look_deg=40.0)(hull)
    assert hull.sent == [('leg', 1.0)]


def test_the_blind_leg_is_what_is_left_counting_what_the_verb_swam_itself():
    hull = _Hull([(0, None)] * 2)
    ahead = _ahead(hull, 14.0)
    ahead(hull)
    hull.at += 3.0                      # the align closed in on something, then lost it
    assert ahead.gone_m == pytest.approx(4.0)
    ahead.finish()
    assert hull.sent[-1] == ('leg', 10.0)


def test_without_a_camera_path_it_counts_what_it_asked_for():
    hull = _Hull([(0, None)] * 2, camera_sees=False)
    ahead = _ahead(hull, 5.0)
    ahead(hull)
    ahead.finish()
    assert hull.sent == [('leg', 1.0), ('leg', 4.0)]


def test_a_board_without_measured_legs_searches_on_a_clock_and_is_not_asked_again(monkeypatch):
    monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)
    hull = _Hull([(0.0, _stop(R.DENIED))], camera_sees=False)
    ahead = _ahead(hull, 3.5, timed_mps=0.5)
    ahead(hull)
    ahead(hull)
    ahead.finish()
    assert hull.sent == [('leg', 1.0), ('timed', 2.0), ('timed', 2.0), ('timed', 3.0)]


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
