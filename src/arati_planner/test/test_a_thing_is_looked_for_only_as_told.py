"""`search`, `until_seen` and `where`, on a hull that turns and swims in the plane and sees 29 degrees to a side."""
import logging
import math

import pytest

from arati_interfaces.action import Move
from arati_planner import dsl_search
from arati_planner.client import AratiClient, MoveFailed
from arati_planner.dsl_around import Stands
from arati_planner.dsl_detections import SeeMixin
from arati_planner.dsl_search import SearchMixin


class _Client:
    begin_search_interrupt, end_search_interrupt = AratiClient.begin_search_interrupt, AratiClient.end_search_interrupt

    def __init__(self):
        self._interrupt_check, self._interrupt_tripped = None, False


class Hull(SearchMixin):
    """`things`: name -> (north, east). Every move is played a tenth of a second at a time, a picture in each."""
    camera, SEES_M, HALF = 'forward', 5.0, 29.0

    def __init__(self, things, monkeypatch, seen=lambda name, k: True, fails=()):
        self.things, self.seen, self.fails = things, seen, list(fails)
        self.client, self.log, self.t, self.k = _Client(), logging.getLogger('t'), 0.0, 0
        self.n = self.e = self.yaw = 0.0
        self.tells, self.did, self.asked, self.known, self.on_map = [], [], [], [], []
        monkeypatch.setattr(dsl_search._time, 'monotonic', lambda: self.t)
        monkeypatch.setattr(dsl_search, 'swim', lambda _h, metres: (metres, True))       # no floor speed: the board flies no measured leg

    def _play(self, what, seconds, forward=0.0, right=0.0, turn=0.0):
        if self.client._interrupt_tripped:
            return                                  # as the client: nothing is sent any more
        self.did.append(what)
        if self.fails:
            raise self.fails.pop(0)
        for _ in range(max(1, round(seconds / .1))):
            self.t, self.k, h = self.t + .1, self.k + 1, math.radians(self.yaw)
            self.n += .1 * (forward * math.cos(h) - right * math.sin(h))
            self.e += .1 * (forward * math.sin(h) + right * math.cos(h))
            self.yaw += .1 * turn
            boxes = [(name,) for name, (n, e) in self.things.items() if self._in_view(n, e) and self.seen(name, self.k)]
            for told in list(self.tells):
                told(self.t, boxes)
            if self.client._interrupt_check and self.client._interrupt_check():
                self.client._interrupt_tripped = True
                return

    def _in_view(self, n, e):
        off = math.degrees(math.atan2(e - self.e, n - self.n)) - self.yaw
        return abs(math.remainder(off, 360)) < self.HALF and math.hypot(n - self.n, e - self.e) < self.SEES_M

    def yaw_right(self, deg, yaw_rate_deg_s=45.0):
        self._play(('turn', round(deg)), deg / yaw_rate_deg_s, turn=yaw_rate_deg_s)

    def yaw_left(self, deg, yaw_rate_deg_s=45.0):
        self._play(('turn', -round(deg)), deg / yaw_rate_deg_s, turn=-yaw_rate_deg_s)

    def move_forward(self, seconds, gain=40.0):
        self._play('forward', seconds, forward=.35)

    def move_left(self, seconds, gain=30.0):
        self._play('left', seconds, right=-.3)

    def move_right(self, seconds, gain=30.0):
        self._play('right', seconds, right=.3)

    def pause(self, seconds):
        self._play('pause', seconds)

    def held_heading(self):
        return self.yaw % 360.0

    def tell_detections(self, _cam, told):
        self.tells.append(told)

    def stop_telling(self, _cam, told):
        self.tells.remove(told)

    def _resume_default_detector(self, _cam):
        pass

    def _detector_node(self, cam):
        return cam

    def set_classes(self, names, node):
        self.asked.append(names)

    def where_offset(self, name, camera=None):
        n, e = self.things[name]
        off = math.degrees(math.atan2(e - self.e, n - self.n)) - self.yaw
        return math.remainder(off, 360) / self.HALF if self._in_view(n, e) else None

    def around(self, name, marked=None):
        return [t for t in self.known if t.name == name]

    def remembered(self, name):
        return self.around(name) or [t for t in self.on_map if t.name == name]


@pytest.mark.parametrize('bearing', [0, 50, -50, 85, -85, 130, -130, 170])
def test_a_look_round_finds_it_wherever_it_stands_and_stops_there(monkeypatch, bearing):
    b = math.radians(bearing)
    hull = Hull({'flare_red': (3 * math.cos(b), 3 * math.sin(b))}, monkeypatch)
    assert hull.search('flare_red')
    assert abs(math.remainder(bearing - hull.yaw, 360)) < hull.HALF + 1, 'it went on past it'
    assert hull.t < 30 and not hull.tells and hull.client._interrupt_check is None


@pytest.mark.parametrize('bearing', [55, -55, 100, 28, -28])
def test_what_peeks_into_the_picture_is_turned_to_until_all_of_it_is_there(monkeypatch, bearing):
    b = math.radians(bearing)
    hull = Hull({'drum_blue': (4 * math.cos(b), 4 * math.sin(b))}, monkeypatch)
    assert hull.search('drum_blue') and abs(hull.where_offset('drum_blue')) < 0.6
    ahead = Hull({'drum_blue': (4.0, 0.5)}, monkeypatch)
    assert ahead.search('drum_blue') and not any(w[0] == 'turn' for w in ahead.did), 'well in it, and the hull stands still'


def test_the_camera_below_turns_nothing(monkeypatch):
    hull = Hull({'drum_blue': (2.0, 1.0)}, monkeypatch)
    hull.turn_until_whole('drum_blue', 'downward')
    assert not hull.did


def test_what_is_not_there_is_given_up_in_time_facing_where_it_began(monkeypatch):
    hull = Hull({}, monkeypatch)
    assert not hull.search('flare_red', seconds=60)
    assert abs(math.remainder(hull.yaw, 360)) < 4 and hull.t < 40
    hull = Hull({}, monkeypatch)
    assert not hull.search('flare_red', seconds=5) and hull.t < 13          # the turn under way is finished


def test_one_box_alone_is_not_a_thing_seen(monkeypatch):
    hull = Hull({'flare_red': (3, 0)}, monkeypatch, seen=lambda _n, k: k % 15 == 0)
    assert not hull.search('flare_red', seconds=10)


@pytest.mark.parametrize('how, at', [('forward', (9, 0)), ('left', (3, -6)), ('right', (3, 6))])
def test_it_swims_the_way_it_was_told_and_no_other(monkeypatch, how, at):
    hull = Hull({'gate': at}, monkeypatch)
    assert hull.search('gate', how=how, seconds=40)
    assert hull.did == ['pause', how, 'pause']


def test_last_seen_turns_to_what_is_remembered_and_says_when_nothing_is(monkeypatch):
    hull = Hull({'flare_red': (0, 3)}, monkeypatch)
    assert not hull.search('flare_red', how='last_seen') and hull.did == ['pause']
    hull.known = [Stands('flare_red', 0.0, 3.0, .1, 9.0, 40, '', 1, 0.0, 3.0)]
    assert hull.search('flare_red', how='last_seen') and hull.did[-4:] == [('turn', 90), 'pause', ('turn', 17), 'pause'], 'there, and on until all of it is in'


def test_last_seen_swims_there_when_it_is_too_far_to_be_seen_from_here(monkeypatch):
    hull = Hull({'flare_blue': (0, 12.5)}, monkeypatch)             # 13 m off, and seen from 5
    monkeypatch.setattr(dsl_search, 'go_on', lambda h, metres: h._play('swim', metres / .4, forward=.4))
    hull.known = [Stands('flare_blue', 0.0, 13.0, .8, 62.0, 125, '', 1, 0.0, 13.0)]
    assert hull.search('flare_blue', how='last_seen', seconds=60)
    assert hull.did == ['pause', ('turn', 90), 'pause', 'swim', 'pause'] and 7 < hull.e < 8.5


def test_a_thing_never_seen_is_looked_for_where_the_pools_map_has_it(monkeypatch):
    hull = Hull({'flare_red': (0, 3)}, monkeypatch)
    hull.on_map = [Stands('flare_red', 0.0, 2.0, 1.5, 0.0, 0, '', 0, 0.0, 2.0)]
    assert 'as the course says' in str(hull.on_map[0])
    assert hull.search('flare_red', how='last_seen') and ('turn', 90) in hull.did


def test_ahead_it_swims_a_measured_leg_that_keeps_its_line(monkeypatch):
    hull = Hull({'qual_gate': (9, 0)}, monkeypatch)
    monkeypatch.setattr(dsl_search, 'swim', lambda h, metres: (h._play('leg', metres / .4, forward=.4), (0.0, False))[1])
    assert hull.search('qual_gate', how='forward', seconds=25) and hull.did == ['pause', 'leg', 'pause']
    hull = Hull({'qual_gate': (9, 0)}, monkeypatch)                             # and by the clock where it cannot
    assert hull.search('qual_gate', how='forward', seconds=25) and hull.did == ['pause', 'forward', 'pause']


def test_the_moves_of_ones_own_stop_and_the_rest_are_not_sent(monkeypatch):
    hull = Hull({'gate': (3, -4)}, monkeypatch)
    with hull.until_seen('gate') as gate:
        assert not gate
        hull.move_left(20)
        hull.move_forward(5)
    assert gate and hull.did == ['left'] and hull.e > -4
    hull.move_forward(1)
    assert hull.did == ['left', 'forward']                       # and afterwards every move goes again


def test_a_search_inside_a_vision_command_gives_its_watch_back(monkeypatch):
    hull = Hull({'gate': (3, 0)}, monkeypatch)
    outer = [False]
    hull.client.begin_search_interrupt(lambda: outer[0])
    assert hull.search('gate')
    assert hull.client.end_search_interrupt()                    # the command learns that it was found


def test_who_wants_it_over_gets_it_over(monkeypatch):
    hull = Hull({}, monkeypatch, fails=[MoveFailed('stop', Move.Result.ABORTED)])
    with pytest.raises(MoveFailed):
        hull.search('gate')
    hull = Hull({}, monkeypatch, fails=[MoveFailed('no', Move.Result.DENIED)])
    assert not hull.search('gate')                               # refused: said, and the mission goes on


def test_a_class_forgotten_is_asked_for(monkeypatch):
    hull = Hull({'gate': (3, 0)}, monkeypatch)
    hull._classes_asked = {'forward': 'flare_red,drum_blue'}
    assert hull.search('gate') and hull.asked == [['flare_red', 'drum_blue', 'gate']]
    hull.asked.clear()
    hull._classes_asked = {'forward': ''}                        # no filter: everything is said already
    assert hull.search('gate') and not hull.asked


def test_a_way_nobody_knows_is_refused_before_anything_moves(monkeypatch):
    hull = Hull({}, monkeypatch)
    with pytest.raises(ValueError, match='look, forward, left, right, last_seen'):
        hull.search('gate', how='spiral')
    assert not hull.did


class _Knows(SeeMixin):
    log = logging.getLogger('t')

    def __init__(self, side, known=(), board=None):
        self.side, self.known, self.board, self.on_map = side, list(known), board or {}, []

    def _where_eval(self, *_a):
        return self.side, 0.0

    def around(self, name, marked=None, timeout=0.5):
        return self.known

    def remembered(self, name):
        return self.around(name) or self.on_map

    def around_now(self):
        return {'board': self.board}


def test_where_is_the_side_it_always_was_and_all_that_is_remembered():
    flare = _Knows('unknown', [Stands('flare_red', 3.0, -3.0, .2, 6.0, 40, 'done', 1, 0, 0)], {'flare_red': [3.1, -3.0, .1, 6.0]}).where('Flare_Red')
    assert flare == 'unknown' and flare.known and flare.range_m == pytest.approx(4.24, abs=.01) and flare.bearing_deg == pytest.approx(-45)
    assert (flare.ago_s, flare.pictures, flare.mark) == (6.0, 40, 'done') and flare.board_m == pytest.approx(4.31, abs=.01)
    assert '45 degrees to the left' in repr(flare) and 'the board: 4.3 m' in repr(flare)
    gate = _Knows('left').where('gate')
    assert gate == 'left' and not gate.known and math.isnan(gate.range_m) and 'nothing remembered' in repr(gate)


def test_where_says_when_a_place_is_only_the_maps():
    knows = _Knows('unknown')
    knows.on_map = [Stands('flare_red', 0.0, 6.0, 1.5, 0.0, 0, '', 0, 0.0, 6.0)]
    at = knows.where('flare_red')
    assert at.told and not at.known and (at.range_m, at.bearing_deg, at.pictures) == (6.0, 90.0, 0) and 'never seen; by the map' in repr(at)
