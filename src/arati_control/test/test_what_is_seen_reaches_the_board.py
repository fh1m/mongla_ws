"""What a camera saw, on the wire, as the board's own reader takes it (firmware comms/sightings.h)."""
import math
import time
from types import SimpleNamespace

import pytest

from arati_control import seen
from arati_control.commands import COMMANDS
from arati_control.fc import srot_protocol as sp
from arati_control.fc.srot_fc import SrotFC
from arati_control.fc.srot_moves import _build_params

FIELDS = ('time_usec', 'target_num', 'frame', 'angle_x', 'angle_y', 'distance', 'size_x', 'size_y',
          'x', 'y', 'z', 'q', 'type', 'position_valid')


class _Mav:
    srcComponent = sp.SOURCE_COMPID

    def __init__(self):
        self.sent = []

    def landing_target_send(self, *a):
        self.sent.append((self.srcComponent, dict(zip(FIELDS, a))))


def _fc():
    return SrotFC(SimpleNamespace(mav=_Mav(), messages={}), log=None)


def test_a_bearing_goes_out_as_a_camera_with_the_time_the_picture_was_taken():
    fc = _fc()
    assert fc.send_seen(seen.by_bearing(3, 0.2, 4.0, (0.33, 0.05)), 12.5)
    who, m = fc.master.mav.sent[0]
    assert who == sp.FLOW_SOURCE_COMPID and fc.master.mav.srcComponent == sp.SOURCE_COMPID
    assert (m['time_usec'], m['target_num'], m['frame'], m['position_valid']) == (12_500_000, 3, 12, 0)
    assert (m['angle_x'], m['distance'], m['x'], m['y']) == (0.2, 4.0, 0.33, 0.05)
    assert m['q'] == (seen.BEARING_SD, pytest.approx(0.4), 0.0, 1.0)


def test_a_camera_that_looks_down_tells_the_place_itself():
    fc = _fc()
    assert fc.send_seen(seen.by_place(4, -0.3, 0.6, 0.02, 0.03), 1.0)
    m = fc.master.mav.sent[0][1]
    assert (m['position_valid'], m['x'], m['y'], m['q'][:2]) == (1, -0.3, 0.6, (0.02, 0.03))


def test_a_range_measured_by_two_cameras_keeps_its_own_sigma_and_none_is_none():
    assert seen.by_bearing(1, 0.0, 6.0, (0, 0), range_sd=0.05).sd_2 == 0.05
    unknown = seen.by_bearing(1, 0.0, float('nan'), (0, 0))
    assert unknown.range_m == 0.0 and unknown.sane()


@pytest.mark.parametrize('board_s', [None, 0.0, -1.0, float('nan')])
def test_a_picture_without_the_boards_time_is_not_told(board_s):
    fc = _fc()
    assert not fc.send_seen(seen.by_bearing(1, 0.1, 3.0, (0, 0)), board_s)
    assert not fc.master.mav.sent


@pytest.mark.parametrize('bad', [
    seen.by_bearing(1, float('nan'), 3.0, (0, 0)), seen.by_bearing(1, 1.7, 3.0, (0, 0)),
    seen.by_bearing(0, 0.1, 3.0, (0, 0)), seen.by_bearing(256, 0.1, 3.0, (0, 0)),
    seen.by_place(1, 1.0, 0.0, 0.0, 0.1)])
def test_what_is_not_a_sighting_is_not_told(bad):
    fc = _fc()
    assert not fc.send_seen(bad, 5.0) and not fc.master.mav.sent


def _box(name, cx, w=20.0, score=0.9):
    return (name, cx, 100.0, w, w, score)


def test_the_wanted_thing_is_told_often_and_the_rest_now_and_then():
    t = seen.Teller()
    t.wanted = 'gate'
    told = [b[0] for i in range(60) for b in t.choose([_box('gate', 100), _box('drum', 300)], 100 + i / 30)]
    assert 25 <= told.count('gate') <= 31 and 5 <= told.count('drum') <= 7


def test_of_two_with_one_name_the_same_one_is_told_again():
    t = seen.Teller()
    t.wanted = 'drum'
    first = t.choose([_box('drum', 100, 30), _box('drum', 400, 25)], 0.0)
    then = t.choose([_box('drum', 104, 26), _box('drum', 396, 33)], 0.1)
    later = t.choose([_box('drum', 104, 26), _box('drum', 396, 33)], 5.0)
    assert first[0][1] == 100 and then[0][1] == 104 and later[0][1] == 396


def test_a_name_keeps_its_number_and_an_empty_one_is_refused():
    t = seen.Teller()
    assert [t.number(n) for n in ('gate', 'Drum ', 'GATE', 'drum')] == [1, 2, 1, 2]
    with pytest.raises(ValueError):
        t.number(' ')


@pytest.mark.parametrize('axes, bits', [('turn', 1), ('aside', 2), ('ahead', 4), ('turn,ahead', 5), ('aside, ahead', 6)])
def test_the_move_says_what_the_board_reads(axes, bits):
    f = dict(COMMANDS['go_to_seen']['defaults'], axes=axes, target=1.5, target_class='gate')
    assert _build_params('go_to_seen', f) == (11, 1.5, 0.3, float(bits), 30.0)


@pytest.mark.parametrize('wrong', [{'axes': 'turn,aside'}, {'axes': ''}, {'axes': 'up'}, {'axes': 'turn,turn'},
                                   {'target': -1.0}, {'target': math.nan}, {'speed_mps': 0.0}, {'speed_mps': 0.6},
                                   {'timeout': 0.0}])
def test_a_move_the_board_would_refuse_is_refused_here(wrong):
    with pytest.raises(ValueError):
        _build_params('go_to_seen', dict(COMMANDS['go_to_seen']['defaults'], target_class='gate', **wrong))


def test_the_boards_places_are_read_back_by_number():
    fc = _fc()
    row = [7.0, 3.1, -0.4, 0.05, 0.2, 0.1, 42.0, 1.0]
    fc.note_target_record(SimpleNamespace(data=[1.0, 90.0, 2.0] + row + [0.0] * 47))
    got = fc.board_targets()
    assert got['taken'] == 90 and got['refused'] == 2 and list(got['things']) == [7]
    assert got['things'][7].ahead_m == 3.1 and got['things'][7].sightings == 42
    fc.note_target_record(SimpleNamespace(data=[2.0] * 58))       # another format
    assert fc.board_targets()['taken'] == 90


def test_an_older_board_is_told_nothing_and_asked_for_nothing(monkeypatch):
    fc = _fc()
    for rev, keeps in ((None, False), (26, False), (27, True)):
        monkeypatch.setattr(fc, 'read_behaviour_rev', lambda rev=rev: rev)
        assert fc.keeps_what_is_seen() is keeps


def test_a_move_to_what_was_never_told_says_so():
    t = seen.Teller()
    assert 'no camera has found it' in t.last_told('gate')
    t.choose([_box('gate', 10)], time.monotonic() - 2.0)
    assert t.last_told('Gate') == 'last told 2.0 s ago'


def test_the_place_is_told_along_the_heading_held_not_the_one_the_bow_swings_to():
    from arati_control.arati import Arati
    from arati_control.fc.srot_uplink import Kept
    swing = math.radians(-12.0)                   # the bow is 12 degrees left of the heading held
    kept = Kept(9.0 * math.cos(-swing), 9.0 * math.sin(-swing), 0.05, 0.2, 0.1, 70)
    a = SimpleNamespace(fc=SimpleNamespace(board_targets=lambda: {'things': {1: kept}},
                                           telemetry=lambda: SimpleNamespace(held_yaw_deg=40.0)),
                        _current_heading=lambda: 28.0)
    assert '9.00 m ahead, +0.00 m' in Arati._where_seen(a, 'gate', 1).replace('-0.00', '+0.00')
    assert Arati._where_seen(a, 'gate', 2) == ''
