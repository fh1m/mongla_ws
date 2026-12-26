"""`follow`: a line's points as they are written, thinned, laid from the hull, and put on the board (line.py, fc/srot_line.py)."""
import math
import threading
import types

import pytest

from arati_control import line
from arati_control.fc import srot_protocol as sp
from arati_control.fc.srot_line import SrotLine
from arati_control.fc.srot_moves import _build_params


def test_points_are_read_as_text_and_as_tuples():
    a = line.parse('3,0 5,2,-1.2 8,2,,90@0.2')
    assert line.text(a) == line.text(line.parse([(3, 0), (5, 2, -1.2), (8, 2, None, 90, .2)]))
    assert a[1].depth == -1.2 and math.isnan(a[0].depth) and a[2].heading == 90 and a[2].speed == .2
    assert line.text(a) == '3,0 5,2,-1.2 8,2,,90@0.2' and line.text(line.parse(line.text(a))) == line.text(a)


@pytest.mark.parametrize('way, says', [
    ('', 'needs a point'), ('3', 'point 1'), ('3,x', 'point 1'), ('3,0 3,0', 'where the one before'), ('3,0,1.5', 'negative below'),
    ('60,0 0,0', 'm of line'), (' '.join(f'{i / 2 + 1},0' for i in range(33)), '33 points')])
def test_what_is_no_line_is_said(way, says):
    with pytest.raises(ValueError, match=says):
        line.parse(way)


def test_a_dive_on_the_spot_is_a_line():
    assert line.parse('0,0,-1 3,0')[0].depth == -1


def test_a_way_on_the_map_is_laid_from_the_hull():
    # The hull stands 2 m ahead and 1 m to the right on the map, its bow a quarter turn to the right: what is 3 m further to the right is ahead.
    p, = line.from_here([line.Point(2, 4, heading=90)], 2, 1, math.pi / 2)
    assert p.ahead == pytest.approx(3) and p.right == pytest.approx(0) and p.heading == pytest.approx(0)


def test_what_a_finger_drew_keeps_its_shape_in_few_points():
    drawn = [line.Point(i * .02, math.sin(i * .02)) for i in range(400)]
    few, off = line.thinned(drawn)
    assert len(few) <= line.MOST and off < .06 and few[0] == drawn[0] and few[-1] == drawn[-1]
    swum = line.curve([p._replace(ahead=p.ahead, right=p.right) for p in few[1:]], 20)
    assert max(min(math.dist((p.ahead, p.right), q) for q in swum) for p in drawn[1:]) < .08


def test_the_curve_goes_through_every_point_and_overshoots_little():
    pts = line.parse('2,0 3,1.5 5,1.5 5,3')
    c = line.curve(pts, 40)
    assert all(min(math.dist((p.ahead, p.right), q) for q in c) < 1e-6 for p in pts)
    assert line.length_m(pts) < 1.2 * (2 + math.hypot(1, 1.5) + 2 + 1.5)


class Board:
    """The board's half of the upload, as mission.cpp has it: it asks for each point, and says at the end that it took them."""

    def __init__(self, fc, deaf=0, refuses=False):
        self.fc, self.deaf, self.refuses, self.got, self.n = fc, deaf, refuses, [], 0

    def _say(self, kind, **f):
        msg = types.SimpleNamespace(get_type=lambda: kind, target_system=sp.SOURCE_SYSID, target_component=sp.SOURCE_COMPID, **f)
        threading.Thread(target=self.fc.note_line_answer, args=(msg,)).start()

    def mission_count_send(self, _s, _c, n):
        if self.deaf:
            self.deaf -= 1
            return
        self.n, self.got = n, []
        self._say('MISSION_REQUEST_INT', seq=0)

    def mission_item_int_send(self, _s, _c, seq, frame, command, _cur, _auto, _p1, slow, _p3, bow, x, y, z):
        assert (frame, command, seq) == (20, 16, len(self.got))
        self.got.append((x, y, z, bow, slow))
        if len(self.got) < self.n:
            self._say('MISSION_REQUEST_INT', seq=len(self.got))
        else:
            self._say('MISSION_ACK', type=13 if self.refuses else 0)


def _fc(**board):
    fc = SrotLine()
    fc._tx_lock = threading.Lock()
    fc.master = types.SimpleNamespace(target_system=1, target_component=1)
    fc.master.mav = Board(fc, **board)
    return fc


def test_the_board_gets_every_point_once_and_in_its_own_units():
    fc = _fc(deaf=1)                                    # the first count is lost
    assert fc.put_line(line.items(line.parse('3,0.5,-1.2 5,2,,90@0.2'))) == ''
    (x, y, z, bow, slow), second = fc.master.mav.got
    assert (x, y, z, slow) == (30000, 5000, 1.2, 0.0) and math.isnan(bow)
    assert second[0] == 50000 and math.isnan(second[2]) and second[3] == 90.0 and second[4] == .2


def test_a_board_that_will_not_have_it_is_said():
    assert 'did not take' in _fc(refuses=True).put_line(line.items(line.parse('3,0')))
    assert _fc().put_line(line.items(line.parse('3,0')), abort_fn=lambda: True).startswith('aborted')


def test_the_check_is_the_firmwares():
    # The same sum in test/host/fixtures/movement.cpp of the firmware, on the same two points.
    two = line.items([line.Point(1, 0, -1.2, 30), line.Point(2, .5, speed=.2)])
    want = 1 * (10000 + 5 * 1200 + 7 * 3000) + 2 * (20000 + 3 * 5000 + 5 * 999999 + 7 * 999999 + 11 * 200)
    assert line.check(two) == want % 65521


def test_the_move_that_starts_it():
    two = line.items(line.parse('3,0 5,2'))
    asks = dict(line=two, speed_mps=.3, timeout=60.0, bow='along', avoid=True)
    assert _build_params('follow', asks) == (sp.MOVE_PATH, 2, .3, 5.0, 60.0)
    with pytest.raises(ValueError, match='bow is'):
        _build_params('follow', {**asks, 'bow': 'sideways'})
    with pytest.raises(ValueError, match='speed'):
        _build_params('follow', {**asks, 'speed_mps': 2})
