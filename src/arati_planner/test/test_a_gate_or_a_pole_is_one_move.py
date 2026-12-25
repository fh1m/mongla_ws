"""`vision.through`, `vision.touch` and `vision.over`: one move of the board's, and what is said of it."""
import math

import pytest

from arati_interfaces.action import Move
from arati_planner import vision_dsl
from arati_planner.client import MoveFailed
from arati_planner.vision_dsl import VisionResult, _VisionDSL

R = Move.Result


class Log:
    """As rclpy's: one line of a file may log at one severity only (a mission died of it, 2026-12-25)."""
    def __init__(self):
        self.at = {}

    def _say(self, how, _text):
        import inspect
        f = inspect.stack()[2]
        assert self.at.setdefault((f.filename, f.lineno), how) == how, 'Logger severity cannot be changed between calls'

    def info(self, text):
        self._say('info', text)

    def warning(self, text):
        self._say('warning', text)


class Hull:
    """`ends`: how each `go_to_seen` ends, 'past', 'touched' or a code. `sees`: whether each look finds the thing."""
    target, camera = 'flare_red', 'forward'

    def __init__(self, ends=('past',), sees=True, known=False, finds=False, clear=None):
        self.ends, self.sees, self.known, self.finds, self.clear = list(ends), sees, known, finds, clear
        self.sent, self.rows, self.log = [], [], Log()

    def _detector_node(self, **_k):
        return 'node'

    def _ensure_detector(self, _node):
        pass

    def _activate_camera(self, cam):
        self.sent.append(cam)

    def _lens_on_hull(self, _cam):
        return 0.05, 0.0, 0.0

    def _record_vision(self, verb, name, cam, res):
        self.rows.append((verb, name, res.reason))

    def wait_for(self, name, camera, timeout):
        return self.sees

    def around(self, name, marked=None):
        return ['a place'] if self.sees or self.known else []

    def remembered(self, name):
        return [] if self.cut else ['a place'] if self.sees or self.known else []

    cut = False             # it is in the picture, but the picture cuts it off: nobody can say where it stands

    def turn_until_whole(self, name, cam):
        self.sent.append('turn until whole')
        self.cut = False

    def search(self, name, how, seconds, camera):
        self.sent.append(('search', how))
        self.sees = self.finds
        return self.finds

    def go_to_seen(self, name, axes, target, speed_mps, timeout):
        self.sent.append((axes, round(target, 2)))
        end = self.ends.pop(0)
        if end == 'floor lost':
            raise MoveFailed('board stopped after losing fresh velocity', R.FAILED)
        if end == 'no floor':
            raise MoveFailed('denied (TARGET needs DEPTH_HOLD and fresh velocity)', R.DENIED)
        if not isinstance(end, str):
            raise MoveFailed('the board said no', end)
        return type('G', (), {'message': f'go_to_seen: completed{", touched" if end == "touched" else ""}'})()

    def move_distance(self, target, speed_mps, timeout):
        self.sent.append(('back', target))

    def pause(self, seconds):
        self.sent.append(('pause', seconds))

    def travel(self):
        return None


@pytest.fixture
def vision(monkeypatch):
    def make(hull, still=()):
        still = list(still)
        monkeypatch.setattr(vision_dsl, 'still_ahead', lambda *_a: still.pop(0) if still else False)
        monkeypatch.setattr(_VisionDSL, '_resolve_camera', lambda s, cam: cam or 'forward')
        monkeypatch.setattr(_VisionDSL, '_resolve_target', lambda s, t, cam: t)
        monkeypatch.setattr(_VisionDSL, 'move', lambda s, *a, **k: hull.sent.append(('by the picture', k.get('fwd'))) or VisionResult(True, 'ESTIMATED_CROSSING'))
        return _VisionDSL(hull)
    return make


def test_a_pole_is_gone_into_and_come_clear_of(vision):
    hull = Hull(['touched'])
    res = vision(hull).touch('flare_red')
    assert res and res.touched and res.reason == 'ESTIMATED_CROSSING'
    assert hull.sent == ['forward', ('turn,ahead', -0.4), ('back', -0.8)] and hull.rows == [('touch', 'flare_red', 'ESTIMATED_CROSSING')]


def test_nothing_felt_is_said_and_is_no_failure(vision):
    res = vision(Hull(['past'])).touch('flare_red')
    assert res and not res.touched


def test_a_pole_that_still_stands_there_is_gone_into_once_more_and_then_it_is_a_miss(vision):
    hull = Hull(['past', 'touched'])
    assert vision(hull, still=[True, False]).touch('flare_red')
    hull = Hull(['past', 'past'])
    v = vision(hull, still=[True, True])
    res = v.touch('flare_red')
    assert not res and hull.sent.count(('turn,ahead', -0.4)) == 2 and ('back', -0.8) not in hull.sent


def test_a_gate_is_met_square_and_passed(vision):
    hull = Hull()
    assert vision(hull).through('final_gate')
    assert hull.sent == ['forward', ('aside,ahead', -1.0)]


def test_a_drum_ends_under_the_downward_lens(vision):
    hull = Hull()
    res = vision(hull).over('drum_blue')
    assert res and res.reason == 'ALIGNED' and hull.sent == ['forward', ('turn,ahead', 0.05)]


@pytest.mark.parametrize('verb', ['through', 'touch', 'over'])
def test_nothing_searches_unless_it_is_told_to(vision, verb):
    hull = Hull(sees=False)
    res = getattr(vision(hull), verb)('gate')
    assert not res and res.reason == 'LOST' and hull.sent == ['forward']
    hull = Hull(sees=False, finds=True)
    assert getattr(vision(hull), verb)('gate', search='left') and ('search', 'left') in hull.sent
    hull = Hull(sees=False, finds=False)
    assert not getattr(vision(hull), verb)('gate', search='look')


def test_what_is_remembered_needs_no_search(vision):
    hull = Hull(sees=False, known=True)
    assert vision(hull).touch('flare_red') and ('search', 'look') not in hull.sent


def test_a_board_that_cannot_is_replaced_by_the_picture_and_the_clock(vision):
    hull = Hull([R.DENIED])
    assert vision(hull).through('gate') and hull.sent[-1] == ('by the picture', None)
    hull = Hull([R.DENIED])
    vision(hull).over('drum_blue')
    assert hull.sent[-1] == ('by the picture', vision_dsl.OVER_FILL)


def test_one_lost_on_the_way_is_tried_again_and_a_cancel_is_not(vision):
    hull = Hull([R.FAILED, 'past'])
    assert vision(hull).through('gate')
    with pytest.raises(MoveFailed):
        vision(Hull([R.ABORTED])).through('gate')


def test_the_board_is_told_once_more_what_it_must_go_round(vision):
    told = []
    hull = Hull(clear=type('C', (), {'look': lambda _s, seconds: told.append(seconds)})())
    assert vision(hull).through('final_gate') and told == [0.0]


def test_every_result_says_a_finite_time():
    assert math.isfinite(VisionResult(False, 'LOST').elapsed_s)


def test_a_hit_and_a_miss_are_logged_from_two_lines(vision):
    hull = Hull(['past', R.FAILED, R.FAILED])
    v = vision(hull)
    assert v.touch('flare_red') and not v.touch('flare_red')


def test_it_stands_until_the_floor_is_seen_again_and_goes_then(vision):
    hull = Hull(['no floor', 'no floor', 'past'])
    assert vision(hull).touch('flare_red').reason == 'ESTIMATED_CROSSING'
    assert hull.sent[1:6] == [('turn,ahead', -0.4), ('pause', 0.5)] * 2 + [('turn,ahead', -0.4)]


def test_with_no_floor_for_long_the_picture_steers(vision, monkeypatch):
    monkeypatch.setattr(vision_dsl, 'refused_for_s', lambda _why: 0.0)
    hull = Hull(['no floor'])
    vision(hull).touch('flare_red')
    assert ('by the picture', None) in hull.sent and ('pause', 0.5) not in hull.sent


def test_a_place_gone_to_in_vain_is_searched_and_not_gone_to_again(vision):
    hull = Hull([R.FAILED, 'past'], sees=False, known=True, finds=True)
    assert vision(hull).touch('flare_blue', search='look')
    assert hull.sent[1:4] == [('turn,ahead', -0.4), ('search', 'look'), ('turn,ahead', -0.4)]


def test_a_flight_that_lost_the_floor_on_its_way_goes_on_when_it_is_seen_again(vision):
    hull = Hull(['floor lost', 'no floor', 'past'], sees=False, known=True)
    assert vision(hull).touch('flare_blue').reason == 'ESTIMATED_CROSSING'
    assert [x for x in hull.sent if x[0] == 'search'] == [] and hull.sent.count(('turn,ahead', -0.4)) == 3


def test_what_lies_below_is_centred_by_its_place_and_not_by_chasing_its_box(vision):
    hull = Hull(['past'])
    hull.detected = lambda name, camera, stale_after: camera == 'downward'
    v = vision(hull)
    assert v._stand_above('drum_blue', 'downward', True, True, 20.0).reason == 'ALIGNED'
    assert hull.sent == [('aside,ahead', 0.05)]                         # the lens over it, not the middle of the hull
    hull = Hull(['past'], sees=False)
    assert vision(hull)._stand_above('drum_blue', 'downward', True, True, 20.0) is None and not hull.sent
    hull = Hull([R.FAILED])
    assert vision(hull)._stand_above('drum_blue', 'downward', True, True, 20.0) is None        # then `align` steers on the picture


def test_on_the_way_into_one_flare_the_others_are_gone_round(vision):
    kept = []

    class Clear:
        others = ()

        def look(self, _seconds):
            kept.append(sorted(self.others))
    hull = Hull(['past', 'past', 'past'], clear=Clear())
    hull._classes_asked = {'node': 'flare_red,flare_yellow,flare_blue'}
    v = vision(hull)
    v.touch('flare_red', back=0)
    v.touch('flare_blue', back=0)                       # the red one is done with: it need not be gone round
    v.through('final_gate')
    assert kept == [['flare_blue', 'flare_yellow'], ['flare_yellow'], []]


def test_what_the_picture_cuts_off_is_turned_to_before_the_board_is_sent_to_it():
    hull = Hull()
    hull.cut = True
    assert _VisionDSL(hull).over('drum_blue')
    moves = [m for m in hull.sent if m == 'turn until whole' or isinstance(m, tuple)]
    assert moves[0] == 'turn until whole' and len(moves) == 2
    hull = Hull()
    assert _VisionDSL(hull).over('drum_blue') and 'turn until whole' not in hull.sent
