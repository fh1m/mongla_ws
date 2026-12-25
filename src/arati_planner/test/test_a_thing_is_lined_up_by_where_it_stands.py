"""`stand.py`: a hull that swings, pictures that come late, and one move that lines it up.

The hull is played in the plane: it has a true place and a heading it holds, its bow swings about
that heading, and every picture is told late, with its capture time, as the detector's are.
"""
import itertools
import logging
import math
from types import SimpleNamespace as NS

import pytest

from arati_planner import stand, vision_dsl
from arati_planner.client import MoveFailed
from arati_planner.stand import Stand, where_it_stands
from arati_planner.vision_dsl import VisionResult, _VisionDSL


class _Hull:
    camera, target = 'forward', 'flare_yellow'

    def __init__(self, at=(4.0, 1.0), held=300.0, swing=10.0, seen=lambda k: True, extra=()):
        self.n, self.e, self.held, self.swing, self.seen, self.extra = 0.0, 0.0, held, swing, seen, extra
        h = math.radians(held)
        self.thing = (at[0] * math.cos(h) - at[1] * math.sin(h), at[0] * math.sin(h) + at[1] * math.cos(h))
        self.t, self.k, self.told, self.sent, self.path = 0.0, 0, [], [], []
        self.log, self.run, self.works = logging.getLogger('t'), 1, True
        self.board = 'refuses'                      # an older firmware; 'flies', 'gives up' on the way

    def heading(self, t):
        return self.held + self.swing * math.sin(2.0 * t)

    # what `where_it_stands` asks
    def _lens_on_hull(self, _cam):
        return 0.3, 0.02, 0.01

    def tell_detections(self, _cam, told):
        self.told.append(told)

    def stop_telling(self, _cam, told):
        self.told.remove(told)

    def travel_at(self, t):
        return NS(x_m=self.n, y_m=self.e, heading_deg=self.heading(t), samples=9, run=self.run)

    def held_heading(self):
        return self.held % 360.0

    def _box_place(self, _cam, box, _width):
        return box[1]

    def travel(self):
        if not self.works:
            return None
        self.t, self.k = self.t + 0.1, self.k + 1
        taken = self.t - 0.15                       # a picture is late, and laid where it was taken
        boxes = [('flare_yellow', self._sees(taken, self.thing), 0, 5.0)] if self.seen(self.k) else []
        for told in list(self.told):
            told(taken, boxes + [(n, self._sees(taken, at), 0, 4.0) for n, at in self.extra])
        return self.travel_at(self.t)

    def focal_px(self, width_px=640.0, *, camera=None):
        return 566.0

    def image_width(self, _cam):
        return 640.0

    def _record_vision(self, *a):
        self.recorded = a

    def _detector_node(self, **_k):
        return 'fwd'

    def _ensure_detector(self, _node):
        pass

    _activate_camera = _ensure_detector

    def _sees(self, t, at):
        h = math.radians(self.heading(t))
        lens = (self.n + .3 * math.cos(h) - .02 * math.sin(h), self.e + .3 * math.sin(h) + .02 * math.cos(h))
        d = at[0] - lens[0], at[1] - lens[1]
        return math.hypot(*d), 0.1, math.degrees(math.atan2(d[1], d[0]) - h)

    # what it can do about it
    def yaw_right(self, by):
        self.held += by
        self.sent.append(('turn', round(by, 1)))

    def yaw_left(self, by):
        self.held -= by
        self.sent.append(('turn', round(-by, 1)))

    def go_to_seen(self, name, axes, target, speed_mps, timeout):
        if self.board == 'refuses':
            raise MoveFailed('needs firmware revision 27', 3)
        self.sent.append((axes, round(target, 2)))
        h = math.radians(self.held)
        ahead = (self.thing[0] - self.n) * math.cos(h) + (self.thing[1] - self.e) * math.sin(h)
        aside, share = self.aside, 0.5 if self.board == 'gives up' else 1.0
        if 'turn' in axes:
            self.held += math.degrees(math.atan2(aside, ahead)) * share
        if 'aside' in axes:
            self.n, self.e = self.n - aside * share * math.sin(h), self.e + aside * share * math.cos(h)
        if 'ahead' in axes:
            go = (ahead - target) * share
            self.n, self.e = self.n + go * math.cos(h), self.e + go * math.sin(h)
        if self.board == 'gives up':
            raise MoveFailed('TARGET lost: not seen', 2)

    def move_distance(self, target, speed_mps, timeout, target_name='surge'):
        self.sent.append((target_name, round(target, 2)))
        h = math.radians(self.held) + (math.pi / 2 if target_name == 'sway' else 0.0)
        self.n, self.e = self.n + target * math.cos(h), self.e + target * math.sin(h)

    @property
    def aside(self):
        h = math.radians(self.held)
        return (self.thing[1] - self.e) * math.cos(h) - (self.thing[0] - self.n) * math.sin(h)


@pytest.fixture(autouse=True)
def _clock(monkeypatch):
    ticks = itertools.count()
    clock = NS(monotonic=lambda: next(ticks) * 0.05, sleep=lambda s: None)
    monkeypatch.setattr(stand, '_time', clock)
    monkeypatch.setattr(vision_dsl, '_time', clock)


@pytest.mark.parametrize('swing', [0.0, 5.0, 12.0])
def test_the_bows_swing_does_not_move_what_is_looked_at(swing):
    it = where_it_stands(_Hull(swing=swing), 'Flare_Yellow', 'forward', 0.016)
    assert it.ahead_m == pytest.approx(4.0, abs=0.01) and it.right_m == pytest.approx(1.0, abs=0.01)


def test_it_wants_enough_pictures_that_agree_and_a_path():
    assert where_it_stands(_Hull(seen=lambda k: k % 6 == 0), 'flare_yellow', 'forward', .016) is None
    jumps = _Hull()
    jumps._sees = lambda t, at, k=itertools.count(): (4.0, 0.1, 25.0 * (next(k) % 3 - 1))
    assert where_it_stands(jumps, 'flare_yellow', 'forward', .016) is None
    blind = _Hull()
    blind.works = False
    assert where_it_stands(blind, 'flare_yellow', 'forward', .016) is None and blind.told == []


def _ahead(hull, **kw):
    kw = {'width': .016, 'err': 20.0, 'gain': 30.0, 'fallback': None, 'duration': 60.0, 'turn': False, 'clear': None, **kw}
    return _VisionDSL(hull)._bring_ahead('flare_yellow', 'flare_yellow', 'forward', **kw)


def test_a_pole_is_turned_to_and_a_gate_is_met_square():
    hull = _Hull()
    assert _ahead(hull, turn=True) and [s[0] for s in hull.sent] == ['turn'] and abs(hull.aside) < 0.08
    hull = _Hull()
    assert _ahead(hull) and hull.sent == [('sway', 1.0)] and hull.held == 300.0 and abs(hull.aside) < 0.02


def test_what_is_in_line_already_is_left_alone():
    hull = _Hull(at=(4.0, 0.05))
    assert _ahead(hull) and hull.sent == []


def test_it_searches_until_it_is_seen_and_gives_up_in_time():
    hull = _Hull(seen=lambda k: k > 40)
    searched = []
    dsl = _VisionDSL(hull)
    dsl._run_fallback = lambda *a: searched.append(a[0]) or True
    kw = dict(width=.016, err=20.0, gain=30.0, duration=60.0, turn=True, clear=None)
    assert dsl._bring_ahead('flare_yellow', 'flare_yellow', 'forward', fallback='look', **kw) and searched
    hull.seen = lambda k: False
    res = dsl._bring_ahead('flare_yellow', 'flare_yellow', 'forward', fallback='look', **kw)
    assert not res and res.reason == 'TIMEOUT'
    assert not _ahead(hull) and _ahead(hull).reason == 'LOST'


def test_without_a_path_or_a_measured_leg_it_steers_on_the_picture(monkeypatch):
    asked = []
    monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: asked.append(k) or VisionResult(True, 'ALIGNED'))
    hull = _Hull()
    hull.works = False
    assert _ahead(hull) and len(asked) == 1
    monkeypatch.setattr(stand, 'swim', lambda arati, m, *a, **k: (m, True))
    assert _ahead(_Hull()) and len(asked) == 2


def test_it_does_not_step_aside_onto_what_must_not_be_touched(monkeypatch):
    asked, hull = [], _Hull()
    monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: asked.append(k) or VisionResult(False, 'LOST'))
    _ahead(hull, clear=NS(beside=lambda right: right > 0.5))
    assert hull.sent == [] and asked


def test_a_stand_says_its_bearing():
    assert Stand(1.0, -1.0, 9).right_deg == pytest.approx(-45.0)


@pytest.mark.parametrize('turn, axes', [(True, 'turn'), (False, 'aside')])
def test_the_board_lines_it_up_where_it_can_and_the_pi_takes_over_when_it_lost_it(turn, axes):
    hull = _Hull()
    hull.board = 'flies'
    assert _ahead(hull, turn=turn) and hull.sent == [(axes, 0.0)] and abs(hull.aside) < 0.02
    hull = _Hull()
    hull.board = 'gives up'
    assert _ahead(hull, turn=turn) and abs(hull.aside) < 0.08
    assert [s[0] for s in hull.sent] == [axes, 'turn' if turn else 'sway']      # asked once, then not again


@pytest.mark.parametrize('board', ['refuses', 'flies', 'gives up'])
def test_an_approach_ends_where_it_should_however_far_the_board_got(monkeypatch, board):
    hull = _Hull(at=(9.0, 1.0), swing=4.0)
    hull.board = board
    dsl = _VisionDSL(hull)
    since = lambda now, was: NS(forward_m=(now.x_m - was.x_m) * math.cos(math.radians(300.0))
                                + (now.y_m - was.y_m) * math.sin(math.radians(300.0)), right_m=0.0, blind_s=0.0)
    seen = hull.travel_at
    def travel_at(t):
        at = seen(t)
        at.since = lambda was: since(at, was)
        return at
    hull.travel_at = travel_at
    to_lens = lambda: 9.0 - (hull.n * math.cos(math.radians(300.0)) + hull.e * math.sin(math.radians(300.0))) - 0.3
    monkeypatch.setattr(_VisionDSL, '_steady_range', lambda *a: (to_lens(), 0.04))
    nearest = [99.0]
    for name in ('go_to_seen', 'move_distance'):
        def watched(*a, _f=getattr(hull, name), **k):
            try:
                return _f(*a, **k)
            finally:
                nearest[0] = min(nearest[0], to_lens())
        setattr(hull, name, watched)
    near, away = dsl._close_in('through', 'flare_yellow', 'flare_yellow', 'forward', width=1.5, err=20.0, gain=30.0,
                               speed=0.2, duration=60.0, fallback=None, stand=2.4)
    assert near and away == pytest.approx(2.4, abs=0.4) and nearest[0] > 2.3
    assert abs(hull.aside) < 0.1


def test_standing_where_it_was_to_stand_it_goes_no_nearer_for_a_better_range(monkeypatch):
    """Simulated, 2026-12-25: 16 cm of doubt at 2.7 m, a leg of -1 cm asked for, 11 s until the board gave up."""
    hull = _Hull(at=(2.7, 0.0), swing=0.0)
    hull.board = 'gives up'
    monkeypatch.setattr(_VisionDSL, '_steady_range', lambda *a: (2.4, 0.16))
    near, away = _VisionDSL(hull)._close_in('through', 'flare_yellow', 'flare_yellow', 'forward', width=1.5, err=20.0,
                                            gain=30.0, speed=0.2, duration=60.0, fallback=None, stand=2.4)
    assert near and away == pytest.approx(2.4) and not [s for s in hull.sent if 'ahead' in s[0]]


# --- `align` itself

def _align(hull, monkeypatch, steered=None, **kw):
    dsl = _VisionDSL(hull)
    dsl._resolve_target = lambda target, _cam: target
    dsl._orchestrate = lambda verb, *_a: steered.append(_a[2]) or VisionResult(True, 'ALIGNED', 0) \
        if steered is not None else pytest.fail('it chased the picture')
    monkeypatch.setattr('arati_vision.target_geometry.width_for', lambda n: 0.016 if n == 'flare_yellow' else math.nan)
    return dsl.align(kw.pop('target', 'flare_yellow'), camera='forward', **kw)


@pytest.mark.parametrize('board', ['refuses', 'flies'])
def test_a_plain_align_is_one_measured_move(monkeypatch, board):
    hull = _Hull()
    hull.board = board
    res = _align(hull, monkeypatch, lat=0)
    assert res.ok and len(hull.sent) == 1 and abs(hull.aside) < 0.03 and hull.held == 300.0
    assert res.last_err_px == pytest.approx(566.0 * abs(hull.aside) / 4.0, abs=2.0) and hull.recorded[3] is res
    hull = _Hull()
    hull.board = board
    assert _align(hull, monkeypatch, yaw=0, lat=0).ok and [s[0] for s in hull.sent] == ['turn']


def test_by_turning_alone_it_never_swims_aside(monkeypatch):
    hull = _Hull(at=(4.0, 0.19))                    # 2.7 degrees: under what a turn is made for
    assert _align(hull, monkeypatch, yaw=0, err=5).ok and hull.sent == []


def test_what_stays_aside_is_not_called_aligned(monkeypatch):
    hull = _Hull()
    hull.move_distance = lambda target, *a, **k: hull.sent.append(target)      # says it went, and did not
    res = _align(hull, monkeypatch, lat=0, duration=500.0)
    assert not res and res.reason == 'DRIFTED' and res.x_px == pytest.approx(566.0 / 4.0, abs=4.0) and res.saw_target


@pytest.mark.parametrize('kw', [{'lat': 40}, {'lat': 0, 'fwd': 30}, {'lat': 0, 'lock_on': True}, {'lat': 0, 'steer': True},
                                {'lat': 0, 'keep_mode': True}, {'lat': 0, 'target': 'person'}])
def test_what_a_place_cannot_say_is_steered_by_the_picture(monkeypatch, kw):
    hull, steered = _Hull(), []
    assert _align(hull, monkeypatch, steered, **kw).ok and len(steered) == 1 and hull.sent == []


def test_without_a_path_it_steers_with_all_its_time(monkeypatch):
    hull, steered = _Hull(), []
    hull.works = False
    assert _align(hull, monkeypatch, steered, lat=0, duration=20.0).ok and steered == [pytest.approx(20.0, abs=0.2)]


def test_a_hold_starts_from_where_the_move_ended(monkeypatch):
    hull, steered = _Hull(), []
    assert _align(hull, monkeypatch, steered, lat=0, hold=3.0, fire=9, duration=60.0).ok
    assert abs(hull.aside) < 0.03 and 3.0 < steered[0] < 60.0
