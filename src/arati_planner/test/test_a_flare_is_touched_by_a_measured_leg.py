"""`vision.touch`: centre on a thin pole, close in by halves, then a measured leg into it.

The hull is played: it stands `z` metres from the pole, a range is read off a box that may be
too wide or too narrow, and each leg moves it. What must hold is where the bow ends.
"""
import logging
import math

import pytest

from arati_control.flow_path import Leg
from arati_interfaces.action import Move
from arati_planner import stand, swim
from arati_planner.client import MoveFailed
from arati_planner.vision_dsl import VisionResult, _VisionDSL
from arati_vision.box_place import box_place

F_PX, WIDE_M = 566.0, 0.016        # the forward lens in water at 640 px; a bump flare
K = [[F_PX, 0.0, 320.0], [0.0, F_PX, 240.0], [0.0, 0.0, 1.0]]


class _Travel:
    samples = 0         # no places on it: lining up is `align`'s here, and `stand.py`'s in its own tests

    def __init__(self, at):
        self.at = at

    def since(self, mark):
        return Leg(self.at - mark.at, 0.0, 0.0, 0.0, 0.0)


class _Hull:
    camera, target, TALL_M = 'forward', 'flare_red', 0.84

    turned, aside = (), 0.0

    def __init__(self, z, extra_px=0.0, stops=(), sees=True):
        self.start, self.at, self.extra, self.stops = z, 0.0, extra_px, list(stops)
        self.sees, self.sent, self.deepest = sees, [], 0.0
        self.log = logging.getLogger('t')

    @property
    def z(self):
        return self.start - self.at

    def range_to(self, name, camera, width_m):
        if not self.sees:
            return None
        wide, tall = F_PX * width_m / self.z + self.extra, F_PX * self.TALL_M / self.z + self.extra
        got = box_place(None, K, (320.0, 240.0, wide, tall), width_m, self.TALL_M, 480.0)
        return got.range_m, got.sd_m

    _img_size = {'forward': (640.0, 480.0)}

    def _lens_on_hull(self, _cam):
        return 0.0, 0.0, 0.0

    def tell_detections(self, camera, told):        # what the camera finds in the next second
        if self.z > 0.05:
            tall = min(480.0, F_PX * self.TALL_M / self.z)
            x = 320.0 + F_PX * math.tan(math.radians(self.aside))
            for k in range(6):
                told(float(k), [(self.target, x, 240.0, 14.0, tall, 0.8)])

    def stop_telling(self, camera, told):
        pass

    def _box_place(self, camera, box, width_m):
        return 1.0, 0.1, math.degrees(math.atan((box[1] - 320.0) / F_PX))

    def yaw_left(self, degrees):
        self.turned, self.aside = (*self.turned, -degrees), 0.0

    def yaw_right(self, degrees):
        self.turned, self.aside = (*self.turned, degrees), 0.0

    def _record_vision(self, *a):
        self.sent.append(('row', a[0], a[3].reason))

    def travel(self):
        return _Travel(self.at)

    def _go(self, metres):
        self.at += metres
        self.deepest = max(self.deepest, self.at - self.start)

    def move_distance(self, target, speed_mps, timeout):
        self.sent.append(('leg', round(target, 2)))
        if self.stops:
            went, code = self.stops.pop(0)
            self._go(went)
            raise MoveFailed('stopped', code)
        self._go(target)

    def move_forward(self, seconds, gain):
        self.sent.append(('timed', round(seconds, 1)))

    def move_back(self, seconds, gain):
        self.sent.append(('timed back', round(seconds, 1)))


@pytest.fixture
def touch(monkeypatch):
    def _touch(hull, near=()):
        near = list(near)
        monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)
        monkeypatch.setattr(stand, 'LOOK_S', 0.01)
        monkeypatch.setattr(swim._time, 'sleep', lambda s: None)
        monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: hull.sent.append('align') or (
            near.pop(0) if near else VisionResult(True, 'ALIGNED', saw_target=True)))
        return _VisionDSL(hull).touch('flare_red', width=WIDE_M)
    return _touch


@pytest.mark.parametrize('z', [0.6, 0.9, 1.5, 3.0])
@pytest.mark.parametrize('extra_px', [-1.0, 0.0, 1.0, 3.0])
def test_the_bow_goes_into_the_pole_and_comes_clear_again(touch, z, extra_px):
    hull = _Hull(z, extra_px)
    res = touch(hull)
    assert res and res.committed and res.reason == 'ESTIMATED_CROSSING'
    assert 0.0 < hull.deepest <= 0.6, 'past where the pole stands, and not far'
    assert hull.z > 0.15, 'backed off clear of it'
    assert hull.sent[-1] == ('row', 'touch', 'ESTIMATED_CROSSING')


def test_a_flare_that_still_stands_ahead_was_not_reached(touch):
    """Flown 2026-12-25 (simulator): read at 2.99 m where it stood 3.77 m off, blue filled the picture from top to
    foot 0.46 m ahead after the push, and the hull backed off and called it touched. So did a run before it, at 0.23 m."""
    hull = _Hull(3.77)
    hull.range_to = lambda name, camera, width_m: (hull.z - 0.78, 0.09)
    assert touch(hull).committed and hull.deepest > 0.0
    hull = _Hull(3.77)                      # and it is turned to when the bow has swung off it
    hull.range_to, hull.aside = lambda name, camera, width_m: (hull.z - 0.78, 0.09), 9.0
    assert touch(hull) and hull.turned == (pytest.approx(9.0, abs=0.1),)


def test_what_never_gets_nearer_is_not_pushed_at_for_ever(touch):
    hull = _Hull(3.0)
    hull.tell_detections = lambda camera, told: [told(float(k), [('flare_red', 320.0, 240.0, 14.0, 480.0, 0.8)])
                                                 for k in range(6)]
    res = touch(hull)
    assert not res and res.reason == 'COMMIT_UNVERIFIED', 'it stands there still, so nothing is claimed'
    assert hull.deepest < 2.0


def test_no_hop_reaches_the_pole_before_the_last_leg(touch):
    hull = _Hull(9.0, extra_px=-1.0)
    touch(hull)
    legs = [m for s in hull.sent if s[0] == 'leg' for m in s[1:]]
    assert len(legs) >= 3 and sum(legs[:-2]) < 9.0


def test_a_flare_three_metres_off_is_one_leg(touch):
    """Its height says where it stands to 0.1 m from there; its width did from 0.7 m."""
    hull = _Hull(3.0, extra_px=1.0)
    assert touch(hull)
    assert [s if s == 'align' else s[0] for s in hull.sent] == ['align', 'leg', 'leg', 'row']      # in, and off again


def test_a_pole_that_goes_out_of_sight_close_in_is_finished_on_its_last_range(touch):
    hull = _Hull(0.9)
    res = touch(hull, [VisionResult(True, 'ALIGNED', saw_target=True), VisionResult(False, 'LOST')])
    assert res and hull.deepest == pytest.approx(0.3, abs=0.02)


def test_only_the_first_look_searches(monkeypatch):
    """A search swims ahead a metre at a time, and after a hop the pole is nearer than that."""
    asked, hull = [], _Hull(0.9)
    monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: asked.append(k['fallback'])
                        or VisionResult(True, 'ALIGNED', saw_target=True))
    look = object()
    _VisionDSL(hull).touch('flare_red', width=WIDE_M, fallback=look)
    assert asked == [look, None]


@pytest.mark.parametrize('near', [
    [VisionResult(False, 'LOST')],
    [VisionResult(True, 'ALIGNED', saw_target=True), VisionResult(False, 'TIMEOUT')]])
def test_a_pole_lost_on_the_way_in_is_not_pushed_at(touch, near):
    hull = _Hull(9.0)
    res = touch(hull, near)
    assert not res and not res.committed and hull.deepest == 0.0


def test_a_box_gone_before_it_is_ranged_is_not_pushed_at(touch):
    hull = _Hull(0.9, sees=False)
    res = touch(hull)
    assert not res and not res.committed and hull.sent == ['align']


def test_a_last_leg_nobody_measured_claims_nothing(touch):
    hull = _Hull(0.6, stops=[(0.0, Move.Result.DENIED)])
    res = touch(hull)
    assert not res and res.committed and res.reason == 'COMMIT_UNVERIFIED'
    assert any(s[0] == 'timed' for s in hull.sent)


def test_after_a_hop_on_a_clock_a_pole_out_of_sight_is_not_pushed_at(touch):
    hull = _Hull(0.9, stops=[(0.0, Move.Result.DENIED)])
    res = touch(hull, [VisionResult(True, 'ALIGNED', saw_target=True), VisionResult(False, 'LOST')])
    assert not res and not res.committed and hull.deepest == 0.0


def test_a_leg_astern_that_is_stopped_is_asked_for_the_rest(monkeypatch):
    monkeypatch.setattr(swim._time, 'sleep', lambda s: None)
    hull = _Hull(3.0, stops=[(-0.3, Move.Result.FAILED)])
    assert swim.swim(hull, -0.8) == (0.0, False)
    assert hull.sent == [('leg', -0.8), ('leg', -0.5)] and hull.at == pytest.approx(-0.8)


# ── `vision.over`: the same closing in, to put the downward lens above a drum ──

BETWEEN_M = 0.25                    # the forward lens ahead of the downward one


@pytest.fixture
def over(monkeypatch):
    def _over(hull, near=()):
        near = list(near)
        hull._lens_on_hull = lambda cam: ((0.30 if cam == 'forward' else 0.30 - BETWEEN_M), 0.0, 0.0)
        monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)
        monkeypatch.setattr(swim._time, 'sleep', lambda s: None)
        monkeypatch.setattr(_VisionDSL, '_resolve_camera', lambda s, cam: cam)
        monkeypatch.setattr(_VisionDSL, 'align', lambda s, *a, **k: hull.sent.append(k['camera']) or (
            near.pop(0) if near else VisionResult(True, 'ALIGNED', saw_target=True)))
        return _VisionDSL(hull).over('drum_blue', width=0.6)
    return _over


@pytest.mark.parametrize('z', [3.2, 5.0, 9.5])
@pytest.mark.parametrize('extra_px', [-3.0, 0.0, 3.0])
def test_the_downward_lens_ends_above_the_drum(over, monkeypatch, z, extra_px):
    monkeypatch.setattr(f'{__name__}.WIDE_M', 0.6)
    hull = _Hull(z, extra_px)
    assert over(hull).committed
    assert hull.at == pytest.approx(z + BETWEEN_M, abs=0.2), 'inside what the downward camera sees'
    assert set(s for s in hull.sent if isinstance(s, str)) == {'forward'}


def test_a_drum_never_seen_is_not_swum_at(over):
    hull = _Hull(9.5)
    assert not over(hull, [VisionResult(False, 'LOST')]).committed and hull.at == 0.0


def test_a_leg_to_port_is_counted_sideways(monkeypatch):
    class _Sway(_Hull):
        def move_distance(self, target, speed_mps, timeout, target_name='surge'):
            self.sent.append((target_name, round(target, 2)))
            self.at += -0.4 if len(self.sent) == 1 else target
            if len(self.sent) == 1:
                raise MoveFailed('stopped', Move.Result.FAILED)

        def travel(self):
            at = self.at

            class _T:
                def __init__(self):
                    self.at = at

                def since(self, mark):
                    return Leg(0.0, self.at - mark.at, 0.0, 0.0, 0.0)
            return _T()
    monkeypatch.setattr(swim._time, 'sleep', lambda s: None)
    hull = _Sway(3.0)
    assert swim.swim(hull, -1.0, axis='sway') == (0.0, False)
    assert hull.sent == [('sway', -1.0), ('sway', -0.6)]


def test_a_drum_gone_under_the_picture_is_not_waited_for(monkeypatch, over):
    """The floor leaves the forward picture 3 m short: one flight stood there for 65 s."""
    monkeypatch.setattr(f'{__name__}.WIDE_M', 0.6)
    hull, looks = _Hull(6.0), []

    def align(self, *a, duration, **k):
        looks.append(duration)
        hull.sees = hull.z > 3.0
        return VisionResult(hull.sees, 'ALIGNED' if hull.sees else 'TIMEOUT', saw_target=hull.sees)
    over(hull)                          # sets the lenses and the swimmer up
    hull = _Hull(6.0)
    hull._lens_on_hull = lambda cam: ((0.30 if cam == 'forward' else 0.30 - BETWEEN_M), 0.0, 0.0)
    monkeypatch.setattr(_VisionDSL, 'align', align)
    assert _VisionDSL(hull).over('drum_blue', width=0.6, duration=120).committed
    assert looks[0] > 100 and looks[1:] == [_VisionDSL.LOOK_S]
    assert hull.at == pytest.approx(6.0 + BETWEEN_M, abs=0.05)


def test_the_map_of_the_run_is_believed_over_one_poor_look(touch):
    """Simulated, 2026-12-25: the yellow flare known to 0.1 m by 96 looks, read to 0.49 m by the last one alone.
    The hull went half the way, lost the pole over the edge of the picture and gave the flare up."""
    from arati_planner.dsl_around import Stands

    def fly(ago):
        hull = _Hull(1.7)
        hull.range_to = lambda name, camera, width_m: (2.6, 0.49)
        hull._lens_on_hull = lambda _cam: (0.3, 0.0, 0.01)
        hull.around = lambda name: [Stands(name, hull.z + 0.3, 0.0, 0.1, ago, 96, '', 1, 0.0, 0.0)]
        return hull, touch(hull, [VisionResult(True, 'ALIGNED', saw_target=True), VisionResult(False, 'LOST')])
    hull, res = fly(ago=0.2)
    assert res.committed and hull.deepest == pytest.approx(0.3, abs=0.02)
    _, res = fly(ago=9.0)               # an old place is no look: the box is all there is, as before
    assert not res
