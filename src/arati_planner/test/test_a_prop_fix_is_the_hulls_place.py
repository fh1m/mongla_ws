"""A camera sees a prop from its lens, and the filter wants the hull (BUGS B-189).

The forward lens sits 0.31 m ahead of the board. A fix that skips the arm is that far off
along the bow, whichever way the bow points, and claims a centimetre.
"""
import math
from types import SimpleNamespace as NS

import pytest

from arati_localization import frames
from arati_localization.course_map import Course, Prop
from arati_planner.arati_dsl import AratiMission
from arati_planner.dsl_position import WhereMixin

ARM = (0.308, 0.001)


class _Mission(WhereMixin):
    """Sees exactly what a lens at the hull's true place would."""

    def __init__(self, hull, heading, props, yaw_sigma=0.0):
        self.hull, self.heading, self.camera = hull, heading, 'forward'
        self._course = Course('t', {n: Prop(name=n, x_m=x, y_m=y, depth_m=None, bearing_deg=None,
                                            detect_class=n, measured=True, note='')
                                    for n, (x, y) in props.items()}, source='t', pool={})
        self._heading_offset, self.sent = 0.0, []
        self.log = NS(info=lambda *a: None, warning=lambda *a: None)
        c = [0.0] * 36
        c[35] = math.radians(yaw_sigma) ** 2
        self._odom = NS(pose=NS(covariance=c))
        s, k = math.sin(math.radians(heading)), math.cos(math.radians(heading))
        self.lens = (hull[0] + ARM[0] * k - ARM[1] * s, hull[1] + ARM[0] * s + ARM[1] * k)

    def _to(self, name):
        p = self._course.props[name]
        return p.x_m - self.lens[0], p.y_m - self.lens[1]

    def absolute_heading(self):
        return self.heading

    def bearing_to(self, name, camera=None, **_):
        dx, dy = self._to(name)
        return math.degrees(math.atan2(dy, dx)) % 360.0

    def range_to(self, name, camera=None, **_):
        return math.hypot(*self._to(name)), 0.02

    def _records(self, cam, age):
        return []

    def _odom_fresh(self, timeout):
        return True

    def _publish_fix(self, x, y, sigma=None, camera=None):
        self.sent.append((x, y, sigma))


@pytest.fixture(autouse=True)
def _arm(monkeypatch):
    monkeypatch.setattr(frames, 'load', lambda *a: frames.Offsets(
        downward_cam=(0.01, 0.0, 0.1), forward_cam=(*ARM, 0.05), baro=None))
    monkeypatch.setattr(WhereMixin, '_calibrated', lambda self, cam: True)


@pytest.mark.parametrize('heading', [0.0, 90.0, 180.0, 217.0])
def test_one_prop_places_the_hull_not_the_lens(heading):
    m = _Mission((3.0, 1.0), heading, {'gate': (6.0, 2.0)})
    got = AratiMission.fix_from_prop(m, 'gate')
    assert (got.x_m, got.y_m) == pytest.approx((3.0, 1.0), abs=1e-6)
    assert m.sent[0][:2] == pytest.approx((3.0, 1.0), abs=1e-6)


def test_two_props_place_the_hull_too():
    m = _Mission((3.0, 1.0), 180.0, {'a': (6.0, 3.0), 'b': (6.0, -2.0)})
    got = AratiMission.fix_position(m)
    assert (got.x_m, got.y_m) == pytest.approx((3.0, 1.0), abs=1e-6)
    assert m.sent[0][:2] == pytest.approx((3.0, 1.0), abs=1e-6)


def test_an_unmeasured_mount_is_paid_for_in_sigma(monkeypatch):
    monkeypatch.setattr(frames, 'load', lambda *a: frames.Offsets(None, None, None))
    m = _Mission((3.0, 1.0), 0.0, {'gate': (6.0, 2.0)})
    AratiMission.fix_from_prop(m, 'gate')
    x, y, sigma = m.sent[0]
    assert math.hypot(x - 3.0, y - 1.0) < sigma


def test_a_heading_error_swings_the_fix_and_the_sigma_says_so():
    m = _Mission((0.0, 0.0), 0.0, {'gate': (6.0, 0.0)}, yaw_sigma=2.0)
    AratiMission.fix_from_prop(m, 'gate')
    assert m.sent[0][2] == pytest.approx(math.hypot(0.02, (6.0 - ARM[0]) * math.radians(2.0)), rel=0.02)


class _Picture:
    """A 640 px picture with one box, `(name, cx, cy, w, h, score)`, through a plain pinhole."""
    camera, medium, _cam_d = 'forward', 'air', {}
    _img_size, _cam_k = {'forward': (640.0, 360.0)}, {'forward': (500.0, 500.0, 320.0, 180.0)}

    def __init__(self, x0, x1):
        self.boxes = [('gate', (x0 + x1) / 2, 180.0, x1 - x0, 100.0, 0.9)]

    def _records(self, cam, age):
        return self.boxes

    def _subscribe_detections(self, cam): ...
    def _pump_detections(self, cam): ...


@pytest.mark.parametrize('x0, x1, whole', [
    (200, 400, True), (20, 300, True), (0, 200, False), (3, 200, False),
    (450, 640, False), (450, 636, False)])
def test_a_prop_cut_off_by_the_side_gives_no_range(x0, x1, whole):
    """Placed 0.5 m too far with a claimed sigma of 2 cm (BUGS B-190)."""
    got = AratiMission.range_to(_Picture(x0, x1), 'gate', width_m=1.5)
    assert (got is not None) is whole
    assert WhereMixin._whole(_Picture(x0, x1), 'gate', 'forward') is whole


def test_a_cut_off_prop_is_left_out_of_a_two_prop_fix(monkeypatch):
    m = _Mission((3.0, 1.0), 0.0, {'a': (6.0, 3.0), 'b': (6.0, -2.0)})
    monkeypatch.setattr(WhereMixin, '_whole', lambda self, cls, cam: cls != 'b')
    assert not AratiMission.fix_position(m).ok and not m.sent
