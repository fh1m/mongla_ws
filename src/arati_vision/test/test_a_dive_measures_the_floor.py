"""The floor's depth from the picture and the barometer on the way down.

The truth is a camera drawn in 3D over a flat floor, going down with the pitch and
roll a real hull has. The flow node's own frame path runs on it with the wrong pool
depth typed in.
"""
import math
import time
from collections import Counter, deque
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip('sensor_msgs.msg')

from arati_vision.flow.dive_depth import ENOUGH, DiveDepth  # noqa: E402
from arati_vision.flow.flow_checks import FlowChecksMixin  # noqa: E402
from arati_vision.flow.flow_dive import DIVE_SIGMA_FRAC, FlowDiveMixin  # noqa: E402
from arati_vision.flow.flow_floor import FlowFloorMixin  # noqa: E402
from arati_vision.flow.flow_frame import FlowFrameMixin  # noqa: E402
from arati_vision.flow.flow_math import DistanceAccumulator, Intrinsics  # noqa: E402
from arati_vision.flow.flow_node import FlowVelocityNode  # noqa: E402
from arati_vision.flow.flow_publish import FlowPublishMixin  # noqa: E402
from arati_vision.flow.flow_setup import FlowSetupMixin  # noqa: E402

W, H, F = 640, 360, 500.0
FLOOR = 1.50                                      # metres below the surface
BOW_UP = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])


# --- the measurement ------------------------------------------------------- #

K = np.array([[250.0, 0, 159.5], [0, 250.0, 89.5], [0, 0, 1.0]])


def _floor_of(what):
    """4 x 2.4 m of floor at 1 mm a pixel, about -1 to 1."""
    x, y = np.meshgrid(np.arange(4000), np.arange(2400))
    if what == 'nothing':
        return np.zeros(x.shape, np.float32)
    if what == 'grain':             # at every size from 1 to 10 cm, and no repeat
        rng = np.random.default_rng(3)
        return sum(cv2.resize(rng.normal(0, 0.5, (2400 // c, 4000 // c)).astype(np.float32), (4000, 2400), interpolation=cv2.INTER_CUBIC)
                   for c in (10, 30, 100))
    pitch, line = {'tiles': (300, 9), 'mosaic': (25, 5)}[what]
    return -((x % pitch < line) | (y % pitch < line)).astype(np.float32)


def _drawn(what, floor=1.8, top=0.2, dive=0.4, sway=0.05, light=0.0, seconds=6.0, seed=1):
    """A camera going down over a floor, with light over it that is new in every picture. The speeds are
    as wrong as the flown ones were (WANDER: 0.007 heights a second, new ten times a second)."""
    rng, m, under = np.random.default_rng(seed), DiveDepth(K), _floor_of(what)
    for k in range(int(seconds * 10)):
        t = k / 10
        deep, at = top + dive * min(t / (seconds - 1), 1.0), sway * t
        h = floor - deep
        mm = 1000 * h / 250.0 / 4               # of floor in a quarter of a pixel: a pixel sees an area
        big = cv2.warpAffine(under, np.float32([[mm, 0, 2000 + 1000 * at - 640 * mm], [0, mm, 1200 - 360 * mm]]), (1280, 720),
                             flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REFLECT)
        glare = cv2.GaussianBlur(rng.normal(0, 1, (180, 320)), (0, 0), 2.0) * 70.0 * light
        picture = 100 + 25 * cv2.resize(big, (320, 180), interpolation=cv2.INTER_AREA) + glare + rng.normal(0, 1.5, (180, 320))
        m.add(np.clip(picture, 0, 255).astype(np.uint8), t, np.eye(3), 0.0, deep + rng.normal(0, 0.005))
        m.went(t, -sway / h + rng.normal(0, 0.007), rng.normal(0, 0.007), 0.0, deep)
    return m


@pytest.mark.parametrize('pattern', ['grain', 'tiles', 'mosaic'])
@pytest.mark.parametrize('floor', [1.4, 2.5])
def test_the_floor_is_found_over_anything(pattern, floor):
    """Square tiles repeat, and a second depth can fit one dive nearly as well (0.95 of the best, seed 1 at
    1.4 m). Then the answer must be unsure, and never sure of the wrong one."""
    sure = 0
    for seed in (1, 2, 3):
        got = _drawn(pattern, floor, dive=0.7, light=0.3, seed=seed).floor()
        assert got is None or abs(got.depth_m - floor) < 3 * got.sigma_m, got
        sure += got is not None and got.sigma_m <= DIVE_SIGMA_FRAC * (got.depth_m - 0.9)
    assert sure >= 2


def test_light_alone_is_not_a_floor():
    for seed in range(3):
        got = _drawn('nothing', light=1.0, seed=seed).floor()
        assert got is None or got.sigma_m > 0.1 * (got.depth_m - 0.6), got


def test_a_deeper_dive_is_a_surer_floor():
    small, large = (_drawn('grain', dive=d).floor() for d in (0.2, 0.8))
    assert large.sigma_m < 0.5 * small.sigma_m


def test_a_deep_start_reads_the_same_floor():
    """Heights are counted from where the dive began: counted from the surface, one 3 m down read 50 % too far."""
    got = _drawn('grain', floor=4.4, top=3.0, dive=0.7).floor()
    assert got is not None and abs(got.depth_m - 4.4) < min(3 * got.sigma_m, 0.12), got


def test_hovering_says_nothing_and_soon_costs_nothing():
    m = _drawn('grain', dive=0.0, seconds=12.0)
    assert m.floor() is None and m._seen <= 2 * ENOUGH


def test_a_lost_place_starts_again_and_keeps_what_was_said():
    m = _drawn('grain')
    said = m.floor()
    m.went(20.0, 0.0, 0.0, 0.0, 0.6)                # 14 s with no speed
    assert not m._sums and m.floor() == said


# --- the node -------------------------------------------------------------- #

class _Node(FlowFrameMixin, FlowSetupMixin, FlowChecksMixin, FlowFloorMixin,
            FlowDiveMixin, FlowPublishMixin):
    height_source = FlowVelocityNode.height_source
    _vz_down = FlowVelocityNode._vz_down

    def __init__(self, typed, spread, top=1.0, on=True):
        self._pool_depth, self._range_sigma_m, self._floor_pts = typed, spread, []
        self._depth_m = self._depth_t = self._tile_height = self._last_height = None
        self._lens_below_baro, self._medium = 0.1, 'air'
        self._f_px, self._cal_problem, self._allow_uncal = F, '', False
        self._intr = Intrinsics(fx=F, fy=F, cx=W / 2, cy=H / 2, dist=[0.] * 5)
        self._refract, self._undistort = None, True
        self._rate_buf, self._yaw_rate_buf = deque(maxlen=128), deque(maxlen=128)
        self._td, self._picture_sign = 0., top
        self._gy = self._gx = -top
        self._exposure_units, self._stamp_src, self._mid = None, '', True
        self._rot_max, self._min_flow, self._max_disp = .8, .0, 5.
        self._n_ok = self._n_refused = self._n_tracks = self._last_quality = 0
        self._n_median_fallback = self._n_no_common_motion = self._frame_i = 0
        self._acc, self._depth_hist = DistanceAccumulator(), deque(maxlen=16)
        self._state_stamp_warned, self._last_yaw_img = False, math.nan
        self._anchor_gray = self._anchor_pts = self._anchor_t = None
        self._buckets, self._want_pts, self._n_rot_anchor = 4, 80, 0
        self._target_px, self._max_px, self._max_baseline = 8.0, 25.0, 0.75
        self._max_rot_rad, self._fb_px = math.radians(6.0), 2.0
        self._use_planar, self._ransac_px, self._yaw_sign = True, 2.0, -1.0
        self._tile_m, self._lane_lines = 0.0, False
        self._pub_dist = self._pub_debug = self._pub_quality = SimpleNamespace(
            publish=lambda m: None)
        self._distance_incomplete = False
        self.said, self.speeds = [], []
        self._dive_on = on
        self._setup_dive()
        self._setup_still()
        self._cam, self._control_velocity_enabled, self._intr_wh = 'downward', True, (W, H)
        self._control_held, self._control_why, self._control_sent = Counter(), '', 0
        self._say_the_board_waits = lambda t: None
        self._publish_control_velocity = lambda v, *a: self.told.append((v.vx, v.vy))
        self.told = []

    def get_parameter(self, name):
        return SimpleNamespace(value=False)

    def get_logger(self):
        return SimpleNamespace(info=self.said.append, warning=self.said.append,
                               warn=self.said.append)

    def _publish_velocity(self, v, *a):
        self.speeds.append((v.vx, v.vy))

    def _publish_tracks(self, *a):
        pass

    def _cross_check_yaw(self, *a):
        pass

    def _maybe_log(self):
        pass


def _body(roll, pitch):
    c, s = math.cos, math.sin
    return (np.array([[c(pitch), 0, s(pitch)], [0, 1, 0], [-s(pitch), 0, c(pitch)]])
            @ np.array([[1, 0, 0], [0, c(roll), -s(roll)], [0, s(roll), c(roll)]]))


def _dive(node, monkeypatch, top=1.0, speed=0.06, tilt=math.radians(3.0), seconds=6.0):
    """The hull goes from 0.2 to 0.7 m down, pitching and drifting ahead."""
    rng = np.random.default_rng(5)
    small = rng.uniform(40, 220, (300, 300)).astype(np.float32)
    floor = cv2.resize(small, (3000, 3000), interpolation=cv2.INTER_CUBIC)   # 2 mm/px
    cam = BOW_UP @ np.diag([top, top, 1.0])
    clock = [1000.0]
    monkeypatch.setattr(time, 'time', lambda: clock[0])
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0] - 900.0)
    late, corners = [], np.float32([[0, 0], [W, 0], [W, H], [0, H]])

    def pose(u):
        depth = 0.2 + 0.5 * min(max(u - 0.3, 0.0) / (seconds - 0.8), 1.0)
        return depth, tilt * math.sin(1.7 * u) / 2, tilt * math.sin(2.3 * u)

    def stamp(u):
        t = 1000.0 + u
        return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9)))

    def seen(u):
        depth, roll, pitch = pose(u)
        rays = np.c_[(corners - [W / 2, H / 2]) / F, np.ones(4)] @ (_body(roll, pitch) @ cam).T
        at = rays[:, :2] / rays[:, 2:] * (FLOOR - depth - node._lens_below_baro) + [speed * u, 0.0]
        m = cv2.getPerspectiveTransform(corners, np.float32(np.c_[at[:, 1], at[:, 0]] / 0.002 + 1500))
        img = cv2.warpPerspective(floor, m, (W, H), flags=cv2.INTER_AREA | cv2.WARP_INVERSE_MAP)
        return np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)

    for k in range(int(seconds * 100)):
        u = k / 100.0
        clock[0] = 1000.0 + u
        depth, roll, pitch = pose(u)
        if k % 2 == 0:
            _, r2, p2 = pose(u + .001)
            node._rate_buf.append((1000.0 + u, (p2 - pitch) / .001, (r2 - roll) / .001))
            node._yaw_rate_buf.append((1000.0 + u, 0.0))
            cr, sr, cp, sp = (f(a / 2) for a in (roll, pitch) for f in (math.cos, math.sin))
            node._on_attitude(SimpleNamespace(
                header=stamp(u), orientation_covariance=[0.0] * 9,
                orientation=SimpleNamespace(w=cr * cp, x=sr * cp, y=cr * sp, z=-sr * sp)))
        if k % 5 == 0:
            late.append(SimpleNamespace(header=stamp(u), yaw_deg=0.0,
                                        depth_m=-(depth + rng.normal(0, .005))))
        if k % 5 == 3 and len(late) > 1:           # depth reaches the node 80 ms old
            node._on_state(late.pop(0))
        if k % 4 == 0:
            img = seen(u)
            node._process(img, 1000.0 + u, k)
        if k % 2 == 0:
            node._control_velocity_time = time.monotonic()
            node._still_see(cv2.cvtColor(seen(u), cv2.COLOR_GRAY2BGR), 1000.0 + u)
            node._still_work()
            node._dive_work()


@pytest.mark.parametrize('top', [1.0, -1.0])
def test_the_node_finds_the_floor_with_the_wrong_pool_typed_in(top, monkeypatch):
    n = _Node(typed=2.2, spread=0.3, top=top)
    _dive(n, monkeypatch, top=top)
    floor = n._dive_floor()
    assert floor is not None, n.said[-3:]
    assert floor[0] == pytest.approx(FLOOR, abs=0.05)
    assert abs(floor[0] - FLOOR) < 3.0 * floor[1]
    assert n.height_source() == 'dive'
    # The speed was wrong by the typed pool's height, and is right once it dived.
    for speeds in (n.speeds, n.told):
        assert np.median([v[0] for v in speeds[-5:]]) == pytest.approx(0.06, rel=0.12)


def test_a_floor_nobody_typed_is_found_too(monkeypatch):
    n = _Node(typed=math.nan, spread=0.0)
    assert n._scale_ready()[0] is False and n.height_source() == 'none'
    _dive(n, monkeypatch)
    assert n._scale_ready()[0] is True and n.height_source() == 'dive'


def test_a_sure_pool_depth_is_kept_and_a_wrong_one_is_named(monkeypatch):
    n = _Node(typed=2.2, spread=0.0)              # typed as exact: it stays in use
    _dive(n, monkeypatch)
    assert n.height_source() == 'pool_depth'
    assert sum('FLOOR DEPTH DISAGREES' in s for s in n.said) == 1


def test_the_switch_turns_it_off(monkeypatch):
    n = _Node(typed=2.2, spread=0.3, on=False)
    _dive(n, monkeypatch, seconds=2.0)
    assert n._dive_best is None and not n._dive_wait and n.height_source() == 'pool_depth'
