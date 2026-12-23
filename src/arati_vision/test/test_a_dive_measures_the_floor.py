"""The floor's depth from the picture and the barometer on the way down.

The truth is a camera drawn in 3D over a flat floor, going down with the pitch and
roll a real hull has. The flow node's own frame path runs on it with the wrong pool
depth typed in.
"""
import math
import time
from collections import deque
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip('sensor_msgs.msg')

from arati_vision.flow.dive_floor import DiveFloor  # noqa: E402
from arati_vision.flow.flow_checks import FlowChecksMixin  # noqa: E402
from arati_vision.flow.flow_dive import FlowDiveMixin  # noqa: E402
from arati_vision.flow.flow_floor import FlowFloorMixin  # noqa: E402
from arati_vision.flow.flow_frame import FlowFrameMixin  # noqa: E402
from arati_vision.flow.flow_math import DistanceAccumulator, Intrinsics  # noqa: E402
from arati_vision.flow.flow_node import FlowVelocityNode  # noqa: E402
from arati_vision.flow.flow_publish import FlowPublishMixin  # noqa: E402
from arati_vision.flow.flow_setup import FlowSetupMixin  # noqa: E402

W, H, F = 640, 360, 500.0
FLOOR = 1.50                                      # metres below the surface
BOW_UP = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])


# --- the fit --------------------------------------------------------------- #

def _run(rng, dive, floor=1.8, start=0.3, n=24, growth_sd=1e-3, depth_sd=0.010):
    d = np.linspace(start, start + dive, n)
    seen = d + rng.normal(0, depth_sd, n)
    f = DiveFloor()
    for k in range(n - 1):
        g = math.log((floor - d[k]) / (floor - d[k + 1])) + rng.normal(0, growth_sd)
        f.add(k * .25, (k + 1) * .25, (g, growth_sd, 0.0), seen[k], seen[k + 1])
    return f.floor


@pytest.mark.parametrize('dive', [0.2, 0.4, 0.8])
def test_the_error_is_the_size_it_says(dive):
    rng = np.random.default_rng(1)
    got = [_run(rng, dive) for _ in range(40)]
    z = [(g.depth_m - 1.8) / g.sigma_m for g in got if g is not None]
    assert len(z) >= 36
    assert np.sqrt(np.mean(np.square(z))) < 1.2 and max(map(abs, z)) < 4.0


def test_a_deeper_dive_is_a_surer_floor():
    rng = np.random.default_rng(2)
    small, large = _run(rng, 0.2), _run(rng, 0.8)
    assert large.sigma_m < 0.5 * small.sigma_m
    assert abs(large.depth_m - 1.8) < 0.08


def test_a_dive_too_small_to_tell_is_not_a_low_floor():
    """A line fitted through these points reads as little as a tenth of the height."""
    rng = np.random.default_rng(3)
    for _ in range(40):
        g = _run(rng, 0.06, n=8, growth_sd=4e-3)
        assert g is None or abs(g.depth_m - 1.8) < 3.0 * g.sigma_m


def test_a_break_starts_again_and_keeps_the_best():
    rng = np.random.default_rng(4)
    f = DiveFloor()
    d = np.linspace(0.3, 0.9, 20)
    for k in range(19):
        f.add(k, k + 1, (math.log((1.8 - d[k]) / (1.8 - d[k + 1])) + rng.normal(0, 5e-4),
                         1e-3, 0.0), d[k], d[k + 1])
    best = f.best
    f.add(40.0, 41.0, None, 0.9, 0.9)
    assert f.best == best and len(f._d) == 0
    f.moved(10.0)                                 # the floor there is another floor
    assert f.floor.sigma_m > best.sigma_m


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
            rays = np.c_[(corners - [W / 2, H / 2]) / F, np.ones(4)] @ (_body(roll, pitch) @ cam).T
            drop = FLOOR - depth - node._lens_below_baro
            at = rays[:, :2] / rays[:, 2:] * drop + [speed * u, 0.0]
            src = np.float32(np.c_[at[:, 1], at[:, 0]] / 0.002 + 1500)
            m = cv2.getPerspectiveTransform(corners, src)
            img = cv2.warpPerspective(floor, m, (W, H), flags=cv2.INTER_AREA | cv2.WARP_INVERSE_MAP)
            img = np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)
            node._process(img, 1000.0 + u, k)


@pytest.mark.parametrize('top', [1.0, -1.0])
def test_the_node_finds_the_floor_with_the_wrong_pool_typed_in(top, monkeypatch):
    n = _Node(typed=2.2, spread=0.3, top=top)
    _dive(n, monkeypatch, top=top)
    f, floor = n._dive.floor, n._dive_floor()
    assert floor is not None, n.said[-3:]
    assert floor[0] == pytest.approx(FLOOR, abs=0.05)
    assert abs(floor[0] - FLOOR) < 3.0 * floor[1] and f.dive_m > 0.3
    assert n.height_source() == 'dive'
    # The speed was wrong by the typed pool's height, and is right once it dived.
    assert np.median([v[0] for v in n.speeds[-5:]]) == pytest.approx(0.06, rel=0.12)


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
    assert n._dive.best is None and n.height_source() == 'pool_depth'
