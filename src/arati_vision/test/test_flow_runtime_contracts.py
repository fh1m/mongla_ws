"""Actual flow callbacks must use one clock and one pixel coordinate model.

These do not construct a ROS node or run an executor. Messages and publishers
are boundaries; the callbacks, optics and velocity arithmetic are production.
"""
from collections import deque
import math
import threading
import time
from types import SimpleNamespace

import numpy as np
import cv2
import pytest

pytest.importorskip('sensor_msgs.msg')

from arati_vision.flow.flow_checks import FlowChecksMixin  # noqa: E402
from arati_vision.flow.flow_dive import FlowDiveMixin  # noqa: E402
from arati_vision.flow.flow_floor import FlowFloorMixin  # noqa: E402
from arati_vision.flow.flow_frame import FlowFrameMixin  # noqa: E402
from arati_vision.flow.flow_publish import FlowPublishMixin  # noqa: E402
from arati_vision.flow.flow_setup import FlowSetupMixin  # noqa: E402
from arati_vision.flow.flow_math import (  # noqa: E402
    DistanceAccumulator, Intrinsics, robust_flow, flow_dispersion,
)
from arati_vision.flow.flow_velocity import flow_velocity  # noqa: E402
from arati_vision.optics import RefractiveRectifier  # noqa: E402


class _Node(FlowFloorMixin, FlowDiveMixin, FlowFrameMixin, FlowSetupMixin, FlowChecksMixin, FlowPublishMixin):
    def __init__(self):
        self._pool_depth, self._floor_pts = 2., []
        self._depth_m = self._depth_t = None
        self._range_sigma_m = self._lens_below_baro = 0.
        self._medium, self._f_px, self._cal_problem = 'air', 500., ''
        self._allow_uncal, self._tile_height = False, None
        self._intr = self._refract = None
        self._rate_buf, self._yaw_rate_buf = deque(), deque()
        self._td, self._gy, self._gx, self._picture_sign = 0., -1., -1., 1.
        self._exposure_units, self._stamp_src = None, ''   # as flow_setup declares them
        self._rot_max, self._min_flow, self._max_disp = .8, .5, 5.
        self._n_ok = self._n_refused = self._n_heading_gap = 0
        self._n_tracks = self._last_quality = 0
        self._last_height = None
        self._acc = DistanceAccumulator()
        self._state_stamp_warned = False
        self._depth_hist = deque(maxlen=16)
        self.velocities, self.distances = [], []
        self._pub_dist = SimpleNamespace(publish=lambda m: self.distances.append(m.data))
        self._pub_debug = self._pub_quality = SimpleNamespace(publish=lambda m: None)
        self._slot = None
        self._slot_lock, self._slot_evt = threading.Lock(), threading.Event()
        self._seq = self._dropped = 0

    def get_logger(self):
        return SimpleNamespace(info=lambda *a: None, warning=lambda *a: None,
                               warn=lambda *a: None)

    def _vz_down(self):
        return None

    def _publish_velocity(self, v, *args):
        self.velocities.append((v.vx, v.vy))

    def _maybe_log(self, *args):
        pass


def _stamp(t):
    return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t-int(t))*1e9)))


def _gyro(t0, t1, *rate):
    """The board's 50 Hz rate stream from t0 to t1. Two samples seconds apart
    are refused now: flow needs the gyro to cover its interval (measured-bars §132)."""
    n = int(round((t1 - t0) / .02))
    return [(t0 + k * (t1 - t0) / n, *rate) for k in range(n + 1)]


def _interval(n, t):
    # A stream only moves forward: append what is newer than its last sample.
    last = n._rate_buf[-1][0] if n._rate_buf else -math.inf
    n._rate_buf.extend(r for r in _gyro(t - .2, t, 0., 0.) if r[0] > last)
    n._evaluate((0., 50.), .01, .2, t, 40)


@pytest.mark.parametrize('unstamped_frame', [False, True])
@pytest.mark.parametrize('yaw', [0., math.nan])
def test_fresh_state_and_frame_accumulate_nonzero_distance(yaw, unstamped_frame):
    n = _Node()
    now = time.time()
    n._on_state(SimpleNamespace(header=_stamp(now), depth_m=-1., yaw_deg=yaw))
    n._on_control(SimpleNamespace(data='start'))
    n._take(np.zeros((8, 8), np.uint8), _stamp(0 if unstamped_frame else now))
    _interval(n, n._slot[1])
    assert n.velocities[-1] == pytest.approx((.5, 0.))
    assert n.distances[-1] == pytest.approx(.1)


@pytest.mark.parametrize('loss', ['heading', 'refused_flow'])
def test_incomplete_distance_stays_unavailable_until_a_new_start(loss):
    n = _Node()
    now = time.time()
    msg = SimpleNamespace(header=_stamp(now), depth_m=-1., yaw_deg=0.)
    n._on_state(msg)
    n._on_control(SimpleNamespace(data='start'))
    _interval(n, now)
    assert n.distances[-1] == pytest.approx(.1)
    if loss == 'heading':
        n._on_state(SimpleNamespace(header=_stamp(now), depth_m=-1., yaw_deg=math.nan))
        _interval(n, now+.01)
    else:
        n._refuse('no measured interval')
    assert math.isnan(n.distances[-1])
    n._on_state(msg)
    _interval(n, now+.02)
    n._on_control(SimpleNamespace(data='stop'))
    assert math.isnan(n.distances[-1])
    n._on_control(SimpleNamespace(data='start'))
    _interval(n, now+.03)
    n._on_control(SimpleNamespace(data='stop'))
    assert n.distances[-1] == pytest.approx(.1)


def test_stop_without_an_interval_is_unknown():
    n = _Node()
    n._yaw_deg = None
    n._on_control(SimpleNamespace(data='start'))
    n._on_control(SimpleNamespace(data='stop'))
    assert math.isnan(n.distances[-1])


def _water_points(xy):
    # Independent forward Snell projection, floor depth exactly one metre.
    r = np.linalg.norm(xy, axis=1)
    sin_air = 1.333 * r / np.sqrt(1+r*r)
    fac = np.divide(sin_air/np.sqrt(1-sin_air*sin_air), r,
                    out=np.full_like(r, 1.333), where=r > 1e-12)
    return np.column_stack([320+513.94*xy[:, 0]*fac,
                            180+516.93*xy[:, 1]*fac]).astype(np.float32).reshape(-1, 1, 2)


@pytest.mark.parametrize('count,planar', [(6, True), (7, True), (8, True), (8, False)])
def test_fallback_and_fit_use_the_rectified_pixel_model(count, planar):
    xy = np.column_stack([np.linspace(.28, .32, count), np.tile([-.04, .04], count)[:count]])
    a, b = _water_points(xy), _water_points(xy + [.01, 0.])
    status = np.ones((count, 1), np.uint8)
    n = _Node()
    n._intr = Intrinsics(513.94, 516.93, 320., 180., np.zeros(5), 640, 360)
    n._undistort = True
    n._refract = RefractiveRectifier(n._intr.fx, n._intr.fy, 320., 180.)
    n._anchor_pts, n._use_planar = a, planar
    n._ransac_px, n._n_median_fallback, n._yaw_sign = 2., 0, -1.
    flow, used, disp = n._planar_refit(np.zeros((360, 640), np.uint8), b, status, .1,
                                     robust_flow(a, b, status), count, flow_dispersion(a, b, status))
    v = flow_velocity(*flow, .1, f_px=n._refract.f_ref, fy_px=n._refract.f_ref_y,
                      height_m=1., dispersion_px=disp)
    assert v.ok
    assert used == count
    assert v.vy == pytest.approx(-.1, abs=1e-5)   # the floor goes to starboard, the hull to port


@pytest.mark.parametrize('agree', [False, True])
def test_points_that_agree_on_no_motion_are_no_flow(agree):
    """A floor too dim to track gives points that each go their own way. Their
    median is a number, and it was the wrong one (measured-bars §138)."""
    rng = np.random.default_rng(4)
    a = rng.uniform([40., 40.], [600., 320.], (40, 2)).astype(np.float32).reshape(-1, 1, 2)
    b = a + np.float32([6., 9.]) + rng.uniform(-25., 25., a.shape).astype(np.float32) * (not agree)
    status = np.ones((40, 1), np.uint8)
    assert robust_flow(a, b, status) is not None          # the median would have answered
    n = _Node()
    n._intr = n._refract = None
    n._undistort, n._use_planar, n._ransac_px, n._yaw_sign = False, True, 2., -1.
    n._n_median_fallback = n._n_no_common_motion = 0
    flow, _, _ = n._planar_refit(np.zeros((360, 640), np.uint8), b, status, .1, (1., 1.), 40, 0.,
                                 anchor_points=a)
    if agree:
        assert flow == pytest.approx((6., 9.), abs=.01) and n._n_no_common_motion == 0
    else:
        assert flow is None and n._n_no_common_motion == 1 and n._n_median_fallback == 0


def _tracking_node(t, control=True):
    n = _Node()
    n._cam, n._medium = 'downward', 'water'
    n._intr = Intrinsics(500., 500., 160., 120., np.zeros(5), 320, 240)
    n._refract = RefractiveRectifier(500., 500., 160., 120.)
    n._f_px = n._refract.f_ref
    n._depth_m, n._depth_t, n._range_sigma_m = -1., time.monotonic(), .02
    n._control_velocity_enabled, n._control_velocity_time = control, time.monotonic()
    n._anchor_gray = n._anchor_pts = n._anchor_t = None
    n._want_pts, n._buckets, n._fb_px = 80, 4, 2.
    n._target_px, n._max_px, n._max_baseline, n._max_rot_rad = 8., 40., .75, .1
    n._frame_i = n._n_rot_anchor = n._n_median_fallback = n._n_no_common_motion = 0
    n._use_planar, n._undistort, n._ransac_px, n._yaw_sign = True, True, 2., -1.
    n._mid, n._exposure_units, n._stamp_src = True, 0., 'start'
    n._rate_buf.extend(_gyro(t - 1., t + 2., 0., 0.))
    n._yaw_rate_buf.extend(_gyro(t - 1., t + 2., 0.))
    n._cross_check_yaw = lambda *args: None
    n._cross_check_height = lambda: None
    n._read_the_floor = n._publish_tracks = lambda *args: None
    n.get_parameter = lambda name: SimpleNamespace(value=False)
    n.control_messages = []
    n._pub_control_vel = SimpleNamespace(publish=n.control_messages.append)
    return n


def _texture():
    pixels = np.random.default_rng(42).integers(0, 256, (240, 320), dtype=np.uint8)
    return cv2.GaussianBlur(pixels, (3, 3), 0)


def test_control_anchor_keeps_the_localization_measurements_and_baseline():
    t = time.time() - 1.
    off, on = _tracking_node(t, False), _tracking_node(t)
    texture = _texture()
    for i in range(21):
        gray = cv2.warpAffine(texture, np.float32([[1, 0, .5*i], [0, 1, 0]]), (320, 240))
        for n in (off, on):
            n._control_velocity_time = time.monotonic()
            n._process(gray, t+i*.04, i)
            n._process_control(gray, t+i*.04)
    assert on.velocities
    np.testing.assert_allclose(on.velocities, off.velocities, atol=1e-12)
    assert on.distances == off.distances
    assert on._anchor_t == off._anchor_t
    np.testing.assert_array_equal(on._anchor_pts, off._anchor_pts)
    assert on._n_ok == off._n_ok and on._n_refused == off._n_refused
    assert len(on.control_messages) >= 4
    assert not off.control_messages


def test_stationary_control_flow_is_measured_and_a_covered_lens_publishes_nothing():
    t = time.time() - 1.
    n = _tracking_node(t)
    n._last_rates = (50., 50.)
    texture = _texture()
    n._process_control(texture, t)
    n._process_control(texture, t+.13)
    assert len(n.control_messages) == 1
    message = n.control_messages[0]
    assert message.header.frame_id == 'arati'
    assert abs(message.twist.twist.linear.x) < 1e-5
    assert abs(message.twist.twist.linear.y) < 1e-5
    assert message.twist.covariance[0] > 0
    assert message.twist.covariance[0] < .001
    assert n._last_rates == (50., 50.)
    n._process_control(np.zeros_like(texture), t+.26)
    n._process_control(np.zeros_like(texture), t+.39)
    assert len(n.control_messages) == 1
    assert not n.velocities and n._n_refused == 0


def test_control_flow_expires_and_restarts_its_own_anchor():
    t = time.time() - 1.
    n = _tracking_node(t)
    texture = _texture()
    n._process_control(texture, t)
    n._control_velocity_time -= 2.
    n._process_control(texture, t+.13)
    assert n._control_anchor is None and not n.control_messages
    n._control_velocity_time = time.monotonic()
    n._process_control(texture, t+.26)
    assert not n.control_messages
    n._process_control(texture, t+.39)
    assert len(n.control_messages) == 1


@pytest.mark.parametrize('tile_age, expected', [(3., 0), (-.01, 0), (0., 1)])
def test_control_flow_requires_a_current_tile_height_when_no_floor_is_known(tile_age, expected):
    t = time.time() - .1
    n = _tracking_node(t)
    n._pool_depth, n._tile_height, n._tile_height_stamp = 0., .6, t-tile_age
    n._evaluate((.01, .01), .01, .13, t, 40, control=True)
    assert len(n.control_messages) == expected
    assert not n.velocities and n._n_refused == 0


# The gates between a tracked image and the board's estimator. Each is a way a
# control sample could go out that the board would take as metric velocity.
def _still_pair(n, t):
    texture = _texture()
    n._process_control(texture, t)
    n._process_control(texture, t+.13)


_STILL, _MOVING = ((.01, .01), .01), ((0., 5.), .3)      # (flow px, dispersion px)


@pytest.mark.parametrize('flow, disp', [_STILL, _MOVING])
def test_control_flow_is_withheld_when_the_height_has_no_stated_uncertainty(flow, disp):
    t = time.time() - .1
    n = _tracking_node(t)
    n._evaluate(flow, disp, .13, t, 40, control=True)
    assert len(n.control_messages) == 1          # the fixture's floor has a sigma
    guessed = _tracking_node(t)
    guessed._range_sigma_m = 0.                   # a constant pool depth, nothing measured
    guessed._evaluate(flow, disp, .13, t, 40, control=True)
    assert not guessed.control_messages


@pytest.mark.parametrize('flow, disp', [_STILL, _MOVING])
def test_control_flow_is_withheld_below_its_track_floor(flow, disp):
    t = time.time() - .1
    n = _tracking_node(t)
    n._evaluate(flow, disp, .13, t, 19, control=True)
    assert not n.control_messages
    n._evaluate(flow, disp, .13, t, 20, control=True)
    assert len(n.control_messages) == 1


@pytest.mark.parametrize('flow, disp', [_STILL, _MOVING])
def test_control_flow_is_withheld_while_the_hull_yaws_through_the_interval(flow, disp):
    t = time.time() - .1
    n = _tracking_node(t)
    n._yaw_rate_buf.clear()
    n._yaw_rate_buf.extend(_gyro(t - 1., t + 2., 1.))     # 1 rad/s: 0.13 rad in the window
    n._evaluate(flow, disp, .13, t, 40, control=True)
    assert not n.control_messages
    n._yaw_rate_buf.clear()                               # and with no yaw rate at all
    n._evaluate(flow, disp, .13, t, 40, control=True)
    assert not n.control_messages


def test_the_control_fit_leaves_the_localization_cross_checks_alone():
    t = time.time() - 1.
    n = _tracking_node(t)
    n._last_yaw_img, n._last_scale_rate = 123., 456.
    texture = _texture()
    for i in range(4):
        gray = cv2.warpAffine(texture, np.float32([[1, 0, 2.*i], [0, 1, 0]]), (320, 240))
        n._process_control(gray, t+i*.13)
    assert n.control_messages
    assert (n._last_yaw_img, n._last_scale_rate) == (123., 456.)


def _turning_run(rate_rad_s, turns_on, shift_px=1.0):
    """Frames at 30 Hz sliding `shift_px` per frame while turning about the
    principal point at `rate_rad_s`, with a gyro that says so."""
    t = time.time() - 1.
    n = _tracking_node(t)
    n._yaw_rate_buf.clear()
    n._yaw_rate_buf.extend(_gyro(t - 1., t + 2., rate_rad_s))
    n.get_parameter = lambda name: SimpleNamespace(value=(name == 'control_flow_turns' and turns_on))
    texture = _texture()
    # An arc: each frame the image turns about the principal point and then moves
    # along the same image axis, so the body velocity is constant while it turns.
    step = np.vstack([cv2.getRotationMatrix2D((160., 120.), math.degrees(rate_rad_s / 30.), 1.0),
                      [0., 0., 1.]])
    step[0, 2] += shift_px
    m = np.eye(3)
    for k in range(10):
        if k:
            m = step @ m
        gray = cv2.warpAffine(texture, m[:2], (320, 240), borderMode=cv2.BORDER_REFLECT)
        n._control_velocity_time = time.monotonic()
        n._process_control(gray, t + k / 30.)
    return [(m.twist.twist.linear.x, m.twist.twist.linear.y) for m in n.control_messages]


def test_a_turning_window_is_measured_by_the_rotation_fit_not_refused():
    straight = _turning_run(0.0, True)
    turning = _turning_run(0.5, True)          # 0.06 rad per window, past the 0.03 gate
    assert straight and turning
    vs, vt = np.mean(straight, axis=0), np.mean(turning, axis=0)
    assert np.hypot(*vs) > 0
    # 2 %: the arc is built turn-then-move per frame, half a step (0.8 %) off a
    # continuous one; without the half-rotation correction it reads 3.5 %.
    assert np.hypot(*(vt - vs)) < 0.02 * np.hypot(*vs)


def test_with_the_switch_off_a_turning_window_is_refused_as_before():
    assert _turning_run(0.5, False) == []
