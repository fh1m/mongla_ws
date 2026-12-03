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
import pytest

pytest.importorskip('sensor_msgs.msg')

from mongla_vision.flow.flow_checks import FlowChecksMixin  # noqa: E402
from mongla_vision.flow.flow_frame import FlowFrameMixin  # noqa: E402
from mongla_vision.flow.flow_publish import FlowPublishMixin  # noqa: E402
from mongla_vision.flow.flow_setup import FlowSetupMixin  # noqa: E402
from mongla_vision.flow.flow_math import (  # noqa: E402
    DistanceAccumulator, Intrinsics, robust_flow, flow_dispersion,
)
from mongla_vision.flow.flow_velocity import flow_velocity  # noqa: E402
from mongla_vision.optics import RefractiveRectifier  # noqa: E402


class _Node(FlowFrameMixin, FlowSetupMixin, FlowChecksMixin, FlowPublishMixin):
    def __init__(self):
        self._pool_depth, self._floor_pts = 2., []
        self._depth_m = self._depth_t = None
        self._range_sigma_m = self._lens_below_baro = 0.
        self._medium, self._f_px, self._cal_problem = 'air', 500., ''
        self._allow_uncal, self._tile_height = False, None
        self._intr = self._refract = None
        self._rate_buf, self._yaw_rate_buf = deque(), deque()
        self._td, self._gy, self._gx = 0., 1., 1.
        self._rot_max, self._min_flow, self._max_disp = .8, .5, 5.
        self._n_ok = self._n_refused = self._n_heading_gap = 0
        self._n_tracks = self._last_quality = 0
        self._last_height = None
        self._acc = DistanceAccumulator()
        self._state_stamp_warned = False
        self._depth_hist = deque(maxlen=16)
        self._last_scale_rate = math.nan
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


def _interval(n, t):
    n._rate_buf.extend([(t-.2, 0., 0.), (t, 0., 0.)])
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
    assert v.vy == pytest.approx(.1, abs=1e-5)
