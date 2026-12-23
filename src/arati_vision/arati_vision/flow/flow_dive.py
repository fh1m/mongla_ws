"""FlowVelocityNode: the floor's depth, measured on the way down.

`dive_floor.py` holds the measurement. This feeds it: the main path's own tracks,
the board's attitude and the barometer, each at the instants the two pictures were
taken. It runs only while the depth is changing, because level flight says nothing
about height and the second tracking pass costs a few milliseconds.
"""
import math
import time
from collections import deque
from typing import Optional

import numpy as np

from .dive_floor import DiveFloor, growth, level, refine

# Vertical speed that counts as a dive, and how long a pause inside one may last.
DIVE_VZ_MS = 0.04
DIVE_PAUSE_S = 2.0
# How long an interval waits for the depth and attitude that belong to it.
DIVE_WAIT_S = 1.0
# A dive's floor scales the velocity once its sigma is under this share of the
# height; a height is a multiplier, so this is the speed error it may add.
DIVE_SIGMA_FRAC = 0.10


class FlowDiveMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _dive_on = False            # `dive_floor`, read by the node before `_setup_dive`

    def _setup_dive(self) -> None:
        self._dive = DiveFloor()
        self._dive_until = -math.inf
        self._dive_wait = deque(maxlen=16)
        self._dive_depth = deque(maxlen=96)         # (wall s, metres down)
        self._attitude = deque(maxlen=160)          # (wall s, roll, pitch)
        self._dive_said = math.inf                  # sigma last told to the operator
        self._dive_warned = False

    def _on_attitude(self, msg) -> None:
        """The board's roll and pitch, from the quaternion on /arati/imu (body FRD)."""
        q = msg.orientation
        if msg.orientation_covariance[0] < 0.0:
            return                                  # the sender says: no attitude
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self._attitude.append((t, roll, pitch))

    def _dive_interval(self, track, nxt, status, t: float) -> None:
        """One ripe interval of the main path, while the hull is changing depth."""
        self._settle_dive()
        if self._intr is None or self._cal_problem or not self._undistort:
            return                                  # no true rays to level
        vz, now = self._vz_down(), time.monotonic()
        if vz is not None and abs(vz) >= DIVE_VZ_MS:
            self._dive_until = now + DIVE_PAUSE_S
        if now >= self._dive_until or nxt is None:
            return
        ok = np.asarray(status).reshape(-1).astype(bool)
        got = refine(self._anchor_gray, track,
                     np.asarray(self._anchor_pts).reshape(-1, 2)[ok],
                     np.asarray(nxt).reshape(-1, 2)[ok])
        rays = None if got is None else tuple(self._rays(p) for p in got)
        w0, w1 = self._window(t, t - self._anchor_t)
        self._dive_wait.append((w0, w1, rays, now))

    def _rays(self, pts):
        """Pixels as directions through the lens and the port: (x, y) at depth 1."""
        p = np.asarray(self._true_points(np.asarray(pts, np.float32))).reshape(-1, 2)
        fy = self._refract.f_ref_y if self._refract is not None else self._intr.fy
        return (p - [self._intr.cx, self._intr.cy]) / [self._f_px, fy]

    def _settle_dive(self) -> None:
        """Hand over every waiting interval whose depth and attitude have arrived."""
        while self._dive_wait:
            w0, w1, rays, asked = self._dive_wait[0]
            d = _at(self._dive_depth, w0, w1)
            a = _at(self._attitude, w0, w1)
            if (d is None or a is None) and time.monotonic() - asked < DIVE_WAIT_S:
                return
            self._dive_wait.popleft()
            g = None
            if rays is not None and d is not None and a is not None:
                g = growth(level(rays[0], *a[0], self._picture_sign),
                           level(rays[1], *a[1], self._picture_sign), self._f_px)
            self._dive.add(w0, w1, g, *((d[0][0], d[1][0]) if d is not None
                                        else (math.nan, math.nan)))
            self._say_the_dive()

    def _dive_floor(self) -> Optional[tuple]:
        """(floor depth, sigma) from the best dive, or None while it is too loose."""
        f = self._dive.floor if self._dive_on else None
        if f is None or self._depth_m is None:
            return None
        height = f.depth_m - abs(self._depth_m)
        if not (height > 0.0 and f.sigma_m <= DIVE_SIGMA_FRAC * height):
            return None
        # The dive measures to the lens; every floor depth here is the floor's own.
        return f.depth_m + self._lens_below_baro, f.sigma_m

    def _say_the_dive(self) -> None:
        got = self._dive_floor()
        if got is None:
            return
        floor, sigma = got
        if sigma < 0.75 * self._dive_said:
            self._dive_said = sigma
            self.get_logger().info(
                f'[FLOW ] the dive says the floor is {floor:.2f} m down, sigma '
                f'{sigma:.2f} m, from {self._dive.floor.dive_m:.2f} m of depth change')
        typed = self._pool_depth
        if (not self._dive_warned and math.isfinite(typed) and typed > 0.0
                and abs(typed - floor) > 3.0 * math.hypot(sigma, self._range_sigma_m)):
            self._dive_warned = True
            self.get_logger().warning(
                f'[FLOW ] FLOOR DEPTH DISAGREES: the course or pool_depth_m says '
                f'{typed:.2f} m, the dive measured {floor:.2f} m (sigma {sigma:.2f}). '
                f'Height multiplies every speed and distance here: measure the pool.')


def _at(series, t0: float, t1: float):
    """The series' values at both instants, or None when it does not span them."""
    s = list(series)            # one snapshot: the callback appends on another thread
    if len(s) < 2 or s[0][0] > t0 or s[-1][0] < t1:
        return None
    a = np.array(s)
    return [tuple(np.interp(t, a[:, 0], a[:, k]) for k in range(1, a.shape[1]))
            for t in (t0, t1)]
