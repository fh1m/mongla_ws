"""Who the board hears about the hull's speed: the tracker, or what stays still on the floor.

`StillFloor` (still_floor.py) reads the floor through moving light and says how sure it is, but it
speaks a tenth of a second late and a little less exactly than the tracker over a floor that is
easy. So the tracker is sent while the two agree, and the reading itself when they do not or when
the tracker has nothing. When neither is sure nothing is sent, and the board coasts on its model
(measured-bars §164).

The reading has a thread of its own: it waits for the board's attitude at the instant of each
picture, and the tracker must not.
"""
import math
import threading
import time
from collections import deque

import numpy as np

from .dive_floor import level
from .flow_math import integrate_rate
from .pinhole import Pinhole
from .still_floor import SLOW_S, WIDE, StillFloor

EVERY_S = 0.06          # between readings
# A reading is one when its doubt is under SURE and the one before it, as sure, said nearly the same:
# light on a floor with nothing on it can look sure once, and never twice (0 of 188 readings).
SURE = 0.8
TWICE = 0.05            # heights a second
AGREE = 0.012           # heights a second between the tracker and the reading, and they agree
FRESH_S = 0.35          # a reading still speaks about the tracker this long after its last picture
STILL_SIGMA = 0.008     # heights a second, one axis: the size of its errors over real sea floor
STILL_WINDOW_S = SLOW_S + 0.05
WAIT_S = 0.3            # a picture whose attitude has not come by then is dropped


class FlowStillMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _still = _still_lens = _still_was = _still_told = _still_new = _still_turned = None
    _still_read_at = _still_agreed = -math.inf
    _n_still = 0
    _still_ms = math.nan        # what the last reading cost

    def _setup_still(self) -> None:
        self._still_wait = deque(maxlen=8)          # (time, picture) without an attitude yet
        self._still_wake = threading.Event()
        self._still_worker = threading.Thread(target=self._still_loop, daemon=True, name='still')
        self._still_worker.start()

    def _still_loop(self) -> None:
        while not self._stop.is_set():
            if self._still_wake.wait(0.25):
                self._still_wake.clear()
            try:
                self._still_work()
            except Exception as e:  # noqa: BLE001 -- one bad picture must not end the reading
                self.get_logger().error(f'[FLOW ] the floor reading failed: {type(e).__name__}: {e}',
                                        throttle_duration_sec=5.0)

    def _still_see(self, gray, t, height) -> None:
        """Every picture of the board's path."""
        if self._still_lens is None:
            self._still_lens = Pinhole(self._true_points, self._focals(), self._middle(gray.shape), WIDE)
        if self._still is None or self._still.wants(t):
            self._still_wait.append((t, gray, height))
            self._still_wake.set()

    def _still_work(self) -> None:
        """Take in the pictures whose attitude has come, and read the floor when it is time."""
        while self._still_wait:
            t, gray, height = self._still_wait[0]
            at = self._window(t, 1e-3)[1]
            tilt, turned = self._tilt_at(at), self._yaw_to(at)
            if tilt is None or turned is None:
                if self._still_wait[-1][0] - t < WAIT_S:
                    return
                self._still_wait.popleft()
                continue
            self._still_wait.popleft()
            small = self._still_lens.take(gray)
            if self._still is None:
                self._still = StillFloor(self._still_lens.k)
            self._still.add(small, t, level(None, *tilt, self._picture_sign, homography=True), turned, height)
            if t - self._still_read_at >= EVERY_S or t < self._still_read_at:
                began = time.monotonic()
                got = self._still.read()
                self._still_ms = 1e3 * (time.monotonic() - began)
                if got is not None:
                    self._still_read_at = t
                    was, self._still_was = self._still_was, got
                    if (was is not None and 0.0 < got.t - was.t <= WAIT_S and max(*got.doubt, *was.doubt) < SURE
                            and math.hypot(got.x - was.x, got.y - was.y) <= TWICE):
                        self._still_new = got       # one reference, so the flow thread sees all or none

    def _tilt_at(self, t):
        """(roll, pitch) at t, or None when the board has not said yet."""
        s = list(self._attitude)
        if len(s) < 2 or not s[0][0] <= t <= s[-1][0]:
            return None
        a = np.array(s)
        return float(np.interp(t, a[:, 0], a[:, 1])), float(np.interp(t, a[:, 0], a[:, 2]))

    def _yaw_to(self, t):
        """The hull's turn (rad, to the right) up to t since the reading began, or None when the
        gyro has not said yet. The camera looks along the axis it turns on, however it is mounted."""
        if self._still_turned is None or not 0.0 <= t - self._still_turned[0] <= WAIT_S:
            self._still_turned = (t, 0.0)
            if self._still is not None:
                self._still = StillFloor(self._still_lens.k)        # the headings before are lost
            return 0.0
        t0, turned = self._still_turned
        if t > t0:
            rate = integrate_rate([(at, r, 0.0) for at, r in list(self._yaw_rate_buf)], t0, t)
            if rate is None:
                return None
            self._still_turned = t, turned + rate[0] * (t - t0)
        return self._still_turned[1]

    def _still_says(self, t):
        """The last reading that is sure and still about now, or None."""
        s = self._still_new
        return s if s is not None and 0.0 <= t - s.t <= FRESH_S else None

    def _still_went(self, dt, t):
        """How far (px) the floor goes in dt at the last sure speed; still, when nothing is known."""
        s, (fx, fy) = self._still_says(t), self._focals()
        return np.zeros(2) if s is None else np.array([s.x * fx, s.y * fy]) * dt

    def _still_agrees(self, flow, dt, t):
        """Whether the reading bears out the tracker's `flow` (px over dt, ending at t); None when it cannot tell."""
        s, rock = self._still_says(t), self._turn_px(t, dt)
        if s is None or flow is None or rock is None:
            return None
        fx, fy = self._focals()
        return math.hypot((flow[0] - rock[0]) / (fx * dt) - s.x, (flow[1] - rock[1]) / (fy * dt) - s.y) <= AGREE

    def _still_sample(self, t):
        """(flow px, start, end) of a reading not sent before, as the tracker would have seen it, or None."""
        s = self._still_says(t)
        if s is None or s is self._still_told:
            return None
        rock = self._turn_px(s.t, s.t - s.t0)
        if rock is None:
            return None
        self._still_told = s
        fx, fy = self._focals()
        return (s.x * fx * (s.t - s.t0) + rock[0], s.y * fy * (s.t - s.t0) + rock[1]), s.t0, s.t
