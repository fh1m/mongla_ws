"""FlowVelocityNode: the floor's depth, measured on the way down.

`dive_depth.py` holds the measurement. This feeds it what the floor reading (flow_still.py) already has:
each levelled picture and each speed, with the depth of the hull at that instant. It has a thread of its
own, because one picture costs about as long as the time between two speeds. It says something only when
the hull changes depth, and once a depth has been looked at enough it costs nothing.
"""
import math
import threading
import time
from collections import deque
from typing import Optional

import numpy as np

from .dive_depth import EVERY_S, DiveDepth

# A floor from a dive scales the speed once its sigma is under this share of the height; a height is a
# multiplier, so this is the speed error it may add.
DIVE_SIGMA_FRAC = 0.10
SLOPE_SIGMA = 0.02          # the floor's slope over the ground covered since the dive, one sigma
EVEN_S = 0.15               # the depth at an instant is the mean this long either side of it
WAIT_S = 1.0                # how long it is waited for


class FlowDiveMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _dive_on = False            # `dive_floor`, read by the node before `_setup_dive`
    _dive_best, _dive_travel = None, 0.0        # the best Floor it gave; metres since

    def _setup_dive(self) -> None:
        self._dive = None                           # DiveDepth
        self._dive_wait = deque(maxlen=512)         # pictures and speeds, oldest first
        self._dive_seen = -math.inf
        self._dive_depth = deque(maxlen=96)         # (wall s, metres down)
        self._attitude = deque(maxlen=160)          # (wall s, roll, pitch)
        self._dive_said = math.inf                  # sigma last told to the operator
        self._dive_warned = False
        self._dive_wake = threading.Event()
        self._dive_worker = threading.Thread(target=self._dive_loop, daemon=True, name='dive')

    def _on_attitude(self, msg) -> None:
        """The board's roll and pitch, from the quaternion on /arati/imu (body FRD)."""
        q = msg.orientation
        if msg.orientation_covariance[0] < 0.0:
            return                                  # the sender says: no attitude
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self._attitude.append((t, roll, pitch))

    def _dive_loop(self) -> None:
        while not self._stop.is_set():
            if self._dive_wake.wait(0.25):
                self._dive_wake.clear()
            try:
                self._dive_work()
            except Exception as e:  # noqa: BLE001 -- one bad picture must not end the reading
                self.get_logger().error(f'[FLOW ] the dive reading failed: {type(e).__name__}: {e}',
                                        throttle_duration_sec=5.0)

    def _dive_see(self, t, picture, level, yaw) -> None:
        """A picture the floor reading took."""
        if self._dive_on and not 0.0 <= t - self._dive_seen < EVERY_S:
            self._dive_seen = t
            self._dive_wait.append((t, yaw, picture, level))

    def _dive_went(self, t, yaw, x, y) -> None:
        """A speed it is sure of, in heights a second."""
        if self._dive_on:
            self._dive_wait.append((t, yaw, x, y))
            self._dive_wake.set()

    def _dive_lost(self) -> None:
        """The heading begins again from nothing."""
        if self._dive_on:
            self._dive_wait.append(None)

    def _dive_work(self) -> None:
        """Hand over everything whose depth has arrived, oldest first."""
        while self._dive_wait:
            one = self._dive_wait[0]
            if one is None:
                if self._dive is not None:
                    self._dive.lost()
                self._dive_wait.popleft()
                continue
            t, yaw, a, b = one
            s = np.array(self._dive_depth).reshape(-1, 2)       # one snapshot: the callback appends on another thread
            if not len(s) or s[-1, 0] < t + EVEN_S:
                if time.time() - t > WAIT_S:
                    self._dive_wait.popleft()
                    continue
                return
            self._dive_wait.popleft()
            near = s[np.abs(s[:, 0] - t) <= EVEN_S, 1]
            if len(near) < 2:
                continue
            deep = float(near.mean())
            if self._dive is None:
                self._dive = DiveDepth(self._still_lens.k)
            if np.ndim(a):
                self._dive.add(a, t, b, yaw, deep)
                continue
            self._dive.went(t, a, b, yaw, deep)
            got, best = self._dive.floor(), self._dive_best
            if got is not None and (best is None or got.sigma_m <= math.hypot(best.sigma_m, SLOPE_SIGMA * self._dive_travel)):
                self._dive_best, self._dive_travel = got, 0.0
                self._say_the_dive()

    def _dive_moved(self, metres: float) -> None:
        self._dive_travel += abs(metres)

    def _dive_floor(self) -> Optional[tuple]:
        """(floor depth, sigma) from the best dive, or None while it is too loose."""
        f = self._dive_best if self._dive_on else None
        if f is None or self._depth_m is None:
            return None
        sigma, height = math.hypot(f.sigma_m, SLOPE_SIGMA * self._dive_travel), f.depth_m - abs(self._depth_m)
        if not (height > 0.0 and sigma <= DIVE_SIGMA_FRAC * height):
            return None
        # The dive measures to the lens; every floor depth here is the floor's own.
        return f.depth_m + self._lens_below_baro, sigma

    def _say_the_dive(self) -> None:
        got = self._dive_floor()
        if got is None:
            return
        floor, sigma = got
        if sigma < 0.75 * self._dive_said:
            self._dive_said = sigma
            self.get_logger().info(f'[FLOW ] the dive says the floor is {floor:.2f} m down, sigma {sigma:.2f} m, '
                                   f'from {self._dive_best.pairs} pairs of pictures')
        typed = self._pool_depth
        if (not self._dive_warned and math.isfinite(typed) and typed > 0.0
                and abs(typed - floor) > 3.0 * math.hypot(sigma, self._range_sigma_m)):
            self._dive_warned = True
            self.get_logger().warning(
                f'[FLOW ] FLOOR DEPTH DISAGREES: the course or pool_depth_m says '
                f'{typed:.2f} m, the dive measured {floor:.2f} m (sigma {sigma:.2f}). '
                f'Height multiplies every speed and distance here: measure the pool.')
