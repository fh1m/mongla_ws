"""LocalizationBridge -- the manager's view of `/mongla/localization/state`.

Mirrors `DistanceState`: a manager-process subscription injected into the
`Mongla` facade (as `localization_provider`) so the control package stays
rclpy-free. `latest()` requires both fresh delivery and a fresh captured
estimate. A delayed usable verdict cannot turn an old pose into a current
control input. The bound is the one the odometry consumers use
(`ODOM_MAX_AGE_S`). The shared converter's existing bounded clock-lead
allowance covers ClockMap fit error; an unknown clock is never replaced by
its fallback arrival time. A permitted clock lead consumes that much of the
freshness budget instead of receiving a full new window on delivery.
"""

from __future__ import annotations

import threading
import time

from mongla_interfaces.msg import LocalizationState
from mongla_localization.localization_publish import ODOM_MAX_AGE_S
from mongla_vision.stamps import capture_monotonic


class LocalizationBridge:
    def __init__(self, node, *, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._msg = None
        self._rx = 0.0
        self._capture = 0.0
        self._stamp_warned = False
        self._node = node
        node.create_subscription(LocalizationState, '/mongla/localization/state',
                                 self._on_state, 10)

    def _on_state(self, msg) -> None:
        wall_now = time.time()
        captured, why = capture_monotonic(
            getattr(msg, 'header', None), max_age_s=ODOM_MAX_AGE_S)
        if not why:
            stamp = msg.header.stamp
            source_wall = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            # The shared converter permits a bounded lead but clamps it to
            # arrival. Debit the lead as timestamp uncertainty here: a source
            # 0.4 s ahead has at most 0.1 s of the existing 0.5 s budget left.
            captured -= max(0.0, source_wall - wall_now)
        with self._lock:
            if why:
                self._msg = None
                if not self._stamp_warned:
                    self._node.get_logger().warning(
                        f'[LOCAL] state capture time refused: {why}')
                    self._stamp_warned = True
                return
            if self._msg is not None and captured <= self._capture:
                return  # a reordered delivery is not a newer estimate
            self._msg, self._rx = msg, self._clock()
            self._capture = captured
            self._stamp_warned = False

    def latest(self):
        with self._lock:
            now = self._clock()
            if (self._msg is None or now - self._rx > ODOM_MAX_AGE_S
                    or not 0.0 <= now - self._capture <= ODOM_MAX_AGE_S):
                return None
            return self._msg
