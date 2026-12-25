"""The hull's speed for the board, read off whatever stays still on the floor.

`StillFloor` (still_floor.py) reads the floor through moving light and says how sure it is. A reading
that is sure goes to the board; when none is, nothing is sent and the board coasts on its own estimate.
Nothing else speaks for the bottom camera there: a point tracker follows the sun over a dark sheet, and
where it does not it is no better than the reading (measured-bars §164).

The reading has a thread of its own: it waits for the board's attitude at the instant of each picture,
and it must not wait for the tracker that serves the slower, longer measurements.
"""
import math
import threading
import time
from collections import deque

import cv2
import numpy as np

from .flow_constants import HEIGHT_STALE_S
from .flow_math import integrate_rate
from .flow_velocity import FlowVelocity
from .pinhole import Pinhole, level
from .still_floor import SURE, WIDE, Pace, StillFloor

EVERY_S, LONGEST_S = 0.06, 0.24     # between readings, and at most while more pictures wait
LIGHT = 0.05            # heights a second between the tracker and the reading, and the tracker follows the light
FRESH_S = 0.35          # a reading still speaks about the tracker this long after its last picture
STILL_SIGMA = 0.008     # heights a second, one axis: the size of its errors over real sea floor
EVEN_S = 0.2            # the depth is steadied over this long before a picture is levelled with it
WAIT_S = 0.3            # a picture whose attitude has not come by then is dropped
LATE_S = 0.12           # a picture this much older than the newest is passed over for it


class FlowStillMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _still = _still_lens = _still_new = _still_turned = None
    _still_read_at = -math.inf
    _still_floor = math.inf     # the depth the pictures are levelled for
    _still_deep = -math.inf, 0.0        # (when, how deep) the hull is, steadied
    _still_ms = math.nan        # what the last reading cost
    _still_passed = 0           # pictures passed over to keep up
    _tile_height_stamp, _range_sigma_m, _floor_source = -math.inf, 0.0, ''

    def _setup_still(self) -> None:
        self._still_wait = deque(maxlen=16)         # (time, picture) without an attitude yet: 0.3 s
        self._still_pace = Pace()
        self._still_yaws = deque(maxlen=32)         # (time, heading) of the pictures read
        self._still_wake = threading.Event()
        self._still_worker = threading.Thread(target=self._still_loop, daemon=True, name='still')

    def _still_loop(self) -> None:
        while not self._stop.is_set():
            if self._still_wake.wait(0.25):
                self._still_wake.clear()
            try:
                self._still_work()
            except Exception as e:  # noqa: BLE001 -- one bad picture must not end the reading
                self.get_logger().error(f'[FLOW ] the floor reading failed: {type(e).__name__}: {e}',
                                        throttle_duration_sec=5.0)

    def _still_see(self, frame, t) -> None:
        """Every picture, on the camera's own thread: keep it when the reading wants it."""
        if self._still_pace.wants(t):
            if len(self._still_wait) == self._still_wait.maxlen:
                self._control_held['the reading is behind'] += 1
                self._say_the_board_waits(t)
            self._still_wait.append((t, frame))
            self._still_wake.set()

    def _control_flow_camera(self) -> bool:
        # Water needs the port rectifier; an explicit medium:=air is the dry
        # bench, where the air calibration with no port is the exact model, so
        # the whole chain to the board can be measured against a tape before
        # any water. The default stays water.
        model = ((self._medium == 'water' and self._refract is not None) or
                 self._medium == 'air')
        return (getattr(self, '_control_velocity_enabled', False)
                and time.monotonic() - self._control_velocity_time <= 1.5
                and getattr(self, '_cam', '') == 'downward'
                and model and not self._cal_problem
                and self._mid
                and self._intr is not None)

    def _still_work(self) -> None:
        """Take in the pictures whose attitude has come, and read the floor when it is time."""
        while self._still_wait:
            t, frame = self._still_wait[0]
            if frame.shape[1::-1] != self._intr_wh or not self._control_flow_camera():
                self._still_wait.popleft()
                continue
            tilt, turned = self._level_at(t)
            if tilt is None or turned is None:
                if self._still_wait[-1][0] - t < WAIT_S:
                    return
                self._still_wait.popleft()
                self._control_held['the attitude is late'] += 1
                self._say_the_board_waits(t)
                continue
            self._still_wait.popleft()
            if self._still_ready() and self._still_wait[-1][0] - t > LATE_S:
                self._still_passed += 1
                continue
            if self._still_lens is None:
                self._still_lens = Pinhole(self._true_points, self._focals(), self._middle(frame.shape), WIDE)
            small = self._still_lens.take(frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            if self._still is None:
                self._still = StillFloor(self._still_lens.k)
            to = level(*tilt, self._picture_sign)
            self._still.add(small, t, to, turned, self._still_height())
            self._still_yaws.append((t, turned))
            self._dive_see(t, small, to, turned)
            # A picture costs 2.5 ms and a reading 21, so with more pictures ready the reading waits for the
            # newest. Read on time instead, the queue stood full beside a working detector: every speed was
            # 0.4 s old, the board was sent none, and the hull drifted 0.6 m in a POS_HOLD that keeps it to
            # 6 cm (simulated, measured-bars §165).
            since = t - self._still_read_at
            if since < 0 or since >= (LONGEST_S if self._still_ready() else EVERY_S):
                began = time.monotonic()
                got, self._still_read_at = self._still.sure(), t
                self._still_ms = 1e3 * (time.monotonic() - began)
                if got is not None:
                    self._still_new = got           # one reference, so the flow thread sees all or none
                    middle = (got.t0 + got.t) / 2
                    self._dive_went(middle, float(np.interp(middle, *np.array(self._still_yaws).T)), got.x, got.y)
                self._still_tell(got, t)

    def _still_ready(self) -> bool:
        """Whether another picture waits and the board has said how the hull lay in it."""
        return bool(self._still_wait) and None not in self._level_at(self._still_wait[0][0])

    def _level_at(self, t) -> tuple:
        """((roll, pitch), heading) of the picture of t; None for what the board has not said yet."""
        at = self._window(t, 1e-3)[1]
        return self._tilt_at(at), self._yaw_to(at)

    def _still_height(self) -> float:
        """The height to level a picture with. Only its changes matter, and they are the depth's own: a
        height that goes from the tiles to the pool's typed depth and back pulls the pictures apart. So
        does the depth's own noise, 12 mm: a fine mosaic was lost one reading in five (measured-bars §164)."""
        now = time.monotonic()
        t, deep = self._still_deep
        if self._depth_t is not None and self._depth_t != t:
            new = -self._depth_m
            deep = deep + (new - deep) * (1 - math.exp((t - self._depth_t) / EVEN_S)) if 0 < self._depth_t - t < 1 else new
            self._still_deep = self._depth_t, deep
        h = self._fresh_height(now)
        h = h - self._depth_m - deep if h is not None else self._tile_height or 1.0
        if not abs(h + deep - self._still_floor) <= 0.1 * h:
            self._still_floor = h + deep
        return max(self._still_floor - deep, 0.1)

    def _still_tell(self, got, t) -> None:
        """Send the board the speed of a reading, or count why there is none."""
        sent, self._control_why = self._control_sent, ''
        if got is None:
            last = self._still.last
            self._control_why = ('too few pictures' if last is None else 'nothing on the floor stays still'
                                 if max(last.doubt) >= SURE else 'two readings do not agree')
        else:
            self._still_send(got)
        if self._control_sent == sent and self._control_why:
            self._control_held[self._control_why] += 1
        self._say_the_board_waits(t)

    def _still_send(self, s) -> None:
        ok, self._control_why = self._scale_ready()
        if not ok:
            return
        # The floor's own answer first, then the depth of the pool, and never a guess: a surveyed floor
        # with a fresh fix, a dive, the tiles, or a pool depth whose error is known.
        tiles = self._tile_height is not None and 0.0 <= s.t - self._tile_height_stamp <= HEIGHT_STALE_S
        h = self._tile_height if tiles else self._fresh_height(time.monotonic())
        if h is None or not h > 0.0:
            self._control_why = 'no fresh depth'
        elif not (tiles or self._floor_source in ('survey', 'dive', 'tiles')
                  or (self._floor_source == 'pool_depth' and self._range_sigma_m > 0.0)):
            self._control_why = 'no measured floor'
        else:
            rates = integrate_rate(list(self._rate_buf), *self._window(s.t, s.t - s.t0))
            if rates is None:
                self._control_why = 'the gyro is late'
                return
            top = self._picture_sign
            v = FlowVelocity(ok=True, vx=top * s.y * h, vy=-top * s.x * h, height_m=h)
            self._watch_turn(v, h, s.t, rates)
            self._moved(math.hypot(v.vx, v.vy), s.t)
            fit = (h * STILL_SIGMA) ** 2
            self._publish_control_velocity(v, s.t, h, s.t - s.t0, tuple(
                one + fit for one in self._model_variance(v, h, rates=rates, tile_height=tiles)))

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
            self._still_yaws.clear()
            self._dive_lost()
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

    def _still_agrees(self, flow, dt, t):
        """Whether the reading bears out the tracker's `flow` (px over dt, ending at t); None when it
        cannot tell."""
        s, rock = self._still_says(t), self._turn_px(t, dt)
        if s is None or flow is None or rock is None:
            return None
        fx, fy = self._focals()
        return math.hypot((flow[0] - rock[0]) / (fx * dt) - s.x, (flow[1] - rock[1]) / (fy * dt) - s.y) <= LIGHT
