"""FlowVelocityNode, part 3 of 5: what the floor itself says -- tile grid heading and lane lines.
"""
import math
import threading
import time

from sensor_msgs.msg import Range

from arati_interfaces.msg import FloorHeading

from .flow_constants import HEIGHT_STALE_S
from .joints import Joints

NEAREST_FLOOR_M = 0.1          # nearer than this a "tile" is a mosaic's moire, not a joint
TILE_SIGMA_FRAC = 0.02         # a read's height is within 1.4 % 19 times in 20 (measured-bars §161), and the tape
SLOPE_SIGMA = 0.02             # the floor's slope over the ground covered since it was measured, one sigma
TILES_WORTH_FRAC = 0.33        # and it says nothing once that is this share of the height
UNSEEN_S, UNSEEN_MS = 1.0, 0.5 # with no speed read this long, the hull may have gone as fast as a leg can
POOL_ROOM_M = 0.2              # a floor this far outside the pool's own depths is not the pool's
DIVING_MS = 0.04               # changing depth this fast is a dive


class FlowFloorMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _floor_joints = _tiles_floor = None
    _tiles_refused = False
    _gone, _gone_at, _gone_ms = 0.0, None, 0.0          # metres covered, up to when, how fast then
    _gone_lock = threading.Lock()

    def _moved(self, speed: float, t: float) -> None:
        """The hull went this fast up to t. Two readers say so, each on its own thread, and a moment counts once."""
        with self._gone_lock:
            since, before = self._gone_at, self._gone_ms
            if since is not None and since - UNSEEN_S < t <= since:
                return
            self._gone_at, self._gone_ms = t, abs(speed)
            if since is not None:
                unseen = not 0.0 < t - since <= UNSEEN_S
                self._gone += max(before, abs(speed), UNSEEN_MS if unseen else 0.0) * max(t - since, 0.0)

    def _read_the_floor(self, gray, t: float) -> None:
        """Read the tile grating, at a low rate, and keep what it says.

        Why this is not in the per-frame path. A full-frame pass costs
        28.90 ms, which is an entire frame budget at 30 Hz; decimated x3 it is
        ~1.5 ms, and height and heading move slowly enough that 2 Hz is ample.
        Running it per frame would have made a free measurement expensive.

        `tile_m` unset means OFF, and that is the default. A tile size is a
        VENUE constant -- ours is not the competition's -- and a wrong one does
        not fail, it scales every height by the ratio of the two with nothing
        logged. Off until measured.
        """
        if gray is None or (self._tile_m <= 0.0 and not self._lane_lines):
            return
        if t < self._tile_next_t:
            return
        self._tile_next_t = t + self._tile_period_s
        # What was read, as picture geometry, only while someone watches.
        read = self._pub_read.get_subscription_count() > 0
        self._read = {} if read else None
        if self._lane_lines:
            self._read_the_lane(gray, t)
        if self._tile_m <= 0.0:
            self._say_the_read(gray, t)
            return
        try:
            from arati_vision.flow.tile_grating import measure
        except Exception:                       # noqa: BLE001
            self._tile_m = 0.0                  # not installed: stop asking
            return
        g = measure(gray, decimate=self._tile_decimate)
        if self._read is not None and g is not None:
            self._read['grating'] = g
        f_px = self._f_px
        if g is None and f_px and f_px > 0.0:
            # Tiles too big for the grating: their joints, one by one.
            if self._floor_joints is None:
                self._floor_joints = Joints(self._true_points)
            g = self._floor_joints.tiles(gray, self._focals(), self._middle(gray.shape),
                                         self._fresh_height(time.monotonic()))
            if self._read is not None and g is not None:
                self._read['joints'] = g
        if g is None:
            # The common case on an untiled floor, and NOT an error. Clearing
            # rather than holding: a stale height is worse than no height,
            # because the caller cannot tell it is stale.
            self._tile_height = None
            self._tile_angle = None
            self._say_the_read(gray, t)
            return
        if not f_px or f_px <= 0.0:
            self._tile_height = None
            self._say_the_read(gray, t)
            return
        h = g.height_m(f_px, self._tile_m)
        # Only a finite positive height is kept: `_evaluate` prefers this one
        # over the depth path, so a NaN here would replace a good height.
        self._tile_height = h if (math.isfinite(h) and h >= NEAREST_FLOOR_M and self._in_the_pool(h)) else None
        self._tile_height_stamp = t
        self._tile_angle = g.heading_deg()
        if self._tile_height is not None:
            self._keep_the_floor(self._tile_height)
            r = Range()
            r.header.stamp.sec = int(t)
            r.header.stamp.nanosec = int((t - int(t)) * 1e9)
            r.header.frame_id = f'{self._cam}_cam'
            r.field_of_view = 0.0
            r.min_range = 0.0
            r.max_range = float('inf')
            r.range = float(self._tile_height)
            self._pub_floor_h.publish(r)
        self._pub_grid.publish(_floor_heading(t, self._cam, self._tile_angle))
        self._say_the_read(gray, t)
        # Report the disagreement, never silently pick. Same rule the existing
        # optical cross-check follows: a divergence does not say WHICH input is
        # wrong, and `pool_depth_m` is the one nobody measures.
        #
        # This used to be one sample and a bare `d > 0.20`, so a single bad
        # grating read -- a caustic, a drain cover, one frame of a passing
        # shadow -- latched a warning that never cleared, and a slow genuine
        # drift that never spiked was never reported at all.
        # `flow/scale_check.py` was written for exactly this comparison, with
        # the same 0.20 bar plus a MEDIAN over at least 5 pairs, a 60 s age
        # limit so a calibration cannot outlive its conditions, and confidence
        # from the coefficient of variation. It sat orphaned beside this worse
        # inline copy.
        if self._last_height and self._tile_height:
            self._scale_x.add(self._tile_height, self._last_height)
            chk = self._scale_x.check()
            if chk.ok and chk.disagree and not self._tile_warned:
                self._tile_warned = True
                self.get_logger().warning(
                    f'[FLOW ] the FLOOR says {self._tile_height:.2f} m, the '
                    f'{getattr(self, "_floor_source", "depth")} height says {self._last_height:.2f} m -- '
                    f'{chk.reason} (median of {chk.samples} pairs, confidence '
                    f'{chk.confidence:.2f}). The floor needs no pool_depth_m '
                    f'and is preferred -- check pool_depth_m and the tile_m '
                    f'you set.')

    def _in_the_pool(self, height: float) -> bool:
        """Whether a floor this far down is one the pool can have, where its depths are known.

        Creases, bricks and a mosaic have a spacing of their own, and `tile_m` is not theirs.
        """
        lo, hi = self._pool_lo, self._pool_hi
        if self._depth_m is None or not (math.isfinite(lo) and math.isfinite(hi)):
            return True
        floor = height + abs(self._depth_m) + (self._lens_below_baro or 0.0)
        good = lo - POOL_ROOM_M <= floor <= hi + POOL_ROOM_M
        if not good and not self._tiles_refused:
            self._tiles_refused = True
            self.get_logger().warning(
                f'[FLOW ] the floor\'s lines taken for {self._tile_m:.3f} m tiles put it {floor:.2f} m down, and the '
                f'pool is {lo:.2f} to {hi:.2f} m deep: not those tiles, so not used for the height.')
        return good

    def _keep_the_floor(self, height: float) -> None:
        """What a read says of the pool's depth here, until the next one.

        Sunlight or a lane line can hide the joints for a while; the depth sensor carries the
        height meanwhile, less sure with every metre of floor covered. Not on the way down: the depth is a little later than the picture.
        """
        now, vz = time.monotonic(), self._vz_down()
        if (self._depth_m is None or self._depth_t is None or now - self._depth_t > HEIGHT_STALE_S
                or (vz is not None and abs(vz) >= DIVING_MS)):
            return
        self._tiles_floor = (height + abs(self._depth_m) + (self._lens_below_baro or 0.0),
                             TILE_SIGMA_FRAC * height, self._gone)

    def _floor_by_tiles(self):
        """(floor depth, sigma) from the last tiles read, or None once the hull has gone too far from them."""
        if self._tiles_floor is None or self._depth_m is None:
            return None
        floor, sigma, at = self._tiles_floor
        sigma = math.hypot(sigma, SLOPE_SIGMA * (self._gone - at))
        return (floor, sigma) if sigma <= TILES_WORTH_FRAC * (floor - abs(self._depth_m)) else None

    def _read_the_lane(self, gray, t: float) -> None:
        """Publish the lane line's heading, modulo 180, or nothing.

        Decimated by `tile_decimate`: 27.5 ms full-frame at 720p against
        3.4 ms at x3, with the heading unchanged to 0.01 deg -- orientation is
        invariant under isotropic scaling, so the pixels bought nothing.

        Off by default, and not because lane lines vary. World Aquatics fixes
        them. It is off because a PATH MARKER is also a dark elongated band on
        the floor, and a heading pulled toward one is wrong by exactly the
        angle the marker was laid at. Localization bounds the pull at
        `lane_max_correction_deg` and only applies it while anchored, but that
        bounds the damage; it does not remove it. Turn it on where the floor is
        known to carry lanes and no markers.
        """
        try:
            import cv2
            from arati_vision.flow.pool_lines import detect
        except Exception:                       # noqa: BLE001
            self._lane_lines = False            # not installed: stop asking
            return
        d = max(1, int(self._tile_decimate))
        small = gray if d == 1 else cv2.resize(
            gray, None, fx=1.0 / d, fy=1.0 / d, interpolation=cv2.INTER_AREA)
        line = detect(small)
        if self._read is not None and line is not None:
            self._read['lane'] = line
        if line is None:
            self._lane_angle = None             # bare floor: say nothing
            return
        self._lane_angle = line.heading_deg()
        self._pub_lane.publish(_floor_heading(t, self._cam, self._lane_angle))

    def _say_the_read(self, gray, t: float) -> None:
        """Publish this read as picture geometry (`FloorRead`), if someone watches."""
        read, self._read = getattr(self, '_read', None), None
        if read is None:
            return
        from arati_vision.flow.floor_read import grout_lines, lane_axis
        h, w = gray.shape[:2]
        m = self._read_msg()
        m.header = _floor_heading(t, self._cam, 0.0).header
        m.width, m.height = int(w), int(h)
        g, line = read.get('grating'), read.get('lane')
        m.tile_height_m = float('nan')
        if g is not None:
            fam = grout_lines(gray, g.period_px, g.angle_deg, self._tile_decimate)
            m.tiles, m.period_px, m.strength = True, float(g.period_px), float(g.strength)
            m.grout_normal_deg = [float(n) for n, _ in fam]
            m.grout_offset_px = [float(o) for _, o in fam]
        elif (seen := read.get('joints')) is not None:
            m.tiles, m.period_px, m.strength = True, float(seen.pitch * self._f_px), 1.0
        if m.tiles and self._tile_height is not None:
            m.tile_height_m = float(self._tile_height)
        if line is not None:
            d, off = lane_axis(line.angle_deg, line.offset_px, self._tile_decimate, (w, h))
            m.lane, m.lane_direction_deg, m.lane_offset_px = True, float(d), float(off)
            m.lane_elongation = float(line.elongation)
        self._pub_read.publish(m)


def _floor_heading(t: float, cam: str, angle_deg: float) -> FloorHeading:
    """A floor heading stamped with the frame it was read from (BUGS B-91)."""
    m = FloorHeading()
    m.header.stamp.sec = int(t)
    m.header.stamp.nanosec = int((t - int(t)) * 1e9)
    m.header.frame_id = f'{cam}_cam'
    m.heading_deg = float(angle_deg)
    return m
