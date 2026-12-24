"""FlowVelocityNode, part 4 of 5: every topic the node writes, and its periodic log.
"""
import math
import time
from collections import Counter
from std_msgs.msg import Float32, Float32MultiArray, UInt8
from geometry_msgs.msg import TwistWithCovarianceStamped
from arati_vision.flow.flow_timing import interval_midpoint, physical_window


def tracks_msg(anchor_pts, nxt, status, t: float):
    """A `FlowTracks` of the pairs `status` kept, stamped with the frame time.

    None when nothing survived: an empty message would draw as a floor with
    nothing on it, which is a different statement.
    """
    import numpy as np
    from arati_interfaces.msg import FlowTracks
    if anchor_pts is None or nxt is None or status is None:
        return None
    keep = np.asarray(status).reshape(-1).astype(bool)
    a = np.asarray(anchor_pts, dtype=np.float32).reshape(-1, 2)[keep]
    b = np.asarray(nxt, dtype=np.float32).reshape(-1, 2)[keep]
    if not len(a):
        return None
    m = FlowTracks()
    m.header.stamp.sec = int(t)
    m.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1_000_000_000
    m.anchor_xy = a.reshape(-1).tolist()
    m.now_xy = b.reshape(-1).tolist()
    return m


# The board stops a measured leg when its camera speed is older than this (Hengla
# `fused_distance.h`, settle_age_us), so a longer silence is worth a line.
CONTROL_QUIET_S = 0.25


class FlowPublishMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    # Why the board's own speed samples were held back since the last one went out.
    _control_sent = 0
    _control_why = _control_told_why = ''
    _control_said_at = _control_told = -math.inf
    _control_held = Counter()       # each node makes its own in __init__

    # ── outputs ─────────────────────────────────────────────────────────────
    def _stamp_for(self, t_end: float, dt: float) -> float:
        """When this velocity actually happened, in host time.

        THREE CORRECTIONS, and the first is the biggest error in the whole
        pipeline:

        1. The midpoint. Flow measures DISPLACEMENT over an interval, so
           dividing by dt gives the AVERAGE velocity across it -- which belongs
           at the middle. PX4 defines its own flow delay parameter exactly so:
           "to the middle of the optical flow integration interval". Our
           baseline is ADAPTIVE and stretches to 0.75 s when the hull is slow,
           so stamping at the END is wrong by up to 375 ms, and worst precisely
           during station-keeping.

        2. Half the exposure. The standard image timestamp is mid-exposure.
           Ours reads 15.7 ms on AUTO exposure -- 7.85 ms, larger on its own
           than the 6 ms tolerance, and it MOVES with the light. Its SIGN is
           the driver's stamp source: uvcvideo stamps the START, so this ADDS
           (issue #34; it used to subtract, a full exposure wrong). Applied
           only when `exposure_us` is set, and no launch sets it, so on the
           vehicle this term is 0 and `td` carries the lag.

        3. td. Whatever fixed lag remains, from `TimeOffset`.
        """
        a, b = self._window(t_end, dt)
        return interval_midpoint(a, b) if self._mid else b

    def _window(self, t_end: float, dt: float) -> tuple:
        """The physical interval of this pair, the one every consumer reads:
        the stamp above, the gyro de-rotation and the rate probes in
        flow_frame (issue #815)."""
        return physical_window(t_end, dt, self._exposure_units, self._stamp_src, self._td)

    def _velocity_message(self, v, t, n_used, disp, h, dt, model_variance):
        m = TwistWithCovarianceStamped()
        t = self._stamp_for(t, dt)
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int((t - int(t)) * 1e9)
        m.header.frame_id = f'{self._cam}_cam'
        m.twist.twist.linear.x = float(v.vx)
        m.twist.twist.linear.y = float(v.vy)

        # Covariance from the data, not a constant. velocity = scale * mean
        # flow, so var(v) = scale^2 * var(flow) / N -- the standard error of the mean,
        # with the per-axis sigma taken as the median radial spread of the points.
        # For Gaussian noise that spread is about 1.18 times the per-axis sigma,
        # so this variance errs high, not low. A constant here would tell a filter the
        # estimate is equally good on a textured floor and a bare one.
        scale = h / (self._f_px * dt)
        sigma_px = (disp if disp is not None else 1.0) / math.sqrt(
            max(n_used, 1))
        var = (scale * sigma_px) ** 2
        if getattr(v, 'low_motion', False):
            var += (scale * self._min_flow) ** 2
        m.twist.covariance[0] = var + model_variance[0]          # vx
        m.twist.covariance[7] = var + model_variance[1]          # vy
        for i in (14, 21, 28, 35):           # z / rpy unobserved here
            m.twist.covariance[i] = -1.0
        return m

    def _publish_control_velocity(self, v, t, n_used, disp, h, dt, model_variance) -> None:
        m = self._velocity_message(v, t, n_used, disp, h, dt, model_variance)
        m.header.frame_id = 'arati'   # flow_velocity already gives body FRD
        self._pub_control_vel.publish(m)
        self._control_sent += 1
        self._control_said_at = t
        self._control_held.clear()

    def _say_the_board_waits(self, t) -> None:
        """Why the board's speed samples stopped: once for each reason, and again every 10 s."""
        quiet = t - self._control_said_at
        if not 0.0 <= quiet < math.inf:
            self._control_said_at = t           # the first picture, or the clock stepped back
            return
        if quiet <= CONTROL_QUIET_S or not self._control_held:
            return
        (why, _), *_ = self._control_held.most_common(1)
        now = time.monotonic()
        if why == self._control_told_why and now - self._control_told < 10.0:
            return
        self._control_told, self._control_told_why = now, why
        held = ', '.join(f'{n} x {w}' for w, n in self._control_held.most_common(3))
        self.get_logger().warning(f'[FLOW ] no speed for the board in the last {quiet:.1f} s: {held}')

    def _publish_velocity(self, v, t, n_used, disp, h, dt, quality) -> None:
        self._pub_vel.publish(self._velocity_message(v, t, n_used, disp, h, dt,
                                                    self._model_variance(v, h)))

        qm = UInt8()
        qm.data = int(quality)
        self._pub_quality.publish(qm)
        self._maybe_log(v, n_used, h)

    def _publish_tracks(self, nxt, status, t: float) -> None:
        """The surviving anchor -> now pairs of this interval, for a viewer."""
        if self._pub_tracks.get_subscription_count() == 0:
            return
        msg = tracks_msg(self._anchor_pts, nxt, status, t)
        if msg is not None:
            self._pub_tracks.publish(msg)

    def _publish_distance(self, dist: float) -> None:
        # A skipped interval cannot be recovered from a later good sample.
        # Keep the partial integral for diagnostics, but never advertise it
        # as the completed start/stop displacement to the manager.
        if getattr(self, '_distance_incomplete', False):
            dist = math.nan
        m = Float32()
        m.data = float(dist)
        self._pub_dist.publish(m)
        dbg = Float32MultiArray()
        dbg.data = [float(dist), (float('nan') if self._last_height is None
                                     else float(self._last_height)),
                    float(self._n_tracks), 1.0 if self._acc.active else 0.0,
                    float(self._last_quality)]
        self._pub_debug.publish(dbg)

    def _maybe_log(self, v=None, n_used=0, h=None) -> None:
        now = time.monotonic()
        if now - self._last_log < 1.0:
            return
        self._last_log = now
        with self._slot_lock:
            dropped, self._dropped = self._dropped, 0
        if v is not None and v.ok:
            self.get_logger().info(
                f'[FLOW ] v=({v.vx:+.3f},{v.vy:+.3f})m/s  q={self._last_quality} '
                f'h={h:.2f}m pts={n_used} rot={v.rot_fraction:.2f} '
                f'yaw_img={self._last_yaw_img:+.3f} '
                f'd={self._acc.distance_m:+.3f}m  skipped={dropped} '
                f'median_fallback={self._n_median_fallback} '
                f'no_common_motion={self._n_no_common_motion} '
                f'two_planes={self._n_two_planes} '
                f'floor_reading={self._n_still} sent, {self._still_ms:.0f} ms '
                f'doubt={max(self._still_new.doubt) if self._still_new else math.nan:.2f} '
                f'heading_gap={getattr(self, "_n_heading_gap", 0)} '
                # Both were counted and never surfaced. rot_anchor is how
                # often rotation ripeness fired -- the ONLY way to tell at the
                # pool whether the cap is doing anything (it buys intervals,
                # not accuracy, so it is invisible in the distance). td_rej is
                # how often a time-offset fit was refused; a rising count with
                # a flat td means the estimator is running and never trusted.
                f'rot_anchor={self._n_rot_anchor} '
                f'td_rej={self._td_rejected}')
        else:
            self.get_logger().info(
                f'[FLOW ] REFUSING: {self._last_reason}  '
                f'(q=0, {self._n_refused} refused / {self._n_ok} used)  '
                f'skipped={dropped} rot_anchor={self._n_rot_anchor} '
                f'td_rej={self._td_rejected}')
