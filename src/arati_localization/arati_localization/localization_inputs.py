"""What the localization node does with each measurement as it arrives.

One mixin of `LocalizationNode` (`localization_node.py`): every subscription
callback, and the stillness and motion-model checks they feed. Each callback
turns a message into one filter update, applied at the instant it describes.
"""

from __future__ import annotations

import math
import time

import numpy as np

from geometry_msgs.msg import (PointStamped, TwistWithCovarianceStamped)
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from arati_interfaces.msg import FloorHeading, HeadingAnchor, AratiState

from arati_localization.command_velocity import (BLOCKED)
from arati_localization import frames
from arati_localization.inekf import GRAVITY, _wrap180
from arati_localization.heading_anchor import snap_to_grid

# A dt longer than this is a GAP, not a long step. Integrating one 2 s
# interval as a single Euler step is not the same estimate as 100 steps of
# 20 ms, and the error is worst exactly when it matters -- after a dropout.
# 0.25 s is 12 missed samples at the board's 50 Hz.
MAX_PREDICT_DT_S = 0.25

# Below this the step is numerically pointless and only amplifies stamp noise.
MIN_PREDICT_DT_S = 1e-4

# ZUPT stationarity, measured rather than assumed. The board's gyro reads
# 9, -11, -3 mrad/s on a still bench (measured 2026-09-11), so 0.02 rad/s is
# roughly twice the observed noise floor -- tight enough to exclude a slow
# yaw, loose enough not to be tripped by the sensor itself.
STILL_GYRO_RAD_S = 0.02
# Per-axis peak-to-peak of the body acceleration over the window, gravity
# removed with the board attitude when there is one (see `_on_imu`). Only
# variation is motion.
STILL_ACCEL_SPREAD = 0.25          # m/s^2
IMU_HZ = 50                        # ATTITUDE and SCALED_IMU2, pinned (measured-bars: 51.6 Hz)
STILL_WINDOW = IMU_HZ              # 1.0 s
# Stillness needs a command too (issue #25). The IMU test above cannot tell
# "still" from "cruising at constant velocity": heading held, no acceleration,
# |a| = g. Flow drops out mid-transit (bare floor, turbidity), and the ZUPT then
# deleted real forward velocity at sigma 1 cm/s, once a second, in exactly the
# regime where dead reckoning was all that was left. The thruster demand is a
# NECESSARY condition -- a hull asked to move is not still -- never a
# sufficient one, since a hull commanded still drifts on a current.
#
# Centred is the board's own test (`actuation_model.CENTRE_EPS`, mixer.cpp:102):
# below it the mixer outputs neutral. Restated, not imported -- this package
# does not depend on arati_control -- and compared by a test.
DEMAND_CENTRE_EPS = 0.005
# How long a centred demand must hold before the hull can have stopped: the
# thrusters spin down and the hull coasts, so several of the command model's
# time constants, and never less than the IMU window.
DEMAND_SETTLE_TAUS = 3.0
# A board attitude older than this cannot pair with a heading anchor: the hull
# may have turned since. The board sends ATTITUDE at 50 Hz.
BOARD_ATTITUDE_MAX_AGE_S = 1.0
# The control stream has stopped after this long, and the travel stream takes over.
CONTROL_FLOW_QUIET_S = 0.5
# The frame_id of a fix that is a declared start, not a measurement (`start_at`).
START_FRAME = 'pool/start'
# A demand older than this is UNKNOWN, the same bar the model aid uses.
DEMAND_FRESH_S = 0.5
# Flow newer than this means the camera is already reporting velocity, so a
# ZUPT would add nothing and could only conflict with it.
FLOW_FRESH_S = 1.0
# The board's model velocity (/arati/board_velocity, firmware rev 21). Fresh for
# three of its 10 Hz samples; its status (carried or not) for three 1 Hz reports.
BOARD_VELOCITY_FRESH_S = 0.3
BOARD_STATUS_FRESH_S = 3.0
# Its variance is doubled: the board re-anchors its model on the same camera
# samples this filter took before the gap, so it is not wholly independent.
BOARD_VELOCITY_INFLATE = 2.0


def _stamp_s(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def _opt_stamp(msg):
    """A message's stamp in seconds, or None when it has no usable one."""
    h = getattr(msg, 'header', None)
    if h is None:
        return None
    t = _stamp_s(h)
    return t if t > 0.0 else None


def _now_or(t_newest, fallback: float) -> float:
    return t_newest if t_newest is not None else fallback


def _Rz(deg: float) -> np.ndarray:
    """Yaw about world z (NED down): positive turns north toward east."""
    a = math.radians(float(deg))
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _R_from_quat(w, x, y, z):
    """Rotation matrix from (w, x, y, z), normalised on the way in.

    The normalisation is not defensive tidiness: a quaternion that arrives
    slightly off unit length produces a matrix with determinant != 1, and
    `so3_log` of that is not a rotation vector. The filter would take the
    resulting garbage as a real innovation.

    None for a quaternion with no length or a non-finite part: that is no
    attitude at all, and the identity it used to return is a level hull facing
    the boot heading, fused at the board's 0.5 deg sigma.
    """
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not (math.isfinite(n) and n > 1e-9):
        return None
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class LocalizationInputsMixin:
    # These are estimator reference state, so snapshots must restore them.
    # The properties keep the node's existing diagnostics and callers on the
    # same copy as the replayed measurements.
    @property
    def _anchored(self):
        return self._filter._anchored

    @_anchored.setter
    def _anchored(self, value):
        self._filter._anchored = bool(value)

    @property
    def _placed(self):
        return self._filter._placed

    @property
    def _yaw_offset_deg(self):
        return self._filter._yaw_offset_deg

    @_yaw_offset_deg.setter
    def _yaw_offset_deg(self, value):
        self._filter._yaw_offset_deg = float(value)

    @property
    def _floor_ref(self):
        return self._filter._floor_ref

    @_floor_ref.setter
    def _floor_ref(self, value):
        self._filter._floor_ref = dict(value)

    # ---- inputs ---------------------------------------------------------

    def _apply(self, t, fn, *, span: float = 0.0, make=None) -> bool:
        """Run `fn(filter)` as of time `t` (retrodicted), or now (default).

        `t=None` means the input carries no stamp: it is applied at the newest
        event time, which is what on-arrival meant all along.

        False when the measurement was NOT USED: older than the replay
        horizon, or refused by the filter itself (an update returns False on a
        chi-square rejection or the B-56 gate). Every counter that says a
        channel was fused, and the NO VELOCITY AIDING warning that reads them,
        rests on this; it used to return True for anything handed over. A
        replay may run `fn` again later, so the answer kept is the first run's,
        the one made for this call.
        """
        said = []

        def run(f):
            r = fn(f)
            if not said:
                said.append(r)
            return r
        retro = getattr(self, '_retro', None)
        if retro is None:
            run(self._filter)
        else:
            if t is None:
                t = _now_or(retro.newest_t(), self._last_imu_t or 0.0)
            if not retro.run(float(t), run, span=span, make=make):
                return False
        return not said or said[0] is not False

    def _on_imu(self, msg: Imu) -> None:
        t = _stamp_s(msg.header)
        prev = self._last_imu_t
        if prev is None:
            self._last_imu_t = t
            return
        dt = t - prev
        if dt <= MIN_PREDICT_DT_S:
            # Also catches a non-monotonic stamp, which a refitted ClockMap can
            # produce: the mapping moves, so two samples can arrive out of
            # order in host time. Dropping the step is right -- a negative dt
            # integrates the state BACKWARDS and nothing downstream would show
            # it as anything but drift. The last time kept stays at the last
            # integrated instant, so the next step does not cover this span twice.
            return
        self._last_imu_t = t
        if dt > MAX_PREDICT_DT_S:
            self._n['gap'] += 1
            if not self._imu_gap_warned:
                self._imu_gap_warned = True
                self.get_logger().warning(
                    f'[LOCAL] inertial gap {dt:.2f} s > {MAX_PREDICT_DT_S} s: '
                    f'not integrating it as one IMU step -- coasting at '
                    f'constant velocity and growing the covariance for it.')
            # Coast, do not drop (issue #37). Dropping froze position for
            # the gap (flow corrects velocity, not position) and added no
            # uncertainty for time nobody measured.
            self._apply(t, lambda f, d=dt: f.coast(d), span=dt,
                        make=lambda d: (lambda f: f.coast(d)))
            # A late sample is still a live IMU: without these the node said
            # "IMU silent" and froze the odom stamp while samples arrived.
            self._last_input_t = t
            self._note_seen('imu', time.monotonic())
            return
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y,
                msg.angular_velocity.z)
        accel = (msg.linear_acceleration.x, msg.linear_acceleration.y,
                 msg.linear_acceleration.z)
        # `make` rebuilds this step over any duration, so a late measurement
        # can split it at its own instant (retro.py, issue #31).
        self._apply(t, lambda f, g=gyro, a=accel, d=dt: f.predict(g, a, d),
                    span=dt,
                    make=lambda d, g=gyro, a=accel: (
                        lambda f: f.predict(g, a, d)))
        self._last_accel = np.asarray(accel, float)
        self._n['imu'] += 1
        self._last_input_t = t
        self._note_seen('imu', time.monotonic())

        # The split, enforced here. The board owns attitude; without this
        # line the companion propagates its own and DIVERGES -- measured on
        # the vehicle before it was added: 7.1e6 m of position in 35 s. An
        # unaided inertial attitude error grows through the gravity coupling
        # (A[3:6,0:3] = skew(GRAVITY)), the accelerometer's gravity component
        # then leaks into horizontal acceleration, and the depth update's gain
        # pumps the result into x and y through the cross terms. Nothing in
        # the filter is wrong; it was simply being asked to estimate something
        # it had no information about.
        #
        # `orientation_covariance[0] < 0` is the ROS "no data" convention, and
        # a backend that cannot supply attitude must not be given a fabricated
        # one -- it would be better to diverge visibly than to converge to a
        # number nobody measured.
        R_board = (_R_from_quat(msg.orientation.w, msg.orientation.x,
                                msg.orientation.y, msg.orientation.z)
                   if msg.orientation_covariance[0] >= 0.0 else None)
        if R_board is not None:
            self._board_R = R_board
            self._board_R_at = time.monotonic()
            # Into the pool frame before the filter sees it. The board's yaw
            # is boot-relative; once anchored, handing it over raw pins the
            # filter back to boot axes at 50 Hz while `frame_id` says `pool`.
            # Rz on the LEFT changes yaw only: R = Rz(yaw) Ry(pitch) Rx(roll)
            # in the board's Z-Y-X convention, so Rz(off) R keeps roll/pitch.
            R_raw = self._board_R.copy()
            if not self._attitude_seeded:
                # The first attitude is an initialisation, not a correction.
                # The filter starts at identity; the board starts wherever the
                # hull is pointing. Measured on the vehicle at -168.3 deg of
                # yaw, correcting into that from identity produced 345
                # rejected measurements, one gate-lockout break, and 0.9 m of
                # position error laid down during the transient -- error that
                # never goes away, because nothing observes horizontal
                # position until a fix arrives.
                #
                # An estimator with no prior information should ADOPT the
                # first measurement, not argue with it.
                self._attitude_seeded = True
                # An EVENT, so a replay from before the seed re-applies it.
                self._apply(t, lambda f, R=R_raw: setattr(
                    f.X, 'R', _Rz(f._yaw_offset_deg) @ R))
                self.get_logger().info(
                    f'[LOCAL] seeded attitude from the board: '
                    f'yaw {self._filter.X.yaw_deg():+.1f} deg')
            self._apply(t, lambda f, R=R_raw, s=self._attitude_sigma_deg:
                        f.update_attitude(_Rz(f._yaw_offset_deg) @ R,
                                          sigma_deg=s))
            self._n['att'] += 1

        # Stationarity evidence for the ZUPT, kept per sample: the body's own
        # acceleration, gravity removed with this sample's board attitude, per
        # axis. It was |a|, the magnitude, chosen because tilt cannot change
        # it -- and neither, to first order, can a horizontal push: 0.4 m/s^2
        # sideways moves |a| by 0.008, so a hull shoved along with the gyro
        # quiet read as still (test_the_unrun_branches). Without an attitude
        # the raw axes stand in; the gyro gate bounds the tilt they can see.
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                      msg.linear_acceleration.z], dtype=float)
        if R_board is not None:
            a = a + R_board.T @ GRAVITY
        w = msg.angular_velocity
        self._still.append((max(abs(w.x), abs(w.y), abs(w.z)), a))
        if self._zupt_enabled:
            self._maybe_zupt()

    def _on_state(self, msg: AratiState) -> None:
        t = _opt_stamp(msg)
        depth = float(msg.depth_m)
        if not math.isnan(depth):
            ok = self._apply(t, lambda f, d=depth, s=self._depth_sigma:
                             f.update_depth(d, sigma=s))
            self._n['depth' if ok else 'depth_refused'] += 1
            if ok:
                self._note_seen('depth', time.monotonic())
        yaw = float(msg.yaw_deg)
        # NaN is the documented absence sentinel, and on srot it is now what a
        # board with an unhealthy BNO actually publishes. Feeding NaN into the
        # update would poison every state through the gain, silently.
        if self._use_yaw and not math.isnan(yaw):
            # The same board yaw as the attitude stream, so the same offset --
            # raw, it would drag an anchored filter back to boot axes.
            ok = self._apply(t, lambda f, y=yaw, s=self._yaw_sigma_deg:
                             f.update_yaw(_wrap180(y + f._yaw_offset_deg), sigma_deg=s))
            self._n['yaw' if ok else 'yaw_refused'] += 1

    def _note_seen(self, key: str, t: float) -> None:
        """Arrival of a fused sample, for the state message's input ages."""
        seen = self.__dict__.setdefault('_seen', {})
        seen[key] = t

    def _flow_now(self, t_meas, vx: float, vy: float, var_x: float,
                  var_y: float):
        """Carry a flow sample to NOW, when nothing else accounts for its age.

        With retrodiction off (the default) A STAMP WAS IGNORED (issue #31).
        Flow is stamped at the middle of its baseline -- up to 375 ms back --
        and was compared with the CURRENT state at its own, overconfident
        variance. During a turn on a current, or any acceleration, the motion
        in between became innovation the filter believed: measured in
        `test_a_stale_flow_sample_no_longer_bends_velocity_on_a_turn` at
        4.5 cm/s, exactly |v| |w| age.

        Widening the variance alone was tried and does not work: flow is
        the only horizontal velocity observer, so a bias at any variance still
        wins in the end (4.50 -> 4.50 cm/s). The sample is instead MOVED to
        now (`RIEKF.body_velocity_now`) and keeps half the move as 1-sigma for
        the rate and acceleration it assumed held. With retrodiction on, it is
        applied at its own instant and none of this runs.
        """
        if (getattr(self, '_retro', None) is not None or t_meas is None
                or self._last_imu_t is None
                or getattr(self, '_last_accel', None) is None):
            return vx, vy, var_x, var_y
        now, d = self._filter.body_velocity_now(
            vx, vy, self._last_accel, self._last_imu_t - t_meas)
        return (float(now[0]), float(now[1]),
                var_x + (0.5 * float(d[0])) ** 2,
                var_y + (0.5 * float(d[1])) ** 2)

    def _on_control_flow(self, msg: TwistWithCovarianceStamped) -> None:
        """The stream the board steers on: every frame, through turns, and a hull
        that holds still reads zero (BUGS B-182)."""
        self._control_flow_at = time.monotonic()
        self._on_flow(msg)

    def _on_travel_flow(self, msg: TwistWithCovarianceStamped) -> None:
        """One speed per few pixels of travel: silent on a still hull, so it is used
        only while the other is not there (no known scale, or too few tracks)."""
        if time.monotonic() - getattr(self, '_control_flow_at', -math.inf) > CONTROL_FLOW_QUIET_S:
            self._on_flow(msg)

    def _on_flow(self, msg: TwistWithCovarianceStamped) -> None:
        """Downward optical flow: the DVL we do not have.

        X AND Y ONLY. A bottom-looking camera cannot see vertical velocity,
        and the flow node says so by marking `covariance[14]` as -1.0 -- the
        ROS convention for an unobserved component. Its `linear.z` is 0.0
        because nothing ever set it, and feeding that to a 3-D update asserts
        at full confidence that the hull is not moving vertically, which
        fights the depth channel on every dive.

        The variances are the flow node's own, computed per sample from the
        standard error of the mean over its RANSAC inliers. A textured floor
        and a bare one do not deserve equal weight, and the constant sigma
        this used to pass threw that distinction away.
        """
        v = msg.twist.twist.linear
        if math.isnan(v.x) or math.isnan(v.y):
            return
        var_x = float(msg.twist.covariance[0])
        var_y = float(msg.twist.covariance[7])
        # A non-positive variance is the "no data" marker, not a confident
        # zero. Falling back to the parameter keeps a publisher that does not
        # fill covariance usable instead of silently un-weighting it.
        floor = self._flow_sigma ** 2
        if not (var_x > 0.0) or not math.isfinite(var_x):
            var_x = floor
        if not (var_y > 0.0) or not math.isfinite(var_y):
            var_y = floor
        t_meas = _opt_stamp(msg)
        vx_now, vy_now, var_x, var_y = self._flow_now(t_meas, v.x, v.y,
                                                      var_x, var_y)
        if not self._apply(t_meas,
                           lambda f, vx=vx_now, vy=vy_now, a=max(var_x, 1e-6),
                           b=max(var_y, 1e-6), r=self._flow_lever_arm:
                           f.update_body_velocity_xy(vx, vy, a, b, lever_arm=r)):
            # Older than the replay horizon, or rejected by the filter: NOT
            # fused, so not counted as fused -- the aiding diagnostic read
            # refused samples as aid.
            self._n['flow_refused'] += 1
            return
        self._n['flow'] += 1
        now = time.monotonic()
        dt = min(now - self._last_flow_t, 0.25) if self._last_flow_t > 0.0 else 0.0
        self._last_flow_t = now
        self._note_seen('flow', now)
        state = self._motion.observe(self._model, v.x, v.y, dt)
        # Never learn from a hull that is not moving as told: a pinned hull
        # would teach the model that thrust makes no speed.
        if not self._motion.suspect and state != BLOCKED:
            self._model.learn(v.x, v.y)      # the easy regime teaches the hard one
        self._report_motion(state)

    def _report_aiding(self) -> None:
        """Publish whether horizontal position is observable, on change.

        Called from the publish timer rather than from an input handler,
        because the thing being reported is the ABSENCE of an input -- there is
        no callback for flow that did not arrive.
        """
        # Fails closed (issue #52): this feed is a safety input, and a gate
        # that cannot be read has not said the position is observable.
        observed, unread = False, 'this filter has no observability gate'
        probe = getattr(self._filter, '_velocity_is_observed', None)
        if getattr(self, '_last_input_t', 0.0) <= 0.0:
            # Nothing fused yet: the initial covariance is not an observation.
            # The gate read "aided" here, and the node logged "aiding restored"
            # with no input at all (seen on the bench replay, BUGS B-131).
            # Say nothing until there is something to say.
            return
        if probe is not None:
            try:
                observed, unread = bool(probe()), ''
            except Exception as exc:                       # noqa: BLE001
                unread = f'the observability gate raised {exc!r}'
        state = 'aided' if observed else 'unaided'
        # Aided by a velocity the flow node scaled with no valid calibration
        # (#80) is not the same claim as aided: say which, on the same topic.
        cal = getattr(self, '_flow_cal', None)
        if observed and cal is not None and cal != 'calibrated':
            state = 'aided (flow uncalibrated)'
        if state == self._aiding_state:
            return
        self._aiding_state = state
        if unread:
            self.get_logger().error(f'[LOCAL] UNAIDED: {unread}, so the '
                                    f'position is not known to be observable.')
        elif state == 'unaided':
            self.get_logger().warning(
                '[LOCAL] UNAIDED: velocity is unobserved, so depth and yaw '
                'updates are being REFUSED (B-56) and horizontal position is '
                'dead reckoning. The pose still publishes and still looks '
                'healthy -- do not act on absolute position.')
        else:
            self.get_logger().info('[LOCAL] aiding restored: position observable')
        pub = getattr(self, '_pub_aiding', None)
        if pub is not None:
            pub.publish(String(data=state))

    def _report_motion(self, state: str) -> None:
        if state == self._motion_state:
            return
        self._motion_state = state
        if state == BLOCKED:
            self.get_logger().warning(
                f'[LOCAL] BLOCKED on body {self._motion.axis}: thrust is '
                f'commanded and the floor is not moving. Against a prop, '
                f'snagged, or a thruster is dead.')
        pub = getattr(self, '_pub_motion', None)
        if pub is not None:
            pub.publish(String(data=state))

    def _on_demand(self, msg) -> None:
        """The thruster demand in force (NaN = unknown). Advances the model's lag.

        Arrival time on `monotonic()`, not the header: the lag integrates a
        host-side quantity the manager sampled on its own timer, and the gap is
        capped so a stalled publisher cannot become one enormous step.
        """
        now = time.monotonic()
        dt = 0.0 if self._last_demand_t is None else min(now - self._last_demand_t, 0.25)
        self._last_demand_t = now
        x, y = float(msg.vector.x), float(msg.vector.y)
        if math.isfinite(x) and math.isfinite(y):
            self._model.step(x, y, dt)
        else:
            self._model.step(None, None, dt)
        centred = (math.isfinite(x) and math.isfinite(y)
                   and max(abs(x), abs(y)) < DEMAND_CENTRE_EPS)
        if not centred:
            self._centred_since = None
            if math.isfinite(x) and math.isfinite(y):
                self._thrust_seen = True
        elif getattr(self, '_centred_since', None) is None:
            # The settle lets a hull coast to a stop after thrust. One never
            # commanded since start has nothing to coast out of: waiting 3 s
            # there dead-reckoned 0.71 m on the real bench recording before the
            # first ZUPT (measured-bars 99). Settled from the start instead.
            self._centred_since = (now if getattr(self, '_thrust_seen', False)
                                   else -math.inf)

    def _on_board_velocity(self, msg: TwistWithCovarianceStamped) -> None:
        """The board's model velocity: body FRD at the IMU, x and y only."""
        v = msg.twist.twist.linear
        var = max(float(msg.twist.covariance[0]), float(msg.twist.covariance[7]))
        if not (math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(var) and var > 0.0):
            return
        self._board_velocity = (time.monotonic(), _opt_stamp(msg), float(v.x), float(v.y), var)

    def _on_board_velocity_status(self, msg: String) -> None:
        """Whether a learnt model on the board carries both axes now."""
        import json
        try:
            carried = bool(json.loads(msg.data).get('carried', False))
        except (ValueError, AttributeError):
            carried = False
        self._board_carried = (time.monotonic(), carried)

    def _board_aid(self) -> bool:
        """In a flow gap, the board's model velocity, if a learnt model carries it.

        One model, on the board (owner 2026-12-20): thrust from measured RPM,
        learnt from the same camera, its error bounded by drag in a gap and its
        sigma adapted to its own innovations (srot-control-board velocity_model).
        The state is the IMU's velocity and so is the board's, so there is no
        lever arm. Each board sample is fused once.
        """
        now = time.monotonic()
        bv = getattr(self, '_board_velocity', None)
        st = getattr(self, '_board_carried', None)
        if (bv is None or now - bv[0] > BOARD_VELOCITY_FRESH_S or st is None
                or now - st[0] > BOARD_STATUS_FRESH_S or not st[1]):
            return False
        heard, t, vx, vy, var = bv
        if heard == getattr(self, '_board_aided_at', None):
            return True                 # this sample is in; the board still carries it
        var *= BOARD_VELOCITY_INFLATE
        if not self._apply(t, lambda f: f.update_body_velocity_xy(vx, vy, var, var)):
            return False
        self._board_aided_at = heard
        self._n['board'] += 1
        return True

    def _maybe_model_aid(self) -> None:
        """When flow has gone quiet, aid velocity from a model.

        The board's model first (`_board_aid`); the host's demand model only
        when the board does not carry one (firmware before rev 21, or nothing
        learnt yet). Only while flow is stale, on the same `FLOW_FRESH_S` the
        ZUPT uses, so there is one notion of "flow is dead". With flow live a
        model would be fed back the numbers it was fitted to.
        """
        if not self._model_aid:
            return
        if time.monotonic() - self._last_flow_t < FLOW_FRESH_S:
            return
        if self._board_aid():
            return
        if self._last_demand_t is None or time.monotonic() - self._last_demand_t > DEMAND_FRESH_S:
            return
        p = self._model.predict()
        if p is None:
            return
        if self._apply(None, lambda f, p=p: f.update_body_velocity_xy(p[0], p[1], p[2], p[3])):
            self._n['model'] += 1

    def _maybe_zupt(self) -> None:
        """Stand still and the filter learns from it -- but only if it IS still.

        ZUPT turns a stationary interval into a direct observation of the
        velocity error that has accumulated, which keeps inertial growth
        linear rather than quadratic. It matters exactly when flow is absent:
        with flow running, a still hull already measures zero and this adds
        nothing.

        The caller owns the stationarity test, and getting it wrong is how a
        ZUPT ruins a filter -- declaring "still" during a slow constant-speed
        transit deletes real motion. So stillness is MEASURED, never assumed
        and never taken from mission intent: the hull station-keeping against
        a current is commanded still and is not. The board reports its own
        gyro and accelerometer at 50 Hz, which is the same reasoning that let
        us measure bench stillness rather than assume it.
        """
        if len(self._still) < self._still.maxlen:
            return
        now = time.monotonic()
        if now - self._last_flow_t < FLOW_FRESH_S:
            return                      # flow is live; it already says zero
        # The command veto: known, centred, and long enough to have stopped.
        # Unknown demand is NOT stillness -- on srot it is unknown precisely
        # while the board runs a move.
        since = getattr(self, '_centred_since', None)
        if (since is None or self._last_demand_t is None
                or now - self._last_demand_t > DEMAND_FRESH_S):
            return
        settle = max(STILL_WINDOW / IMU_HZ,
                     DEMAND_SETTLE_TAUS * float(self._model.tau_s))
        if now - since < settle:
            return
        gyro = [g for g, _ in self._still]
        if max(gyro) > STILL_GYRO_RAD_S:
            return
        # The SPREAD on each axis, not a level -- a constant (a tilt the
        # attitude got slightly wrong, a bias) is not motion. Variation is.
        acc = np.array([a for _, a in self._still])
        if float(np.max(acc.max(axis=0) - acc.min(axis=0))) > STILL_ACCEL_SPREAD:
            return
        if self._apply(None, lambda f, s=self._zupt_sigma: f.update_zero_velocity(sigma=s)):
            self._n['zupt'] += 1
            self._note_seen('zupt', now)
        self._still.clear()

    def _on_flow_calibration(self, msg) -> None:
        """The flow node's latched calibration state; re-reported on change."""
        self._flow_cal = str(msg.data)
        if self._flow_cal != 'calibrated':
            self.get_logger().warning(
                f'[LOCAL] flow velocity is {self._flow_cal}: its scale is the '
                f'focal parameters, not a calibration')

    def _on_heading(self, msg: HeadingAnchor) -> None:
        """Apply a fresh, capture-paired board-to-pool heading correction.

        The sender carries both headings from the SAME observation. Pairing an
        old absolute angle with the latest board yaw creates a new, wrong zero
        after a turn. The topic is volatile; a late joiner must ask for a new
        anchor. There is no board epoch on this interface, so a reboot still
        requires a new anchor rather than reusing a saved correction.
        """
        heading = float(msg.absolute_yaw_deg)
        board_yaw = float(msg.board_yaw_deg)
        t = _opt_stamp(msg)
        now = self.get_clock().now().nanoseconds * 1e-9
        if (t is None or not math.isfinite(t)
                or not 0.0 <= now - t <= BOARD_ATTITUDE_MAX_AGE_S
                or not all(map(math.isfinite, (heading, board_yaw)))
                or msg.header.frame_id != 'pool'):
            self.get_logger().warning(
                '[LOCAL] heading anchor REFUSED: needs finite, capture-paired '
                'headings in pool with a fresh, non-future stamp.')
            return
        age = time.monotonic() - getattr(self, '_board_R_at', -math.inf)
        if self._board_R is None or age > BOARD_ATTITUDE_MAX_AGE_S:
            self.get_logger().warning(
                '[LOCAL] heading anchor REFUSED: no fresh board attitude.')
            return
        offset = _wrap180(heading - board_yaw)
        was_anchored = self._anchored

        def anchor(f, off=offset):
            delta = _wrap180(off - f._yaw_offset_deg)
            f.rotate_world_yaw(delta, preserve_position=f._anchored)
            f._yaw_offset_deg = off
            f._anchored = True
            f._floor_ref.clear()

        if not self._apply(t, anchor):
            return
        self._n['yaw'] += 1
        if not was_anchored:
            st = getattr(self, '_tf_static', None)
            if st is not None:
                st.sendTransform(frames.to_msg(frames.anchored_edge(),
                                               self.get_clock().now().to_msg()))
            self.get_logger().info(
                f'[LOCAL] heading anchored at {heading:+.1f} deg (paired board '
                f'{board_yaw:+.1f}, offset {offset:+.1f}): output axes are pool.')

    def _on_floor_grid(self, msg: FloorHeading) -> None:
        """The floor's tile grid: a DRIFT BOUND on yaw, not a heading source.

        What this can and cannot do. A square grid is identical from four
        directions, so it can never say which way the hull faces. What it can
        say is that the residual between our heading and the grid should be
        CONSTANT -- so any movement of that residual is accumulated gyro drift,
        and removing it bounds the drift without a magnetometer. Our hull
        deliberately never fuses one, because the thrusters sit beside it.

        Gated hard: a correction larger than `grid_max_correction_deg` means
        the estimate and the floor disagree about which grid line is which, and
        applying it would snap the hull 90 degrees onto the wrong branch. A
        drifting heading is still roughly right; a confidently wrong one is
        not. So a large disagreement is REFUSED and counted, never applied.

        Only while anchored. Before the anchor our yaw is in the board's boot
        frame, and pulling a boot-frame heading onto a pool-frame grid would
        combine two unrelated angles into a confident wrong one.
        """
        self._bound_yaw(float(msg.heading_deg), 90.0, 'grid', _opt_stamp(msg))

    def _on_lane_line(self, msg: FloorHeading) -> None:
        """The lane line's heading, modulo 180: the grid's drift bound, but
        a line is identical from two ends rather than four, so a wrong branch
        is 180 degrees away instead of 90 -- the bound is far harder to alias.
        """
        self._bound_yaw(float(msg.heading_deg), 180.0, 'lane', _opt_stamp(msg))

    def _bound_yaw(self, angle_deg: float, period_deg: float, key: str,
                   t=None) -> None:
        """Pull yaw onto a floor feature of symmetry `period_deg`, or refuse.

        `t` is the camera frame the angle was read from. The snap runs INSIDE
        the replayed update, against the yaw the filter had at that instant:
        during a turn the heading of now is somewhere else, and comparing the
        two pulled yaw toward where the hull had been (BUGS B-91).

        The bound holds the residual CONSTANT, not zero. The angle is the
        feature in the image: it differs from the pool heading by the camera's
        mount yaw, the image-angle convention (a lane along the hull reads 90)
        and the feature's own direction in the pool, none of them known here.
        So the first read after each anchor, when yaw is the anchor's, records
        that residual, and later reads bound drift against it. Holding it at
        zero refused every lane line along the pool's x axis and pulled a
        grid under any mount not square to the hull (BUGS B-133).
        """
        if not self._anchored:
            return
        if not math.isfinite(angle_deg):
            self._n[f'{key}_refused'] += 1
            return
        refused, referenced = [], []

        def bound(f, a=angle_deg, s=self._grid_sigma_deg):
            # Reference creation is an estimator event, including on replay.
            # Snapshot restoration removes any reference established later.
            if not f._anchored:
                refused.append(True)
                return None
            refs = f._floor_ref
            if key not in refs:
                ref = _wrap_period(f.X.yaw_deg() - a, period_deg)
                if not math.isfinite(ref):
                    refused.append(True)
                    return None
                refs[key] = ref
                referenced.append(True)
                return True                      # reference, never an update
            snapped = snap_to_grid(f.X.yaw_deg(), a + refs[key],
                                   max_correction_deg=self._grid_max_corr_deg,
                                   period_deg=period_deg)
            if snapped is None:
                refused.append(True)
                return None
            before = f.X.yaw_deg()
            ok = f.update_yaw(snapped, sigma_deg=s)
            if ok:
                # Subsequent board events read this offset at THEIR time,
                # including when they are replayed after a late floor sample.
                moved = _wrap180(f.X.yaw_deg() - before)
                f._yaw_offset_deg = _wrap180(f._yaw_offset_deg + moved)
            return ok

        if not self._apply(t, bound) or refused:
            self._n[f'{key}_refused'] += 1
            return
        if referenced:
            return                               # a reference is not a correction
        self._n[key] += 1

    def _on_fix(self, msg: PointStamped) -> None:
        """A pool-frame position, from `fix_position()` or `fix_from_prop()`.

        `point.z` carries the sigma the producer derived (range-dependent for
        a single-prop fix, because pose error from a planar target grows with
        the square of range). <= 0 means the producer had none, and the node's
        parameter stands in -- absence, not a silent zero, which here would
        mean infinite confidence.

        The first fix after the anchor places the hull in the pool, and so does
        a declared start (`start_at`, frame `START_FRAME`): neither is held
        against where the filter thought it was.
        """
        frame = getattr(getattr(msg, 'header', None), 'frame_id', '')
        declared = frame == START_FRAME
        if (frame == 'pool' or declared) and not self._anchored:
            # The mission believes it anchored; this node refused the heading
            # (no board attitude to pair it with). Fused here, a pool position
            # lands in boot axes, wrong by the rotation between them.
            self._n['fix_refused'] += 1
            self.get_logger().warning(
                f'[LOCAL] position fix ({msg.point.x:+.2f}, {msg.point.y:+.2f}) '
                f'in `pool` REFUSED: this node has no heading anchor, so its '
                f'state is in boot axes (`odom_ned`). Anchor again.')
            return
        sigma = float(msg.point.z)
        if not (sigma > 0.0) or not math.isfinite(sigma):
            sigma = self._fix_sigma
        if not self._apply(_opt_stamp(msg),
                           lambda f, xy=(msg.point.x, msg.point.y), s=sigma:
                           f.update_position(xy, sigma=s, places=f._anchored and (
                               declared or not f._placed))):
            # Older than the replay horizon, or refused by the chi-square gate.
            # Said out loud: the caller of fix_from_prop believes it worked.
            self._n['fix_refused'] += 1
            p = self._filter.X.p
            self.get_logger().warning(
                f'[LOCAL] position fix ({msg.point.x:+.2f}, {msg.point.y:+.2f}) '
                f'sigma {sigma:.2f} m REFUSED against the estimate '
                f'({p[0]:+.2f}, {p[1]:+.2f}) sigma '
                f'{math.sqrt(max(self._filter.P[6, 6], self._filter.P[7, 7])):.2f} m: '
                f'the gate or the replay horizon; a wrong prop, or a filter '
                f'certain and wrong')
            return
        self._n['fix'] += 1


def _wrap_period(deg: float, period: float) -> float:
    """`deg` wrapped to (-period/2, period/2]."""
    r = float(deg) % period
    return r - period if r > period / 2.0 else r
