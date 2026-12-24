"""FlowVelocityNode, part 2 of 5: the checks that decide a measurement may be published.

Each one can refuse a frame. A refusal publishes quality 0 and no velocity, never a confident zero.
"""
import math
import time
import numpy as np
from std_msgs.msg import UInt8
from arati_vision.flow.flow_math import (
    PLANAR_MIN_POINTS, flow_dispersion, integrate_rate, interp_rate, robust_flow, solve_planar_motion,
    unbend,
)
from arati_vision.flow.flow_features import (
    CAUSTIC_NCC_MIN,
    patch_ncc_median,
    forward_backward_error,
)
from .flow_constants import (
    FLOW_ROT_RESIDUAL_CALIBRATED,
    FLOW_SCALE_SIGMA_FRAC,
    FLOW_UNCALIBRATED_SCALE_SIGMA_FRAC,
    _LK_PARAMS,
)
from .turn_witness import TurnWitness
from .two_planes import floor_motion


class FlowChecksMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    _lens_below_gyro = 0.0
    _pitch_left = _roll_left = None        # turn_witness.py: what the gains leave in
    _turn_say_at = 0.0

    _floor_under_objects = True         # flow_node reads the parameter
    _n_two_planes = 0

    def _drop_inconsistent_tracks(self, track, nxt, status, n_used):
        """Tracks that do not come back to where they started are not counted.

        -> (status, n_used)"""
        # FORWARD-BACKWARD, and ONLY NOW. It is a second full LK pass, so
        # running it on every arriving frame doubles the cost of the frame
        # path to decide something the ripeness check does not need -- the
        # ripeness check only asks "has enough displacement accumulated", and
        # a mistracked point cannot fake that at the scale that matters.
        # Culling belongs immediately before the estimate, which is here.
        #
        # It is the defence against the failure a pool invites: over a
        # repetitive tile lattice LK converges confidently one tile away and
        # reports status=1, returning a clean multiple of the tile pitch --
        # indistinguishable from a correct match by residual or status alone.
        if self._fb_px > 0.0 and nxt is not None and status is not None:
            fb = forward_backward_error(self._anchor_gray, track,
                                        self._anchor_pts, nxt, _LK_PARAMS)
            if fb is not None:
                st = np.asarray(status).reshape(-1).astype(bool)
                st &= (fb <= self._fb_px)
                status = st.astype(np.uint8).reshape(-1, 1)
                n_used = int(st.sum())
        return status, n_used

    def _caustics_fooled_us(self, gray, t, track, nxt, status) -> bool:
        """True when the motion is the light on the floor, not the hull.

        The interval is then refused and the anchor retaken."""
        # Sun on a bare floor. Erosion strips the filaments, but on a floor
        # with no dark texture of its own what is left are the caustic CELLS,
        # which boil between frames and still move with the waves. A rigid
        # floor keeps its patches; cells do not. Refuse rather than publish
        # the waves' speed as the hull's.
        if getattr(self, '_anchor_caustic', False) and nxt is not None:
            keep = np.asarray(status).reshape(-1).astype(bool)
            if not keep.any():
                self._anchor(gray, t)
                self._refuse('no tracked points survived on a caustic floor: '
                             'nothing to measure the texture with')
                return True
            ncc = patch_ncc_median(self._anchor_gray, track,
                                   np.asarray(self._anchor_pts).reshape(-1, 2)[keep],
                                   np.asarray(nxt).reshape(-1, 2)[keep])
            if ncc < CAUSTIC_NCC_MIN:
                self._anchor(gray, t)
                self._refuse(f'sun caustics over a floor with no texture of its '
                             f'own (patch NCC {ncc:.2f} < {CAUSTIC_NCC_MIN}): the '
                             f'motion is the waves, not the hull')
                return True
        return False

    def _true_points(self, pts):
        """Pixels with the lens and the port taken out.

        Undistort before any fit: distortion scales a displacement by a factor that
        depends on radius, and a 640x360 frame is 1.8x wider than tall, so the
        horizontal axis samples a radial range the vertical one never reaches
        (measured shift at the edge: 3.37 px in x, 1.62 px in y). Rectify after it:
        the lens is an air-side property and the port a water-side one. The principal
        point is a fixed point of the rectification.
        """
        if self._intr is not None and self._undistort:
            pts = self._intr.undistort_points(pts)
        return pts if self._refract is None else self._refract.rectify(pts)

    def _planar_refit(self, gray, nxt, status, dt, flow, n_used, disp,
                      *, anchor_points=None, record=True, t=None):
        """Translation, yaw and scale fitted together, when enabled.

        With the frame's time `t`, a prop standing on the floor is told from the
        floor (two_planes.py). -> (flow, n_used, disp)"""
        # The rigid fit. The median stands in only when there were too few
        # points to try one, and that is counted and logged. When there were
        # enough and no PLANAR_MIN_POINTS of them agree on a motion, there is no
        # flow: the median of points that disagree was wrong in 89 of 91 windows
        # on a dim floor, and the board believed it (measured-bars §138).
        h_, w_ = gray.shape[:2]
        a_pts = self._anchor_pts if anchor_points is None else anchor_points
        n_pts = nxt
        a_pts, n_pts = self._true_points(a_pts), self._true_points(n_pts)
        cx_ = self._intr.cx if self._intr is not None else w_ / 2.0
        cy_ = self._intr.cy if self._intr is not None else h_ / 2.0
        turn_px = self._turn_px(t, dt)
        if turn_px is not None:
            n_pts = unbend(a_pts, n_pts, turn_px, self._focals(), (cx_, cy_))
        # Every metric path uses the focal lengths of these coordinates,
        # including fewer than eight tracks, a refused fit, and fit disabled.
        # A raw-pixel median paired with a rectified focal scale is biased.
        flow = robust_flow(a_pts, n_pts, status)
        disp = flow_dispersion(a_pts, n_pts, status)
        yaw_img = float('nan')
        self._planar_ok = False
        if self._use_planar:
            pm = solve_planar_motion(a_pts, n_pts, status, dt,
                                     cx=cx_, cy=cy_,
                                     ransac_px=self._ransac_px)
            if pm.ok and turn_px is not None and self._floor_under_objects:
                floor = floor_motion(a_pts, n_pts, status, dt, cx=cx_, cy=cy_, turn_px=turn_px)
                if floor is not None:
                    pm = floor
                    self._n_two_planes += record
            if pm.ok:
                self._planar_ok = True
                flow = (pm.dx_px, pm.dy_px)
                n_used = pm.n_inliers
                disp = pm.residual_px
                yaw_img = self._yaw_sign * pm.yaw_rate
            elif pm.n_points >= PLANAR_MIN_POINTS:
                flow = None
                if record:
                    self._n_no_common_motion += 1
            elif record:
                self._n_median_fallback += 1
                # This interval has no image yaw. Holding the last one paired
                # it with this interval's gyro.
        if record:
            self._last_yaw_img = yaw_img
        return flow, n_used, disp

    def _watch_turn(self, v, h, t, rates) -> None:
        """Let the hull's own rocking say how much of its turn the gains leave in."""
        if self._pitch_left is None:
            self._pitch_left, self._roll_left = TurnWitness(), TurnWitness()
        # The lens hangs below the gyro, so a turn also carries it along: that part is motion.
        carried = self._lens_below_gyro / h
        self._pitch_left.see(t, rates[0], v.vx / h - carried * rates[0])
        self._roll_left.see(t, rates[1], -v.vy / h - carried * rates[1])
        now = time.monotonic()
        if now < self._turn_say_at:
            return
        pitch, roll = self._pitch_left.left(), self._roll_left.left()
        if pitch is None or roll is None:
            return
        self._turn_say_at = now + 30.0
        works = all(one.residual(0.0) == 0.0 for one in (self._pitch_left, self._roll_left))
        said = (f'[FLOW ] the hull rocks, and the gyro correction leaves {pitch[0]:+.0%} of a pitch '
                f'(+-{pitch[1]:.0%}) and {roll[0]:+.0%} of a roll (+-{roll[1]:.0%}) in the picture')
        if works:
            self.get_logger().info(f'{said}: it works')
        else:
            self.get_logger().warning(f'{said}: a turn counts as error in every speed. Near 200 % the '
                                      f'camera sits the other way round: check gyro_gain_x and gyro_gain_y')

    def _turn_px(self, t, dt):
        """The shift pitch and roll put on the whole picture over the window, or None.

        The one `flow_velocity` takes off, in the picture's own pixels.
        """
        rates = None if t is None else integrate_rate(list(self._rate_buf), *self._window(t, dt))
        if rates is None:
            return None
        fx, fy = self._focals()
        return -fx * self._gx * rates[1] * dt, -fy * self._gy * rates[0] * dt

    def _middle(self, shape):
        """The lens's axis, px of the raw frame."""
        return ((shape[1] / 2.0, shape[0] / 2.0) if self._intr is None
                else (self._intr.cx, self._intr.cy))

    def _focals(self):
        """Focal lengths (x, y) of the pixels `_true_points` gives."""
        return self._f_px, (self._refract.f_ref_y if self._refract is not None
                            else self._intr.fy if self._intr is not None else self._f_px)

    def _cross_check_yaw(self, t: float, dt: float) -> None:
        """Image-derived yaw against the gyro's. Free, and always on.

        Why this is worth its own method. The planar fit measures the
        rotation of the floor in the image, and for a downward camera that IS
        the vehicle's yaw. The gyro measures the same quantity through
        completely different physics. Two independent sensors reading one
        number is the cheapest integrity monitor available to us, and it costs
        nothing extra: both values are already computed.

        It catches precisely the class of defect that cost this session four
        bench runs and four wrong answers -- an axis swapped, a sign flipped, a
        gain 12 % out. Every one of those produced a plausible number and no
        error, and every one would show here as a standing disagreement
        between two things that must agree.

        It only reports. A disagreement does not know WHICH source is wrong,
        so acting on it would be guessing; the honest response is to say so
        loudly and let the operator or a later gate decide.
        """
        if not self._yaw_rate_buf or dt <= 0.0:
            return
        # One snapshot: the IMU callback appends on another thread.
        gy = interp_rate([(a, b, 0.0) for (a, b) in list(self._yaw_rate_buf)],
                         t - dt * 0.5)
        if gy is None:
            return
        gyro_yaw = gy[0]
        img_yaw = self._last_yaw_img
        if not math.isfinite(img_yaw):
            return                      # no fit this interval: nothing to pair
        # Only meaningful when something is actually rotating: below the gyro's
        # own noise the ratio of two near-zero numbers is noise, the same trap
        # that made a motionless bench read "rotation-dominated".
        # Feed the TIME-OFFSET estimator from the same two series. They are
        # already computed, already known to measure one quantity, and trace
        # correlation wants exactly this -- so td costs nothing extra.
        if self._td_estimate:
            self._td_est.add_image_yaw(t - dt * 0.5, img_yaw)
            self._td_est.add_gyro_yaw(t - dt * 0.5, gyro_yaw)
            now = time.monotonic()
            if now - self._td_last_fit >= 5.0:
                self._td_last_fit = now
                got = self._accept_td(
                    self._td_est.estimate(), self._td_est.quality)
                if got is not None:
                    self._td_n += 1
                    # Slew rather than jump: the offset is a property of the
                    # link, not of one window, and a step would move every
                    # subsequent velocity's stamp discontinuously.
                    self._td = 0.7 * self._td + 0.3 * got
                    if self._td_n % 6 == 1:
                        self.get_logger().info(
                            f'[FLOW ] camera<->gyro time offset '
                            f'{self._td * 1000:+.2f} ms (this window '
                            f'{got * 1000:+.2f}, quality '
                            f'{self._td_est.quality:.2f}, peak '
                            f'{self._td_est.peak_correlation:.2f})')
                        # The peak, not only the quality. Quality is height x
                        # prominence, so a low value means EITHER the two yaw
                        # series barely correlate OR they correlate broadly and
                        # the lag is poorly determined. Those want opposite
                        # responses -- distrust the sensor, or lengthen the
                        # window -- and the log could not tell them apart. The
                        # peak height was already computed and exposed by a
                        # property nothing read.

        if abs(gyro_yaw) < 0.05 and abs(img_yaw) < 0.05:
            return
        denom = max(abs(gyro_yaw), abs(img_yaw), 1e-6)
        if abs(img_yaw - gyro_yaw) / denom > self._yaw_tol:
            self._n_yaw_disagree += 1
            if self._n_yaw_disagree % 20 == 1:
                self.get_logger().warning(
                    f'[FLOW ] yaw DISAGREES: image {img_yaw:+.3f} vs gyro '
                    f'{gyro_yaw:+.3f} rad/s ({self._n_yaw_disagree} times). '
                    f'Two independent measurements of one quantity should not '
                    f'differ by {self._yaw_tol:.0%}. Suspect the camera<->body '
                    f'axis mapping, yaw_image_sign, or a gyro scale -- not the '
                    f'flow itself.')

    def _quality(self, v, n_used, disp) -> int:
        """0-255, MAVLink OPTICAL_FLOW_RAD convention: 0 = NO VALID FLOW.

        Built from the three things that actually degrade a flow fix, so a
        consumer can gate on one number instead of re-deriving them:
        how many points survived, how much they disagreed, and how much of the
        flow was rotation (the regime where translation is a small difference
        of two large numbers).
        """
        n_term = min(1.0, n_used / 40.0)
        d_term = 1.0 - min(1.0, (disp if disp is not None else math.inf) / max(v.net_flow_px, 1e-6)
                           / max(self._max_disp, 1e-6))
        r_term = 1.0 - min(1.0, v.rot_fraction / max(self._rot_max, 1e-6))
        q = int(round(255.0 * max(0.0, n_term * 0.4 + d_term * 0.3
                                  + r_term * 0.3)))
        # 0 is reserved for "no valid flow"; a poor but real fix floors at 1.
        return max(1, min(255, q))

    def _refuse(self, reason: str) -> None:
        self._n_refused += 1
        self._last_quality = 0
        self._last_reason = reason
        q = UInt8()
        q.data = 0
        self._pub_quality.publish(q)
        if self._acc.active:
            self._distance_incomplete = True
        self._publish_distance(self._acc.distance_m)
        self._maybe_log()

    def _model_variance(self, v, h, *, rates=None, tile_height=None) -> tuple:
        """Variance the fit cannot see, of vx and of vy: scale and un-removed rotation (#23).

        Each axis has its own turn: a pitch moves the picture fore and aft, a roll sideways.
        One number for both made a rolling hull unsure of its forward speed.
        """
        speed = math.hypot(float(v.vx), float(v.vy))
        var = (FLOW_SCALE_SIGMA_FRAC * speed) ** 2
        # Running on the focal parameters, by explicit permission (#80): the
        # sigma says so instead of claiming the calibrated scale.
        if getattr(self, '_cal_problem', ''):
            var += (FLOW_UNCALIBRATED_SCALE_SIGMA_FRAC * speed) ** 2
        # The floor's own spread, while the height comes from the typed
        # constant rather than read off the floor (#35): v scales with h.
        if tile_height is None:
            tile_height = getattr(self, '_tile_height', None) is not None
        if not tile_height and float(h) > 0.0:
            var += (speed * getattr(self, '_floor_sigma_m', 0.0) / float(h)) ** 2
        pr, rr = getattr(self, '_last_rates', (0.0, 0.0)) if rates is None else rates
        out = []
        for rate, gain, seen in ((pr, self._gy, self._pitch_left), (rr, self._gx, self._roll_left)):
            residual = 1.0
            if gain != 0.0 and getattr(self, '_gains_fitted', True):
                residual = FLOW_ROT_RESIDUAL_CALIBRATED
            elif gain != 0.0 and seen is not None:
                residual = seen.residual(FLOW_ROT_RESIDUAL_CALIBRATED)
            out.append(var + (residual * float(h) * float(rate)) ** 2)
        return tuple(out)
