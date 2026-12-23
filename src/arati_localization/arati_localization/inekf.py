"""Right-invariant EKF on SE_2(3): where the hull is, from what it can feel.

Why invariant and not a quaternion EKF. The error dynamics of a filter whose
state lives on a matrix Lie group satisfy a LOG-LINEAR differential equation, so
the linearisation carries minimal approximation error and -- the part that
matters -- DOES NOT DEPEND ON THE CURRENT ESTIMATE. A standard EKF linearised
about a bad attitude estimate stays bad because the Jacobian it uses is wrong in
exactly the direction the error is. An InEKF started 90 degrees off converges
anyway. Potokar et al., RA-L 2021, show it directly for underwater navigation
with our sensor set: IMU plus body-frame velocity, with depth as a singleton
measurement.

Handedness: Right-invariant -- and the original reason written here was
WRONG, so it is corrected rather than quietly deleted. This paragraph used to
argue "three of our five measurements are body-frame, therefore right-
invariant". The convention runs the other way: a BODY-frame observation (DVL
or flow velocity) is the exact one for the LEFT-invariant form, and a
WORLD-frame observation (GPS, a pool position fix) is exact for the RIGHT.

What actually settles it is that the distinction matters less than the
argument assumed. Recent work shows the left and right IEKF are the same
algorithm when the error reset is applied consistently, so handedness is not
the performance decision it is often presented as. What this filter does keep
is the property that pays: the correction is injected on the LEFT
(`dX * X`, see `_inject`), biases are carried additively OUTSIDE the
exponential, and `A[3:6,0:3] = skew(GRAVITY)` couples attitude error into
velocity error. All three match RossHartley/invariant-ekf, the reference C++
implementation, line for line.

So: every measurement here except the exact body-velocity form is "imperfect"
in the strict sense, which is a known and accepted approximation -- Potokar et
al. say the same of depth as a singleton. It is not an oversight, and it is
also not the carefully-reasoned frame-counting decision this file used to
claim.

And the trap the literature names. Autonomous error propagation survives ONLY
If velocity is held in the world frame. Store body velocity instead and
state-dependent Coriolis and curvature terms appear and log-linearity is gone --
the filter still runs, still produces a pose, and has quietly lost the property
it was chosen for. So `v` here is world-frame, always, and the body-frame
measurement is converted at the update rather than the state being stored the
convenient way.

Two honest caveats, carried not glossed:
  1. **Bias states break exactness.** With noise and bias the log-linear error
     system is only approximate. The convergence behaviour is still better than
     a quaternion EKF's, but the theoretical guarantee is weaker than the
     headline. We need bias states anyway.
  2. **Our BNO already fuses attitude in hardware** (mag-free, drift under
     0.01 deg/min at rest). Whether to propagate on raw gyro or consume that
     quaternion as an attitude measurement is a question for logged data, not
     for principle, and this module supports both: skip `predict`'s gyro and
     call `update_attitude`, or propagate and do not.

State X in SE_2(3), a 5x5 matrix:

    X = [ R  v  p ]      R in SO(3), v and p in R^3, both WORLD frame
        [ 0  1  0 ]
        [ 0  0  1 ]

Pure numpy. No ROS.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

# WORLD IS NED (z DOWN), BODY IS FRD. The board's ATTITUDE is aerospace
# Z-Y-X Euler in NED, its gyro and (host-mapped) accel are FRD, flow's +y is
# starboard. This was z-up until 2026-09-15 while the rotation fed in was NED:
# replayed through 50 s of real board data at rest, that ran to 583 m; NED,
# 0.036 m. At rest the accelerometer reads (0, 0, -g) level.
from arati_localization.frames import ned_z_from_altitude  # noqa: E402
from arati_localization.heading_anchor import _wrap180  # noqa: E402


def _dup(v):
    """A copy where the value is mutable (state, arrays, dicts), else itself."""
    return v.copy() if hasattr(v, 'copy') else v


GRAVITY = np.array([0.0, 0.0, 9.80665])

# Below this rotation angle the closed-form exponential divides by ~0, so the
# series expansion is used instead. Not a tuning knob -- a numerical boundary.
_SMALL_ANGLE = 1e-8


def skew(v) -> np.ndarray:
    x, y, z = (float(c) for c in v)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def so3_exp(phi) -> np.ndarray:
    """Rodrigues. Falls back to the series for a tiny angle rather than dividing."""
    phi = np.asarray(phi, dtype=float).reshape(3)
    theta = float(np.linalg.norm(phi))
    K = skew(phi)
    if theta < _SMALL_ANGLE:
        return np.eye(3) + K + 0.5 * (K @ K)
    return (np.eye(3) + (math.sin(theta) / theta) * K
            + ((1.0 - math.cos(theta)) / (theta * theta)) * (K @ K))


def so3_log(R) -> np.ndarray:
    """Inverse of `so3_exp`, clamped so a slightly non-orthonormal R cannot NaN."""
    R = np.asarray(R, dtype=float)
    c = (np.trace(R) - 1.0) / 2.0
    c = max(-1.0, min(1.0, c))           # numerical drift must not become NaN
    theta = math.acos(c)
    if theta < _SMALL_ANGLE:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0],
                         R[1, 0] - R[0, 1]]) * 0.5
    if math.pi - theta < 1e-3:
        # Near a half turn sin(theta) -> 0 and the skew part carries no axis,
        # so the general formula returns ~0 for diag(1,-1,-1). Read the axis
        # from the symmetric part, sym(R) = cos I + (1 - cos) a a^T, using its
        # largest diagonal for conditioning, and take the sign from the skew
        # part where it still has one.
        B = ((R + R.T) / 2.0 - c * np.eye(3)) / (1.0 - c)     # = a a^T exactly
        k = int(np.argmax(np.diag(B)))
        axis = B[:, k] / math.sqrt(max(B[k, k], 1e-12))
        axis = axis / np.linalg.norm(axis)
        skew = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        if float(axis @ skew) < 0.0:
            axis = -axis
        return theta * axis
    return (theta / (2.0 * math.sin(theta))) * np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


@dataclass
class State:
    """X in SE_2(3) plus IMU biases. `v` and `p` are WORLD frame -- see above."""
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    p: np.ndarray = field(default_factory=lambda: np.zeros(3))
    bg: np.ndarray = field(default_factory=lambda: np.zeros(3))   # gyro bias
    ba: np.ndarray = field(default_factory=lambda: np.zeros(3))   # accel bias

    def yaw_deg(self) -> float:
        return math.degrees(math.atan2(self.R[1, 0], self.R[0, 0]))

    def copy(self) -> 'State':
        return State(self.R.copy(), self.v.copy(), self.p.copy(),
                     self.bg.copy(), self.ba.copy())


# Chi-square 99th percentile by degrees of freedom. Only the dimensions this
# filter actually uses are listed, so a new measurement of an unlisted width
# raises a KeyError instead of silently picking a wrong threshold.
# Before the first pool fix the hull may be anywhere in any pool: far wider than one.
UNPLACED_SIGMA_M = 1000.0
CHI2_99 = {1: 6.635, 2: 9.210, 3: 11.345}

# Flow's scale error, 1 sigma, as a fraction of distance flown: the worst of
# three taped 30 cm slides read 3.6 % long (measured-bars 13). The same
# measurement is `FLOW_SCALE_SIGMA_FRAC` in arati_vision's flow constants,
# which this package does not import (it pulls in cv2), so
# test_one_scale_error compares the two. Here, not in the node, because the
# planner reads it too: how far `go_to` can drive before its sigma passes the
# tolerance (measured-bars 99).
FLOW_SCALE_SIGMA = 0.036

# The gate's own failure mode, and it is worse than no gate.
# A filter that has become CONFIDENTLY WRONG rejects every measurement that
# disagrees with it -- and the more wrong it is, the larger the innovation and
# the more certain the rejection. It locks itself out of the one channel that
# could correct it and goes on publishing a tight covariance around a false
# position, for ever, with no error anywhere.
#
# So persistent disagreement is evidence about the FILTER, not the sensor. On
# a run of consecutive rejections FROM ONE KIND OF MEASUREMENT (see
# `reject_streak`) the estimate stops being trusted: the gate
# is bypassed once and the covariance inflated, which lets the measurement
# back in and widens the gate for what follows. Five is roughly a second of
# our slowest channel -- long enough that noise does not trip it, short enough
# that a lockout does not survive a manoeuvre.
REJECT_STREAK_LIMIT = 5

REJECT_INFLATION = 4.0


class RIEKF:
    """Right-invariant EKF. Predict on IMU, update on what the vehicle can see.

    Covariance ordering, stated once because every Jacobian depends on it:

        [ theta (3) | v (3) | p (3) | bg (3) | ba (3) ]  -> 15 states
    """

    DIM = 15

    def __init__(self, *, state: Optional[State] = None,
                 sigma_gyro: float = 0.01, sigma_accel: float = 0.1,
                 sigma_gyro_bias: float = 1e-4, sigma_accel_bias: float = 1e-3,
                 P0_attitude: float = 0.3, P0_velocity: float = 0.5,
                 P0_position: float = 1.0, P0_bias: float = 0.01,
                 P0_accel_bias: Optional[float] = None,
                 vel_sigma_gate: float = 1.0,
                 odometry_scale_sigma: float = 0.0):
        self.X = state.copy() if state is not None else State()
        pa = P0_bias if P0_accel_bias is None else float(P0_accel_bias)
        self.P = np.diag(np.concatenate([
            np.full(3, P0_attitude ** 2), np.full(3, P0_velocity ** 2),
            np.full(3, P0_position ** 2), np.full(3, P0_bias ** 2),
            np.full(3, pa ** 2)]))
        self.Q = np.diag(np.concatenate([
            np.full(3, sigma_gyro ** 2), np.full(3, sigma_accel ** 2),
            np.zeros(3),
            np.full(3, sigma_gyro_bias ** 2), np.full(3, sigma_accel_bias ** 2)]))
        # Published, because a filter that silently discards half its
        # measurements looks identical to one that is merely drifting.
        self.accepted = 0
        self.rejected = 0
        # One streak per measurement kind, keyed by `_apply(kind=)`. This
        # was a single counter that ANY accepted update reset -- and the
        # board's attitude is accepted 50 times a second, so a filter
        # confidently wrong in POSITION rejected every fix for ever: the
        # streak never got past 1 before an attitude update zeroed it. The
        # lockout break below is evidence about the filter FROM ONE CHANNEL
        # persistently disagreeing; another channel agreeing about a
        # different part of the state says nothing about it.
        self.reject_streak: dict = {}
        self.lockout_breaks = 0
        # The raw gyro of the latest `predict`, kept so a measurement taken by
        # a sensor AWAY from the IMU can remove `omega x r` (see
        # `update_body_velocity_xy`). Raw, not bias-corrected: the bias is
        # subtracted at use, with the estimate current at that moment.
        self._gyro = np.zeros(3)
        # The observability gate -- see `_velocity_is_observed` (B-56).
        self.vel_sigma_gate = float(vel_sigma_gate)
        self.gated = 0
        # A velocity sensor's SCALE error is systematic: position error from
        # it grows with distance flown, not with the square root of time as
        # the white per-sample sigma integrates. Without this the filter,
        # after one fix, believed itself to 0.15 m across 15 m of 5 %-scale
        # flow and refused the next correct fix (measured-bars 99). So the
        # horizontal position sigma is held at no less than
        # sqrt(sigma_at_last_fix^2 + (k * distance_since)^2). 0 = off.
        self.odometry_scale_sigma = float(odometry_scale_sigma)
        self._odo_ref_var = float(P0_position) ** 2
        self._odo_dist = 0.0
        # Reference state belongs to the replayed estimate. Keeping it only
        # in callback closures makes a replay use information from its future.
        self._anchored = False
        self._placed = False          # a pool position has been taken: x, y are the pool's
        self._yaw_offset_deg = 0.0
        self._floor_ref = {}

    # ── replay ───────────────────────────────────────────────────────────────
    # Every attribute a predict or an update can change, named in one place
    # (issue #31). The retrodictor's snapshot was a hand-kept tuple, and `gated`
    # -- added later -- was not in it, so a replay that re-ran a gated update
    # counted it twice. Everything else on the filter is CONFIGURATION (`Q`,
    # `vel_sigma_gate`); a test walks `vars()` and fails on an attribute that is
    # in neither list, so the next counter cannot be missed the same way.
    REPLAY_STATE = ('X', 'P', 'accepted', 'rejected', 'reject_streak',
                    'lockout_breaks', 'gated', '_gyro', '_odo_ref_var',
                    '_odo_dist', '_anchored', '_placed', '_yaw_offset_deg', '_floor_ref')
    CONFIGURATION = ('Q', 'vel_sigma_gate', 'odometry_scale_sigma')

    def replay_state(self) -> dict:
        """A copy of everything a replay must restore."""
        return {k: _dup(getattr(self, k)) for k in self.REPLAY_STATE}

    def set_replay_state(self, s: dict) -> None:
        # COPIES again: one snapshot is restored on every replay across it, and
        # handing back the live dict or array would let the replay write into it.
        for k, v in s.items():
            setattr(self, k, _dup(v))

    # ── propagation ──────────────────────────────────────────────────────────
    def predict(self, gyro, accel, dt: float) -> None:
        """One IMU step. `gyro` rad/s and `accel` m/s^2, both BODY frame.

        `accel` is specific force as an accelerometer reports it, so gravity is
        added after rotating into the world. Getting that backwards produces a
        filter that falls upward, which is obvious in a plot and invisible in a
        number.
        """
        dt = float(dt)
        if not (math.isfinite(dt) and dt > 0.0):
            return
        gyro = np.asarray(gyro, dtype=float).reshape(3)
        accel_in = np.asarray(accel, dtype=float).reshape(3)
        # An invalid inertial sample is refused before anything moves: one NaN
        # propagated here would make every later estimate NaN.
        if not (np.all(np.isfinite(gyro)) and np.all(np.isfinite(accel_in))):
            self.imu_refused = getattr(self, 'imu_refused', 0) + 1
            return
        self._gyro = gyro.copy()
        w = self._gyro - self.X.bg
        a = accel_in - self.X.ba

        R = self.X.R
        # The PRE-STEP v and p, for A and for the noise map alike (issue
        # #26). They were read after the state advanced, mixing two instants in
        # one first-order step.
        v0, p0 = self.X.v.copy(), self.X.p.copy()
        a_world = R @ a + GRAVITY
        self.X.p = self.X.p + self.X.v * dt + 0.5 * a_world * dt * dt
        self.X.v = self.X.v + a_world * dt
        self.X.R = R @ so3_exp(w * dt)

        # Right-invariant error dynamics. A is state-INDEPENDENT in theta,
        # which is the whole reason for this filter: the transition does not
        # care how wrong the current attitude estimate is.
        A = np.zeros((self.DIM, self.DIM))
        A[3:6, 0:3] = skew(GRAVITY)
        A[6:9, 3:6] = np.eye(3)
        A[0:3, 9:12] = -R
        A[3:6, 9:12] = -skew(v0) @ R
        A[3:6, 12:15] = -R
        A[6:9, 9:12] = -skew(p0) @ R

        Phi = np.eye(self.DIM) + A * dt
        Qd = self._adapt_noise(R, v0, p0) * dt
        self.P = Phi @ self.P @ Phi.T + Qd
        self.P = 0.5 * (self.P + self.P.T)      # keep it symmetric
        if self.odometry_scale_sigma > 0.0:
            self._odo_dist += math.hypot(v0[0], v0[1]) * dt
            self._hold_position_floor()

    def _hold_position_floor(self) -> None:
        """Widen horizontal position to the scale-error floor, if under it.

        A congruence on the two position states only (as the lockout break
        does), so P stays positive semidefinite and nothing else moves.
        """
        floor = self._odo_ref_var + (self.odometry_scale_sigma * self._odo_dist) ** 2
        d = np.ones(self.DIM)
        for i in (6, 7):
            if 0.0 < self.P[i, i] < floor:
                d[i] = math.sqrt(floor / self.P[i, i])
        if d[6] != 1.0 or d[7] != 1.0:
            self.P = self.P * np.outer(d, d)

    def coast(self, dt: float) -> None:
        """Advance `dt` with NO inertial data: constant velocity, the process
        noise of the time that passed.

        For an IMU gap (issue #37). Skipping the step froze position for the
        whole gap -- flow corrects velocity, not position -- and grew no
        covariance for time nobody measured. This is `predict` with zero body
        rate and zero world acceleration: position advances by v*dt, and P
        grows by the same noise model a real step of that length would add.
        """
        R = self.X.R
        self.predict(self.X.bg.copy(), self.X.ba - R.T @ GRAVITY, dt)

    def _adapt_noise(self, R, v, p) -> np.ndarray:
        """IMU noise is BODY frame; the right-invariant error is not.

        Through the adjoint, not a rotation of two blocks (issue #26).
        Body-frame noise w enters the right-invariant error as Ad_X w
        (Barrau & Bonnabel 2017; Hartley et al. 2020):

            Ad_X = [[R,        0, 0],
                    [skew(v)R, R, 0],
                    [skew(p)R, 0, R]]      biases: identity

        Rotating only the diagonal dropped every theta-v and theta-p cross term
        -- the same `skew(p) R` coupling `A` already carries for the gyro bias.
        Traces still matched a Monte Carlo of the true error (the
        gravity-coupled growth dominates them), but the CORRELATIONS did not:
        mean NEES 956 against an expected 9 with the gyro path isolated, a
        filter certain of combinations of states it had no business being
        certain of -- `-skew(p)`, the B-56 amplifier, among them.
        """
        Ad = np.eye(self.DIM)
        Ad[0:3, 0:3] = R
        Ad[3:6, 0:3] = skew(v) @ R
        Ad[3:6, 3:6] = R
        Ad[6:9, 0:3] = skew(p) @ R
        Ad[6:9, 6:9] = R
        return Ad @ self.Q @ Ad.T

    # ── updates ──────────────────────────────────────────────────────────────
    def update_body_velocity(self, v_body, sigma: float = 0.05, *,
                             kind: str = 'velocity') -> bool:
        """The flow DVL: velocity measured in the BODY frame.

        No attitude term. Under this filter's error (`_inject`: R <- dR R,
        v <- dR v + dv) the prediction R^T v is (dR R)^T (dR v + dv) =
        R^T v + R^T dR^T dv: the attitude error cancels exactly. An
        `R^T [v]x` block used to sit here and made every flow innovation
        steer attitude in proportion to speed. `test_inekf_jacobians.py`
        checks each H against a finite difference through `_inject`.
        """
        z = np.asarray(v_body, dtype=float).reshape(3)
        H = np.zeros((3, self.DIM))
        H[:, 3:6] = self.X.R.T
        y = z - self.X.R.T @ self.X.v
        return self._apply(H, y, np.eye(3) * (sigma ** 2), kind=kind)

    def body_velocity_now(self, vx: float, vy: float, accel,
                          age_s: float) -> Tuple[np.ndarray, np.ndarray]:
        """Carry a body-frame velocity measured `age_s` ago to NOW.

        d(R^T v)/dt = a + R^T g - omega x (R^T v): a hull holding a constant
        WORLD velocity on a current while it yaws has a body velocity that
        ROTATES at -omega with no acceleration at all (issue #31). With the
        rate and the specific force held over the age -- the same zero-order
        hold the IMU step itself uses -- the solution is exact:

            v_now = exp(-omega age) v_then + (a + R^T g) age

        rotating the MEASUREMENT itself, so it does not lean on the filter's
        own velocity estimate. Its vertical component, which flow does not
        see, is taken from the state. Returns `(v_now, correction)`.
        """
        age = max(0.0, float(age_s))
        v_b = self.X.R.T @ self.X.v
        then = np.array([float(vx), float(vy), float(v_b[2])])
        if age == 0.0:
            return then, np.zeros(3)
        a = np.asarray(accel, dtype=float).reshape(3) - self.X.ba
        now = (so3_exp(-self.last_rate() * age) @ then
               + (a + self.X.R.T @ GRAVITY) * age)
        return now, now - then

    def last_rate(self) -> np.ndarray:
        """Body rate at the latest `predict`, bias-corrected, rad/s FRD.

        The same omega `predict` integrated, so a lever-arm correction and the
        attitude propagation can never disagree about how fast the hull turns.
        """
        return self._gyro - self.X.bg

    def update_body_velocity_xy(self, vx: float, vy: float,
                                var_x: float, var_y: float, *,
                                lever_arm=None) -> bool:
        """Downward optical flow: body x and y ONLY.

        A bottom-looking camera cannot measure vertical velocity, and the
        flow node says so -- it marks `twist.covariance[14]` as -1.0, the ROS
        convention for an unobserved component. Passing its `linear.z` (which
        is 0.0, because nothing set it) into the 3-D update states that the
        vehicle is not moving vertically, at full confidence, and that fights
        the depth channel on every dive.

        The variances are the flow node's OWN, derived per sample from the
        standard error of the mean over its RANSAC inliers -- a textured floor
        and a bare one do not deserve the same weight, and a constant sigma
        here would throw that away.

        The camera is not at the IMU (issue #27). The state is the IMU's
        velocity; the flow node measures the CAMERA's, and rigid-body
        kinematics says exactly

            v_cam = R^T v + omega x r        r = IMU -> camera, body FRD

        Without the second term a turn in place is fused as translation: at
        0.5 rad/s of yaw with the lens 0.25 m forward, 0.1256 m/s sideways was
        measured on this filter (`test_camera_lever_arm.py`), at the flow
        node's millimetre-per-second sigma. `lever_arm=None` means NOT
        MEASURED and reproduces the old behaviour exactly -- it is not a zero
        standing in for a number, it is the absence of one, and the caller
        reports it as DEGRADED. An explicit `(0, 0, 0)` means measured as zero.

        The term enters the PREDICTION only; H is unchanged. It also depends on
        the gyro bias (omega = gyro - bg), and that column is omitted: it is
        second order at the bias magnitudes this board shows, and getting its
        sign right needs `_inject`'s bias-error convention settled first.
        """
        H = np.zeros((2, self.DIM))
        R_T = self.X.R.T
        H[:, 3:6] = R_T[:2, :]              # no attitude term, see update_body_velocity
        expected = R_T @ self.X.v
        if lever_arm is not None:
            expected = expected + np.cross(self.last_rate(),
                                           np.asarray(lever_arm, dtype=float))
        y = np.array([vx, vy]) - expected[:2]
        return self._apply(H, y, np.diag([var_x, var_y]), kind='velocity_xy')

    def update_zero_velocity(self, sigma: float = 0.02) -> bool:
        """ZUPT: the vehicle is stationary, so body velocity is exactly zero.

        Cheap and strong. With no aiding, velocity error integrates into
        position without bound; a stationary interval turns that into a direct
        observation of the accumulated error, and the standard result is that
        it keeps INS error growth linear instead of quadratic.

        This is worth having precisely when flow is NOT available -- flow
        already measures zero when the hull is still. The caller owns the
        stationarity test, because getting that wrong is how a ZUPT ruins a
        filter: declaring "still" during a slow constant-velocity transit
        removes real motion.
        """
        return self.update_body_velocity((0.0, 0.0, 0.0), sigma=sigma,
                                         kind='zupt')

    # ── the observability gate (B-56) ───────────────────────────────────────
    def _velocity_is_observed(self) -> bool:
        """Is velocity being measured, or is it free to wander?

        Why every world-frame update asks this. `update_depth`,
        `update_yaw` and `update_position` all carry an attitude block --
        `-skew(p)` for the position-like ones -- because in a right-invariant
        filter a correction acts on the whole state. While velocity is measured
        that coupling is small and correct. While it is NOT, it becomes an
        amplifier: the update injects attitude error, the attitude correction
        rotates the velocity nothing is observing, position runs further from
        the origin, and `-skew(p)` grows with it.

        Measured on `tools/bench/control_bench` against a Fossen plant with known
        truth, 30 s, 1 m launch error, no velocity aiding:

            fix sigma 0.50 m -> 183 m error
            fix sigma 0.01 m -> 564 m error

        **A measurement trusted MORE producing an estimate that is WORSE** is
        the signature of an invalid observation model, and it is why this gate
        exists rather than a tuning change. With the gate, the same case is
        0.109 m.

        The threshold sits in a narrow band and that is deliberate, not
        sloppy. A cold filter's horizontal sigma_vel is `sqrt(2) * P0_velocity` =
        0.707, so the gate must exceed that or it fires on construction and
        refuses everything. And it must be under about 1.2, because the damage
        lands within a fraction of a second: a gate at 1.5 already lets through
        enough to reach 377 m. The usable band is roughly 0.71 .. 1.2 and 1.0
        sits in it. `test_the_gate_clears_a_cold_filter` fails if P0_velocity is
        ever raised past it, rather than leaving that as a comment nobody reads.

        A time-since-last-velocity gate was tried and is worse. It has no
        cold-start conflict, which is appealing, but even a 0.2 s timeout lets
        through enough to reach 27 m against this gate's 4.9 m -- the damage is
        faster than any timeout can be.
        """
        # HORIZONTAL ONLY (issue #28). The gate summed all three axes, but
        # flow observes x and y and only DEPTH observes z -- and depth is
        # refused while the gate is shut. So once it closed, vertical variance
        # grew with nothing to shrink it, flow's return could not bring the
        # sum back under the bar, and depth and heading were refused for the
        # rest of the run. B-56 is an attitude correction rotating an
        # unobserved HORIZONTAL velocity, so horizontal is what is gated.
        # Bench numbers unchanged: no-flow 4.935 m, fixes 0.199 / 0.003 m,
        # healthy 0.1015 m.
        #
        # Applying depth uncoupled while shut -- `update_position`'s rule --
        # Was tried and diverges: 1.4e14 m on the same no-flow bench run, with
        # either gate. The attitude coupling it drops from H survives in P, and
        # with nothing observing horizontal velocity that is enough. Depth
        # stays refused while this is shut; the fix is that the gate can open.
        return math.sqrt(self.P[3, 3] + self.P[4, 4]) < self.vel_sigma_gate

    def update_depth(self, depth_m: float, sigma: float = 0.02) -> bool:
        """Bar30 depth, NEGATIVE below the surface as everywhere in this stack.

        World z is DOWN (NED), so the state holds +depth: z = -depth_m.

        An IMPERFECT measurement for a right-invariant filter -- world-frame,
        so the log-linear property is approximate here. Accepted, and named, as
        Potokar does for the same singleton.
        """
        # REFUSED while velocity is unobserved (B-56): a depth update then
        # injects attitude error and buys nothing horizontal.
        if not self._velocity_is_observed():
            self.gated += 1
            return False
        H = np.zeros((1, self.DIM))
        H[0, 8] = 1.0
        # p <- dR p + dp, so an attitude error moves predicted depth by
        # (dtheta x p)_z: rows of -[p]x. Zero at the origin, a real coupling
        # once the hull is metres away from it.
        H[0, 0:3] = -skew(self.X.p)[2]
        y = np.array([ned_z_from_altitude(depth_m) - self.X.p[2]])
        return self._apply(H, y, np.array([[sigma ** 2]]), kind='depth')

    def update_yaw(self, yaw_deg: float, sigma_deg: float = 2.0) -> bool:
        """The landmark heading anchor: an absolute world yaw.

        Also imperfect, and worth more than it looks: it is the only source
        here that can remove a heading error the vehicle cannot feel.
        """
        # Refused while velocity is unobserved, for the same reason as
        # depth: it is an attitude correction, and an attitude correction
        # rotates the velocity nothing is watching.
        if not self._velocity_is_observed():
            self.gated += 1
            return False
        err = math.radians(_wrap180(float(yaw_deg) - self.X.yaw_deg()))
        H = np.zeros((1, self.DIM))
        # d(yaw)/d(dtheta) for R <- dR R. [0, 0, 1] only when the hull is
        # level; roll and pitch mix the axes otherwise.
        R = self.X.R
        c0 = R[:, 0]
        dc = -skew(c0)                      # d(dtheta x c0)/d(dtheta)
        den = R[0, 0] ** 2 + R[1, 0] ** 2
        if den > 1e-9:
            H[0, 0:3] = (R[0, 0] * dc[1] - R[1, 0] * dc[0]) / den
        else:
            H[0, 2] = 1.0
        return self._apply(H, np.array([err]),
                           np.array([[math.radians(sigma_deg) ** 2]]),
                           kind='yaw')

    def update_position(self, xy, sigma: float = 0.5, *, places: bool = False) -> bool:
        """A pool fix from prop resection: world x and y.

        `places`: this fix says where the filter's own zero is in the pool, which
        nothing else can, so there is no estimate for the gate to hold it against
        (BUGS B-181). The position so far counts for nothing, whatever its sigma.

        Imperfect, like depth. This is the measurement that bounds the
        dead-reckoning drift, and it exists because the course is a landmark
        field -- see `resection`.
        """
        z = np.asarray(xy, dtype=float).reshape(2)
        if places:
            self.P[6, 6] += UNPLACED_SIGMA_M ** 2
            self.P[7, 7] += UNPLACED_SIGMA_M ** 2
        H = np.zeros((2, self.DIM))
        H[0, 6] = 1.0
        H[1, 7] = 1.0
        # NOT refused when velocity is unobserved -- APPLIED WITHOUT THE
        # COUPLING. A landmark fix is the one measurement that can still pin
        # position out there, and dropping its attitude block lets it do most
        # of that job. Measured on the bench: refusing it outright gives 2.46 m,
        # applying it uncoupled gives 0.109 m.
        #
        # It does not make the update attitude-free, and an earlier comment
        # here wrongly said it did. The cross-covariance P[0:3,6:9] still
        # couples position to attitude, so the correction reaches attitude
        # through P even with H's block zeroed -- measured at 0.18 rad in a
        # deliberately extreme case. What zeroing H removes is the part that
        # scales with |p|, which is the part that runs away. The justification
        # is the measured outcome, not a structural guarantee.
        if self._velocity_is_observed():
            H[:, 0:3] = -skew(self.X.p)[:2]   # same coupling as update_depth
        ok = self._apply(H, z - self.X.p[:2], np.eye(2) * (sigma ** 2),
                         kind='position')
        if ok:
            # The scale-error floor restarts from what this fix left.
            self._odo_ref_var = float(max(self.P[6, 6], self.P[7, 7]))
            self._odo_dist = 0.0
            self._placed = self._placed or places
        return ok

    def update_attitude(self, R_meas, sigma_deg: float = 1.0) -> bool:
        """Consume the BNO's own fused attitude instead of propagating to it.

        Offered because the BNO fuses in hardware and does it well (drift under
        0.01 deg/min at rest). Which path is better is a question for logged
        data; this module refuses to decide it by assertion.
        """
        R_meas = np.asarray(R_meas, dtype=float).reshape(3, 3)
        err = so3_log(R_meas @ self.X.R.T)
        H = np.zeros((3, self.DIM))
        H[:, 0:3] = np.eye(3)
        return self._apply(H, err, np.eye(3) * (math.radians(sigma_deg) ** 2),
                           kind='attitude')

    # ── re-expressing the world frame ────────────────────────────────────────
    def rotate_world_yaw(self, delta_deg: float, *,
                         preserve_position: bool = False) -> None:
        """Re-express the whole estimate in a world frame yawed by `delta_deg`.

        Not a measurement, and it must not be one. The heading anchor does
        not tell the filter something uncertain about the hull -- it tells it
        that the AXES everything has been written in were boot-relative, and by
        exactly how much. Feeding that through `update_yaw` puts a frame change
        through the chi-square gate, where any offset over a few degrees is
        rejected against the board's 0.5 deg attitude, and even an accepted
        one is dragged back by the next 50 Hz attitude update.

        So the state is rotated, deterministically: X <- G X with
        G = (Rz(delta), 0, 0). R, v and p are world-frame and all turn; the
        biases are BODY-frame and do not. The right-invariant error
        eta = X_hat X^-1 becomes G eta G^-1, i.e. Ad_G, which for a pure
        rotation is Rz on each of the theta, v and p blocks -- the covariance
        turns with the state rather than keeping the old frame's axes.

        Position turns about the WORLD ORIGIN, which is wherever the filter
        started: the path flown so far is re-expressed in the new axes, not
        moved. The origin is still not the pool's until a fix arrives.

        After the first anchor, the axes already ARE the pool's. A new yaw
        correction then changes attitude and velocity direction, not the
        hull's pool position. For that case `preserve_position` maps the
        right-invariant error by theta'=G theta, v'=G v and
        dp'=dp + skew(p)(G-I)theta. This retains the corresponding cross
        covariance instead of pretending the position error also rotated.
        """
        a = math.radians(float(delta_deg))
        c, s = math.cos(a), math.sin(a)
        G = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        self.X.R = G @ self.X.R
        self.X.v = G @ self.X.v
        if not preserve_position:
            self.X.p = G @ self.X.p
        T = np.eye(self.DIM)
        T[0:3, 0:3] = G
        T[3:6, 3:6] = G
        if preserve_position:
            T[6:9, 0:3] = skew(self.X.p) @ (G - np.eye(3))
        else:
            T[6:9, 6:9] = G
        self.P = T @ self.P @ T.T
        self.P = 0.5 * (self.P + self.P.T)

    # ── the correction itself ────────────────────────────────────────────────
    def _apply(self, H, y, R_noise, *, kind: str) -> bool:
        """One correction. Returns False if the measurement was REJECTED.

        The gate is not optional for a vision-fed filter. Every measurement
        here except depth comes from a detector, and a detector's failure mode
        is not noise -- it is a confident answer about the wrong object. One
        mirrored PnP branch or one mislabelled prop is a metre-scale
        innovation, and an ungated filter takes it at full gain.

        NIS (normalised innovation squared) is `y' S^-1 y`, chi-square
        distributed with `dim(y)` degrees of freedom when the filter is
        consistent. Rejecting above the 99th percentile is the standard
        ellipsoidal validation gate.

        And the caveat, because it is easy to fool yourself with this:
        gating TRUNCATES the innovation distribution, so post-gate NIS
        statistics are contracted by a factor gamma(tau, m) < 1 that depends
        only on the threshold and the dimension. A gated filter therefore
        looks OVERCONFIDENT when you measure its consistency after the gate,
        and an adaptive scheme that reacts to that will tighten the gate and
        shrink the noise until it believes nothing. So: never tune R from
        post-gate innovations. The gate is a guard, not a statistic.
        """
        y = np.asarray(y, dtype=float).reshape(-1)
        S = H @ self.P @ H.T + R_noise
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            # Counted like any other refusal, so a discarded measurement stays visible.
            self.rejected += 1
            return False
        nis = float(y @ S_inv @ y)
        if not math.isfinite(nis):
            self.rejected += 1
            return False
        if nis > CHI2_99[len(y)]:
            streak = self.reject_streak.get(kind, 0) + 1
            self.reject_streak[kind] = streak
            if streak < REJECT_STREAK_LIMIT:
                self.rejected += 1
                return False
            # Believe the world instead of the estimate. Inflate FIRST, then
            # recompute the gain from the widened covariance -- accepting on
            # the old tight P would apply a small correction to a large error
            # and leave the filter just as stuck next time.
            self.lockout_breaks += 1
            self.reject_streak[kind] = 0
            # Only the states this measurement observes (issue #29). All of
            # P x4 also quadrupled the bias variances -- undoing minutes of
            # bias learning -- and the velocity block, which could push it
            # over the observability gate and shut depth and heading out.
            # A congruence D P D with D = sqrt(k) on the observed states and 1
            # elsewhere scales that block by k, its cross terms by sqrt(k),
            # leaves everything else alone, and stays positive semidefinite.
            seen = np.any(H != 0.0, axis=0)
            d = np.where(seen, math.sqrt(REJECT_INFLATION), 1.0)
            self.P = self.P * np.outer(d, d)
            # H D = sqrt(k) H, because D scales exactly the columns H reads, so
            # the new S is k H P H^T + R: invertible whenever the first was.
            S = H @ self.P @ H.T + R_noise
            S_inv = np.linalg.inv(S)
        self.reject_streak[kind] = 0
        K = self.P @ H.T @ S_inv
        dx = K @ y
        self._inject(dx)
        I_KH = np.eye(self.DIM) - K @ H
        # Joseph form, for numerical robustness under a suboptimal gain.
        # Honestly labelled: swapping this for the short form `I_KH @ P`
        # does NOT fail any test here, so this is standard practice rather
        # than a measured guard in this codebase. The difference shows up as
        # loss of positive-definiteness over long runs with mismatched noise,
        # which these tests do not reproduce -- do not read the comment as
        # evidence the short form was tried and found wanting.
        self.P = I_KH @ self.P @ I_KH.T + K @ R_noise @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.accepted += 1
        return True

    def _inject(self, dx) -> None:
        """Apply the error state to the group, on the LEFT.

        Right-invariant error is `eta = X_hat X^-1`, so the correction
        multiplies from the left. Injecting on the right is the single easiest
        way to write a filter that runs, converges slowly and is wrong in a way
        no test of its outputs will show.
        """
        dtheta, dv, dp = dx[0:3], dx[3:6], dx[6:9]
        dR = so3_exp(dtheta)
        self.X.R = dR @ self.X.R
        self.X.v = dR @ self.X.v + dv
        self.X.p = dR @ self.X.p + dp
        self.X.bg = self.X.bg + dx[9:12]
        self.X.ba = self.X.ba + dx[12:15]
