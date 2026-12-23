"""flow_math -- pure functions for downward-camera optical-flow distance.

No ROS here -- the metric and geometry, unit-testable in isolation
(flow_node wires them to LK flow and topics):

    height_m   = pool_depth_m + depth_m       # depth_m < 0 below the surface
    velocity   = flow_velocity(...)           # de-rotated, gated, metric
    d         += projection of the body velocity onto a latched heading

One axis only: the distance is the gated velocity along the heading latched at
calc_distance('start'). Not 2D dead reckoning -- that is the localisation EKF.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Optional, Sequence, Tuple

import numpy as np

# The flat-port model, `RefractiveRectifier`, lives in `optics`, the one place
# the water's refractive index lives; import it from there.


def height_above_floor(pool_depth_m: float, depth_m: float,
                       lens_below_baro_m: Optional[float] = None
                       ) -> Optional[float]:
    """Metric LENS height above the pool floor, or None if non-physical.

    `depth_m` is NEGATIVE below the surface (this stack's AHRS2 convention), so
    height = pool_depth + depth_m (= pool_depth - |depth|). At 0.5 m deep in a
    4 m pool: 4 + (-0.5) = 3.5 m. Returns None when the result is <= 0 (bad
    depth / bad pool_depth) so the caller holds the last good height instead of
    scaling by a garbage number.

    That is the barometer's height, not the lens's (issue #27). The docstring
    said "camera height" for years while the arithmetic had no camera in it.
    Flow scale is `h / (f * dt)`, so any vertical gap between the Bar30 port and
    the lens is a fixed SCALE error on every velocity and every distance: a lens
    10 cm below the port at 0.7 m reads 14 % long. `lens_below_baro_m` is that
    gap, body FRD (positive = lens LOWER, i.e. nearer the floor), from
    `frames.Offsets.baro_to_downward_cam_z()`. None = NOT MEASURED, and the
    baro height is returned unchanged -- the old behaviour, which the manager's
    `sensor_offsets` health line reports as DEGRADED. It is not a zero.

    Level-hull approximation: the gap is taken along world vertical. At the
    few degrees of pitch this hull holds, cos(tilt) is within 0.5 % of 1.
    """
    h = float(pool_depth_m) + float(depth_m)
    if lens_below_baro_m is not None:
        h -= float(lens_below_baro_m)
    return h if h > 1e-3 else None


def floor_depth_at(points: Sequence[Sequence[float]], x: float, y: float
                   ) -> Optional[Tuple[float, float, float]]:
    """Floor depth under (x, y) from surveyed floor points, or None.

    `points` are (x_m, y_m, floor_depth_m) in the course's pool frame, depth
    POSITIVE (the floor is 1.28 m down). Returns (depth, fit_sigma_m,
    gradient_m_per_m).

    Why: a venue floor slopes (one pool runs 1.28 m at the wall to 2 m by
    17.5 m), and flow's scale is the height above THAT floor. One typed depth
    is right at one end and up to 0.72 m wrong at the other, a 50 % scale error
    at 0.5 m depth (bead 15i). With the floor surveyed at a few points, the
    depth under the hull is known to the survey's precision plus the slope
    times the position error, which the caller adds.

    One point: a flat floor. Two, or points on one line: linear along that
    line. Three or more: a least-squares plane, whose residual RMS is the fit
    sigma. Too few points to measure a spread (one, two, or three on a
    plane) give NaN, never 0: three points fit any plane exactly. Never extrapolated past the
    surveyed depths: the answer is clamped to [min, max] of them, so a
    position off the surveyed area reads the nearest surveyed depth, not a
    floor the plane invents.
    """
    pts = np.asarray([p for p in points if len(p) == 3], dtype=float)
    if pts.size == 0 or not np.all(np.isfinite(pts)):
        return None
    lo, hi = float(pts[:, 2].min()), float(pts[:, 2].max())
    if len(pts) == 1:
        return float(pts[0, 2]), math.nan, 0.0
    xy = pts[:, :2] - pts[:, :2].mean(axis=0)
    _, s, vt = np.linalg.svd(xy, full_matrices=False)
    if len(pts) == 2 or s[-1] < 1e-6 * max(s[0], 1e-9):
        # On one line: fit depth along the line's direction only.
        u = vt[0]
        t = xy @ u
        if float(np.ptp(t)) < 1e-9:
            d = float(pts[:, 2].mean())
            return d, (float(pts[:, 2].std()) if len(pts) > 2 else math.nan), 0.0
        A = np.column_stack([t, np.ones_like(t)])
        (g, c), *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
        q = (np.array([x, y]) - pts[:, :2].mean(axis=0)) @ u
        res = pts[:, 2] - A @ np.array([g, c])
        dof = max(len(pts) - 2, 1)
        sig = float(math.sqrt(float(res @ res) / dof)) if len(pts) > 2 else math.nan
        return float(min(hi, max(lo, g * q + c))), sig, abs(float(g))
    A = np.column_stack([pts[:, 0], pts[:, 1], np.ones(len(pts))])
    (a, b, c), *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    res = pts[:, 2] - A @ np.array([a, b, c])
    sig = (float(math.sqrt(float(res @ res) / (len(pts) - 3)))
           if len(pts) > 3 else math.nan)
    return (float(min(hi, max(lo, a * x + b * y + c))), sig,
            float(math.hypot(a, b)))


def robust_flow(prev_pts: np.ndarray, next_pts: np.ndarray,
                status: np.ndarray, *, min_tracks: int = 6,
                inlier_sigma: float = 2.0) -> Optional[Tuple[float, float]]:
    """Reduce per-point LK displacements to ONE robust (dx, dy) in pixels.

    Rejects outlier tracks (surface glare, turbidity sparkles, mis-tracks) the
    way the tracker's min_hits guards spurious ids: take the component-wise
    MEDIAN, then keep only points within `inlier_sigma` MADs of it and average
    the inliers. Returns None when too few tracks survived (caller re-seeds /
    holds) -- degrades gracefully on a low-texture floor.

    prev_pts / next_pts: (N,1,2) or (N,2) float arrays. status: (N,) or (N,1)
    LK found-flag (1=tracked).
    """
    if prev_pts is None or next_pts is None or status is None:
        return None
    st = np.asarray(status).reshape(-1).astype(bool)
    p0 = np.asarray(prev_pts, dtype=np.float64).reshape(-1, 2)[st]
    p1 = np.asarray(next_pts, dtype=np.float64).reshape(-1, 2)[st]
    if p0.shape[0] < min_tracks:
        return None
    disp = p1 - p0                      # (M, 2) per-track pixel displacement
    med  = np.median(disp, axis=0)      # component-wise median (robust centre)
    # MAD-based inlier gate per component; keep tracks close on BOTH axes.
    mad  = np.median(np.abs(disp - med), axis=0)
    scale = np.where(mad > 1e-6, mad, 1.0)
    keep = np.all(np.abs(disp - med) <= inlier_sigma * scale, axis=1)
    inliers = disp[keep] if keep.any() else disp
    dx, dy = np.mean(inliers, axis=0)
    return float(dx), float(dy)


def interp_rate(buffer: Sequence[Tuple[float, float, float]],
                t: float) -> Optional[Tuple[float, float]]:
    """Interpolate (pitch_rate, roll_rate) to time `t` from a timestamped buffer.

    `buffer` is a time-ordered sequence of (stamp_s, pitch_rate, roll_rate).
    Rotation-comp is ~1:1 with the signal, so "latest sample" is wrong at 20-50
    Hz async -- linearly interpolate to the flow frame-pair midpoint instead.
    Returns None only on an empty buffer. Outside the buffer it CLAMPS to the
    nearest end sample: it makes no freshness promise. Staleness is judged by
    `integrate_rate`, which refuses an interval past MAX_RATE_HOLD_S.
    """
    if not buffer:
        return None
    if t <= buffer[0][0]:
        return buffer[0][1], buffer[0][2]
    if t >= buffer[-1][0]:
        return buffer[-1][1], buffer[-1][2]
    for i in range(1, len(buffer)):
        t1, p1, r1 = buffer[i]
        if t1 >= t:
            t0, p0, r0 = buffer[i - 1]
            span = t1 - t0
            a = 0.0 if span <= 1e-9 else (t - t0) / span
            return p0 + a * (p1 - p0), r0 + a * (r1 - r0)
    return buffer[-1][1], buffer[-1][2]


class PlanarMotion:
    """Translation at the principal point, image rotation, and scale change."""

    __slots__ = ('dx_px', 'dy_px', 'yaw_rate', 'scale_rate', 'n_inliers',
                 'n_points', 'residual_px', 'ok', 'reason')

    def __init__(self, ok=False, dx_px=0.0, dy_px=0.0, yaw_rate=0.0,
                 scale_rate=0.0, n_inliers=0, n_points=0, residual_px=0.0,
                 reason=''):
        self.ok, self.dx_px, self.dy_px = ok, dx_px, dy_px
        self.yaw_rate, self.scale_rate = yaw_rate, scale_rate
        self.n_inliers, self.n_points = n_inliers, n_points
        self.residual_px, self.reason = residual_px, reason


class Intrinsics:
    """fx, fy, cx, cy and distortion, at the resolution actually in use.

    Three things the flow path was getting wrong by assuming, and the
    vehicle's own runs are what exposed them. Three real 30 cm slides:

        lateral   30.13 cm   ratio 1.0044
        forward   31.09 cm   ratio 1.0363
        back      31.04 cm   ratio 1.0345

    Forward and back over-read by 3.5 % while lateral over-read by 0.4 %. A
    height error CANNOT do that -- height scales both axes identically -- so
    something axis-dependent was wrong, and there were three candidates, all
    of them real:

    1. One focal length for both axes. Pixels are not square here: fx 513.94,
       fy 516.93 at 640 px. The axis riding image-y reads 0.58 % high.
    2. The principal point assumed to be the frame centre. It is (308.7,
       186.5) at 640x360, not (320, 180) -- 11.4 px out in x. The rigid fit
       evaluates its translation AT that point, so under any rotation the
       error is a lever arm about the wrong pivot.
    3. No undistortion at all, with k2 = 0.098 and k3 = -0.207. Distortion
       scales displacement by a factor that depends on RADIUS, and a 640x360
       frame is 1.8x wider than tall -- so the horizontal axis samples a
       radial range the vertical one never reaches. That asymmetry is
       structural: it appears as a different scale per axis, which is exactly
       the shape of the error measured.

    Loaded from the same calibration JSON `camera_node` uses, and scaled to
    the working resolution, because a calibration taken at 1280x720 and
    applied at 640x360 without scaling is off by exactly 2x -- silently.
    """

    __slots__ = ('fx', 'fy', 'cx', 'cy', 'dist', 'width', 'height',
                 'applies_to')

    def __init__(self, fx, fy, cx, cy, dist=None, width=0, height=0):
        self.fx, self.fy = float(fx), float(fy)
        self.cx, self.cy = float(cx), float(cy)
        self.dist = None if dist is None else np.asarray(dist,
                                                         dtype=np.float64).reshape(-1)
        self.width, self.height = int(width), int(height)
        self.applies_to = ()      # camera profiles this file describes

    @classmethod
    def from_json(cls, path, width: int, height: int) -> "Intrinsics":
        import json
        with open(path) as fh:
            d = json.load(fh)
        k = d.get('camera_matrix') or d.get('K')
        k = np.asarray(k, dtype=np.float64).reshape(3, 3)
        cw = int(d.get('image_width') or width)
        ch = int(d.get('image_height') or height)
        # Scale to the resolution in use, separately per axis. Right for a
        # resize and wrong for a crop, so the caller refuses another aspect
        # ratio first (`flow_setup._aspect_problem`).
        sx, sy = width / float(cw), height / float(ch)
        dist = d.get('distortion_coefficients') or d.get('D')
        if dist is not None:
            dist = np.asarray(dist, dtype=np.float64).reshape(-1)
        out = cls(k[0, 0] * sx, k[1, 1] * sy, k[0, 2] * sx, k[1, 2] * sy,
                  dist, width, height)
        # Carry the binding through. It was DISCARDED before, which is why
        # nothing could catch a calibration wired to the wrong camera.
        out.applies_to = tuple(d.get('applies_to') or ())
        return out

    @property
    def K(self):
        return np.array([[self.fx, 0.0, self.cx],
                         [0.0, self.fy, self.cy],
                         [0.0, 0.0, 1.0]], dtype=np.float64)

    def undistort_points(self, pts):
        """Map distorted pixel coordinates to ideal pinhole ones.

        Returns points in the SAME pixel frame (P=K), so everything
        downstream -- the rigid fit, the principal point, the focal lengths --
        keeps working in pixels and only the lens is removed.
        """
        import cv2
        if self.dist is None or pts is None or len(pts) == 0:
            return pts
        p = np.asarray(pts, dtype=np.float32).reshape(-1, 1, 2)
        out = cv2.undistortPoints(p, self.K, self.dist, P=self.K)
        return out.reshape(np.asarray(pts).shape).astype(np.float32)

    def __repr__(self):
        d = 'none' if self.dist is None else np.array2string(
            self.dist, precision=4, separator=',')
        return (f'Intrinsics(fx={self.fx:.2f} fy={self.fy:.2f} '
                f'cx={self.cx:.1f} cy={self.cy:.1f} {self.width}x{self.height} '
                f'dist={d})')


# Fewer agreeing points than this do not support a 4-DOF fit.
PLANAR_MIN_POINTS = 8


def solve_planar_motion(prev_pts, next_pts, status, dt: float, *,
                        cx: float, cy: float,
                        min_points: int = PLANAR_MIN_POINTS,
                        ransac_px: float = 2.0) -> PlanarMotion:
    """Fit ONE rigid motion to all the correspondences at once.

    Why this beats a median, and it is not "the papers do it". A camera
    pointed at a plane does not see N independent displacements -- it sees ONE
    body moving, so the flow field is a single similarity transform and every
    point is a measurement of the same four numbers. A component-wise median
    models only the translation and discards the rest:

      * IMAGE ROTATION is thrown away. For a downward camera that IS the
        vehicle's yaw about the optical axis, so the field carries an
        independent yaw rate -- free, and derived from a sensor that fails for
        completely different reasons than the gyro. Cross-checking the two is
        an always-on detector for the axis/sign class of bug that cost this
        session four bench runs, and it needs no extra hardware.
      * SCALE CHANGE is thrown away. Divergence of the field is range rate: a
        second opinion on altitude, against a barometer that a wake or a
        thruster transient can disturb.
      * the global constraint is thrown away, and this is the one that matters
        in a pool. A median is a per-point vote, so if half the points lock one
        tile off over a repetitive floor the median follows them. A single
        transform cannot be satisfied by a mixture of correct and one-tile-off
        matches -- they are geometrically inconsistent -- so RANSAC rejects
        them as outliers instead of averaging them in.

    RANSAC, NOT `USAC_MAGSAC` -- and this CORRECTS a recorded plan note.
    The note said MAGSAC was "already in OpenCV 4.6 on the Pi, a free upgrade".
    It is, for `findHomography` and `findFundamentalMat`. It is NOT accepted by
    `estimateAffinePartial2D`, which raises "Unknown or unsupported robust
    estimation method"; measured on the vehicle, only RANSAC and LMEDS are
    supported here. The loss is small and worth stating: MAGSAC's advantage is
    insensitivity to the inlier threshold, which matters most for an 8-DOF
    homography fitted to a marginal point set. This model is 4 DOF and is
    over-determined by ~100 points, so the threshold is far less critical.

    A similarity (4 DOF) is also the right model, not merely the available one.
    A full homography has 8 and would happily spend the extra four on fitting
    noise as a phantom tilt; a camera looking straight down at a flat floor
    genuinely has only translation, rotation and scale to offer.

    The translation is evaluated at the principal point, not read out of the
    matrix. `estimateAffinePartial2D` returns tx/ty about the ORIGIN (the
    top-left corner), so under any rotation those include a lever term of
    `theta * |c|` -- at 640x360 and a 1 deg rotation that is 3.3 px of pure
    fiction added to the translation, silently. Only the motion of the optical
    axis is the translation we want.
    """
    import cv2
    if prev_pts is None or next_pts is None or dt <= 0.0:
        return PlanarMotion(reason='no correspondences')
    st = (np.asarray(status).reshape(-1).astype(bool) if status is not None
          else np.ones(len(np.asarray(prev_pts).reshape(-1, 2)), dtype=bool))
    p0 = np.asarray(prev_pts, dtype=np.float32).reshape(-1, 2)[st]
    p1 = np.asarray(next_pts, dtype=np.float32).reshape(-1, 2)[st]
    n = p0.shape[0]
    if n < min_points:
        return PlanarMotion(n_points=n,
                            reason=f'only {n} tracked points, need {min_points}')

    M, inl = cv2.estimateAffinePartial2D(
        p0, p1, method=cv2.RANSAC, ransacReprojThreshold=ransac_px,
        maxIters=2000, confidence=0.995)
    if M is None:
        return PlanarMotion(n_points=n, reason='no consistent rigid motion')
    inliers = int(inl.sum()) if inl is not None else n
    if inliers < min_points:
        return PlanarMotion(n_points=n, n_inliers=inliers,
                            reason=f'only {inliers}/{n} points agree on one '
                                   f'motion')

    a, b = float(M[0, 0]), float(M[1, 0])
    scale = math.hypot(a, b)
    theta = math.atan2(b, a)

    # Translation OF THE OPTICAL AXIS. See the docstring: reading M[:,2] is a
    # silent lever-arm error under any rotation.
    c = np.array([cx, cy, 1.0])
    moved = M @ c
    dx = float(moved[0] - cx)
    dy = float(moved[1] - cy)
    # That motion is seen in the interval's END heading, and the velocity is
    # stamped at its middle (flow_publish._stamp_for): turn it back by half the
    # rotation. An arc at 0.06 rad an interval otherwise reads 1.7 deg off its
    # axis, a 3 % sideways velocity (test_flow_runtime_contracts, the arc).
    ch, sh = math.cos(-theta / 2.0), math.sin(-theta / 2.0)
    dx, dy = ch * dx - sh * dy, sh * dx + ch * dy

    # Residual of the surviving points: how well one rigid motion explains
    # them. This is the honest quality signal -- it is large when the scene is
    # not planar, when something is moving in view, or when the fit is riding
    # a lattice ambiguity.
    keep = inl.reshape(-1).astype(bool) if inl is not None else slice(None)
    pin, pout = p0[keep], p1[keep]
    pred = (M[:, :2] @ pin.T).T + M[:, 2]
    resid = float(np.median(np.hypot(pred[:, 0] - pout[:, 0],
                                     pred[:, 1] - pout[:, 1])))
    return PlanarMotion(ok=True, dx_px=dx, dy_px=dy,
                        yaw_rate=theta / dt, scale_rate=(scale - 1.0) / dt,
                        n_inliers=inliers, n_points=n, residual_px=resid)


# How far past the newest gyro sample an interval may end and still be read:
# a few periods of the 50 Hz IMU, plus its transport. Past it the gyro stalled.
MAX_RATE_HOLD_S = 0.1
# The widest stretch of an interval the gyro may leave unsampled: before its
# first sample, after its last, or between two (#821). A newest sample that is
# fresh says nothing about the rest of the interval, and a clamp across a gap
# invents a rate. Measured on /arati/imu_rates in the 12-14 and 12-15 water
# runs (219 035 gaps, measured-bars §132): p99 60 ms, p99.9 70 ms, p99.99 92
# ms; 61 exceed 80 ms. Interpolating across 80 ms at the measured p99.9
# angular acceleration (11.7 rad/s^2) misses alpha*g^3/12 = 0.37 px, about
# 4 mm/s at 1 m height over a 120 ms baseline. tools/studies/gyro_rate_gaps.py
# re-measures it.
MAX_RATE_GAP_S = 0.08
# Stamps are the board's clock mapped to the host; the mapping jitters. In the
# same runs 332 stamps stepped backwards, continuously from 0.25 ms (median) to
# 7.8 ms, then a separate population of 9 from 18 to 55 ms: clock steps. Up to
# this much is reordered; past it the interval spans a clock step and is refused.
MAX_RATE_REVERSAL_S = 0.01


def rate_coverage(buffer, t0: float, t1: float) -> Optional[str]:
    """Why `buffer` cannot vouch for the rate over [t0, t1], or None if it can."""
    if not buffer:
        return 'no gyro samples'
    stamps = [s[0] for s in buffer]
    if any(not all(math.isfinite(v) for v in s) for s in buffer):
        return 'non-finite gyro sample'
    if any(b < a - MAX_RATE_REVERSAL_S for a, b in zip(stamps, stamps[1:])):
        return 'gyro clock stepped back inside the history'
    stamps = sorted(stamps)
    if t1 - stamps[-1] > MAX_RATE_HOLD_S:
        return f'gyro stale: newest {t1 - stamps[-1]:.3f} s before the interval end'
    if stamps[0] - t0 > MAX_RATE_GAP_S:
        return f'gyro starts {stamps[0] - t0:.3f} s after the interval does'
    inner = [t for t in stamps if t0 <= t <= t1]
    before = [t for t in stamps if t < t0]
    after = [t for t in stamps if t > t1]
    edges = ([before[-1]] if before else []) + inner + ([after[0]] if after else [])
    pts = [max(t0, min(t1, t)) for t in edges]
    pts = [t0] * (not before) + pts + [t1] * (not after)
    gap = max((b - a for a, b in zip(pts, pts[1:])), default=t1 - t0)
    if gap > MAX_RATE_GAP_S:
        return f'gyro gap {gap:.3f} s inside the interval'
    return None


def integrate_rate(buffer: Sequence[Tuple[float, float, float]],
                   t0: float, t1: float) -> Optional[Tuple[float, float]]:
    """Mean (pitch_rate, roll_rate) over [t0, t1], trapezoidally integrated.

    Why not `interp_rate` at the midpoint. Sampling the middle of an
    interval assumes the rate is linear across it, which is fine over one
    frame period and wrong over an adaptive keyframe baseline: at 2 cm/s the
    baseline stretches to ~0.5 s, and a hull that yaws through half a swing in
    that time has a midpoint rate near its PEAK while its mean is near zero.
    De-rotation subtracts `f * omega * dt`, so the error is proportional to the
    whole baseline -- exactly the regime where it is largest.

    The mean is what the correction actually needs: the total rotational shift
    over the interval is the INTEGRAL of the rate, and `mean * dt` is that
    integral by definition.

    Returns None when the samples do not cover the interval (rate_coverage):
    stale, starting late, a gap over MAX_RATE_GAP_S anywhere in it, a stamp
    going backwards or a non-finite value. A stalled IMU is no gyro, not a
    constant one, and a lone sample is not a history (#821).
    """
    if rate_coverage(buffer, t0, t1) is not None:
        return None
    buffer = sorted(buffer, key=lambda x: x[0])   # clock-map jitter, under MAX_RATE_REVERSAL_S
    if t1 <= t0:
        return interp_rate(buffer, t0)
    inside = [(t, p, r) for (t, p, r) in buffer if t0 <= t <= t1]
    # Anchor both ends so a baseline shorter than the sample interval, or one
    # straddling a gap, still integrates over its true span.
    ends = []
    for t in (t0, t1):
        got = interp_rate(buffer, t)
        if got is not None:
            ends.append((t, got[0], got[1]))
    pts = sorted(set(inside + ends), key=lambda x: x[0])
    if len(pts) < 2:
        return interp_rate(buffer, 0.5 * (t0 + t1))
    area_p = area_r = 0.0
    for (ta, pa, ra), (tb, pb, rb) in zip(pts, pts[1:]):
        dt = tb - ta
        area_p += 0.5 * (pa + pb) * dt
        area_r += 0.5 * (ra + rb) * dt
    span = pts[-1][0] - pts[0][0]
    if span <= 1e-9:
        return pts[0][1], pts[0][2]
    return area_p / span, area_r / span


class HeightFromDivergence:
    """Height above the floor from the image, WITHOUT a hand-typed pool depth.

    The error this attacks is the biggest one we have. Flow velocity is
    `v = h * flow / (f * dt)`, so height is a CLEAN MULTIPLIER on every number
    the sensor produces. Today it comes from `pool_depth_m - |depth|`, and
    `pool_depth_m` is typed in by a human who paced out a pool. A 7 % error
    there is a 7 % error in every distance, invisible in every plot, and
    integrated by everything downstream. The whole reason `flow_node` REFUSES
    without it is that there is no safe default.

    The observation nobody was using. The planar fit already returns
    `scale_rate` -- the divergence of the flow field, which for a downward
    camera is the rate the floor grows in the image. Geometrically:

        scale_rate = vz / h             (descending -> closer -> scale grows)

    and the barometer measures `vz` directly and independently. So:

        h = vz / scale_rate

    That is a height measured by the CAMERA, cross-checked against a
    barometer, with no pool depth in it at all. Both quantities are already
    computed and one of them was being discarded.

    It is only observable while the vehicle changes depth. In level flight
    `scale_rate` is zero and this says nothing -- dividing by it would turn
    noise into a confident height. So it gates hard on both terms being
    meaningfully non-zero, accumulates a robust median rather than trusting any
    single estimate, and reports how many samples it is standing on. A descent
    at the start of a dive is enough to calibrate the height for the whole run,
    which is exactly when an AUV descends anyway.

    This does not replace the barometer path; it CHECKS it. A disagreement
    means the typed pool depth is wrong, which is the failure that would
    otherwise be discovered as a scale error in the mission.
    """

    __slots__ = ('_samples', '_min_scale_rate', '_min_vz', '_max_h', '_n_gated')

    def __init__(self, *, min_scale_rate: float = 0.02, min_vz: float = 0.03,
                 max_h: float = 12.0, keep: int = 64):
        self._samples = deque(maxlen=int(keep))
        self._min_scale_rate = float(min_scale_rate)
        self._min_vz = float(min_vz)
        self._max_h = float(max_h)
        self._n_gated = 0

    def add(self, scale_rate: float, vz_ms: float) -> Optional[float]:
        """One (divergence, vertical speed) pair. Returns the height it implies.

        `vz_ms` is POSITIVE DOWNWARD (descending), matching the sign convention
        that makes a descent grow the image.
        """
        if not (math.isfinite(scale_rate) and math.isfinite(vz_ms)):
            return None
        # Both terms must be real motion. Near zero this is 0/0 and the answer
        # is noise wearing a number -- the same trap as a rotation fraction
        # computed on a motionless bench.
        if abs(scale_rate) < self._min_scale_rate or abs(vz_ms) < self._min_vz:
            self._n_gated += 1
            return None
        h = vz_ms / scale_rate
        if not (0.05 < h < self._max_h):
            self._n_gated += 1
            return None
        self._samples.append(h)
        return h

    @property
    def height_m(self) -> Optional[float]:
        """Robust height, or None until there is enough evidence."""
        if len(self._samples) < 5:
            return None
        return float(np.median(self._samples))

    @property
    def n_samples(self) -> int:
        return len(self._samples)

    def disagreement(self, height_m: Optional[float]) -> Optional[float]:
        """How wrong the OTHER height is, as a fraction of the measured one.

        The denominator is the measured height deliberately. This is asked as
        "how far off is the typed pool depth", and the honest reference for
        that is the quantity that was measured rather than the quantity under
        suspicion -- dividing by the suspect value flatters a large error and
        exaggerates a small one. Returns None when there is no opinion yet:
        absence of a measurement is not agreement.
        """
        mine = self.height_m
        if mine is None or height_m is None or mine <= 0.0:
            return None
        return abs(mine - height_m) / mine


class DistanceAccumulator:
    """Integrate axis-projected metric displacement between start() and stop().

    IDLE -> ACTIVE on start(axis_yaw, lateral): latch the heading and zero the
    accumulator. Each add_body_velocity() folds one interval into metres.
    stop() freezes and returns the total. The whole point of the bounded segment
    is to keep dead-reckoning drift acceptable (short integrations only).
    """

    def __init__(self):
        self.active = False
        self.distance_m = 0.0
        self._axis_yaw = 0.0
        self._lateral = False

    def start(self, axis_yaw_rad: float, lateral: bool) -> None:
        self._axis_yaw = float(axis_yaw_rad)
        self._lateral = bool(lateral)
        self.distance_m = 0.0
        self.active = True

    def add_body_velocity(self, vx: float, vy: float, yaw_rad: float,
                          dt: float) -> None:
        """Fold one interval of BODY-frame velocity onto the latched axis.

        Metric velocity, not pixels: `flow_velocity` has already de-rotated,
        gated and scaled it, so a refused interval never reaches the distance.
        Beware the axes: `flow_velocity` returns `vx` from the image's y
        component, so the obvious tuple is reversed and the error is a plausible
        number rather than a crash.

        `vx` is body forward, `vy` body right, `yaw_rad` the CURRENT heading.
        The axis was latched at start(), so a hull that yaws mid-move still
        accumulates along the direction it set out on -- which is the whole
        reason the axis is latched rather than taken from the current heading.

        Derivation, so the trig is checkable rather than trusted. Rotating body
        into world and projecting onto the latched direction `a`:

            v_n = vx*cos(y) - vy*sin(y)      v_e = vx*sin(y) + vy*cos(y)
            proj = v_n*cos(a) + v_e*sin(a)
                 = vx*cos(y-a) - vy*sin(y-a)

        so only the heading ERROR since the latch matters, and at e=0 this is
        exactly vx (axial) -- the sanity check worth keeping in mind.
        """
        if not self.active or dt <= 0.0:
            return
        e = float(yaw_rad) - self._axis_yaw
        if self._lateral:
            e -= math.pi / 2.0
        self.distance_m += (vx * math.cos(e) - vy * math.sin(e)) * dt

    def stop(self) -> float:
        self.active = False
        return self.distance_m


def flow_dispersion(prev_pts, next_pts, status) -> Optional[float]:
    """Median distance of each point's displacement from the median one, in px.

    The COHERENCE measure `flow_velocity` gates on. Over a flat surface at
    constant range a translation moves every point by nearly the same vector --
    that is what a translation IS in this geometry -- so this is small for real
    motion and comparable to the motion itself for noise. Measured on a bench
    camera: 0.096-0.127 px while still, 7.7 px on the intervals that produced
    spurious metre-per-second readings.

    Returns None when there is nothing to measure, never 0.0: an absent
    dispersion means "unknown", and 0.0 would read as perfect coherence.
    """
    if prev_pts is None or next_pts is None or status is None:
        return None
    st = np.asarray(status).reshape(-1).astype(bool)
    p0 = np.asarray(prev_pts, dtype=np.float64).reshape(-1, 2)[st]
    p1 = np.asarray(next_pts, dtype=np.float64).reshape(-1, 2)[st]
    if len(p0) < 3:
        return None
    d = p1 - p0
    med = np.median(d, axis=0)
    return float(np.median(np.hypot(d[:, 0] - med[0], d[:, 1] - med[1])))
