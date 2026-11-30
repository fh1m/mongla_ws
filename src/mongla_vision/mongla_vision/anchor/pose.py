"""Metric 6-DoF pose of a known-size planar target. The firing solution.

What this is for. "The hole is detected and centred" is not the same as "a
torpedo fired now goes through it". A round leaves along the hull's axis, so
what matters is the angle between that axis and the board's normal, and a
centred bbox cannot express it. This returns the correction directly:

    yaw_deg / pitch_deg / roll_deg   how far off-square we are, per axis
    range_m                          how far, IN METRES
    reproj_px                        how well the solution explains the pixels
    ambiguity                        how much to believe any of it

Two solvers, and neither replaces the other -- measured on our own data
rather than taken from a citation. IPPE is from 2014; SQPnP (Terzakis &
Lourakis, ECCV 2020) is newer and, on constructed ground truth with our patch
size and our tilt range, better at the tail:

    pixel noise   IPPE p90 yaw   SQPnP p90   IPPE range   SQPnP range
       0.50 px        1.47 deg     0.94 deg      0.8 mm       0.6 mm
       1.55 px        3.38         1.40         2.7 mm       2.1 mm   <- ours
       3.00 px        6.27         3.96         5.4 mm       4.3 mm

At the noise our real matches actually carry, SQPnP's p90 is **2.4x better**,
for 0.098 ms against 0.072. But SQPnP returns ONE solution -- the global
optimum -- and the flip interval is the whole safety story here. IPPE always
returns BOTH branches.

So: **IPPE supplies the interval, SQPnP the point estimate.** Verified that
SQPnP's answer lands inside IPPE's interval at every tilt tested (0/5/10/20/35
deg, 5 of 5), which is what makes combining them legitimate rather than two
numbers stapled together. `SOLVEPNP_ITERATIVE` then refines, seeded from
SQPnP -- it is the best of the four at high noise (p90 2.76 deg at 3 px) and
5x slower, which is affordable once, on one seed, at 3 Hz.

WHY PnP AT ALL AND NOT `decomposeHomographyMat`. The homography
route (`anchor/geometry.py`) recovers the plane's orientation up to scale and
was measured COARSE on real footage -- reference-dependent by 4.7 deg median,
17.5 p90, which is unusable for a firing gate. Three things change here:

  * **Metric.** The reference patch has a KNOWN size in metres, so the object
    points are real coordinates and the answer is a distance, not a ratio.
  * **Better conditioned.** IPPE is built for coplanar points, is 50-80x faster
    than OpenCV's default PnP solver, and is more accurate in most cases
    (Collins & Bartoli, IJCV 2014).
  * **The ambiguity becomes MEASURABLE.** This is the important one.

Planar pose flip ambiguity -- the thing that made the homography route
unusable, named. When a planar target's projection is close to affine (small,
distant, or viewed near head-on) there are genuinely TWO poses that explain the
correspondences, related by a flip about the line of sight. Both are correct
answers to the question asked. Picking by minimum reprojection error works only
when the errors actually differ.

Two consequences worth stating because both were learned the expensive way:

  1. **Temporal filtering cannot fix it.** A Kalman filter, a rolling median --
     none of them help, because the error is not zero-mean noise, it is a
     discrete wrong branch. Measured on our own footage: a 31-frame median took
     frame-to-frame swing from 39 deg p90 down to 1.3, and two independent
     references of the same board still disagreed by 17.5 deg p90. It bought
     smoothness and not accuracy, which is the worst outcome -- a confident,
     stable, wrong angle.
  2. **It is WORST head-on**, which is exactly the terminal firing geometry.
     The regime where we need it most is the regime where it is weakest.

And the gate that looks obvious is wrong. Refusing whenever the two branches
fit equally well throws away the answer in exactly the firing geometry.
Measured, true yaw against the two branches at 2.0 m with 0.5 px of noise:

    truth   branch A        branch B        ratio
      0     -0.97 deg       +2.33 deg       0.85   <- "ambiguous"
      2     +2.45           -1.09           0.83   <- "ambiguous"
      5     +5.09           -3.74           0.42
     20    +20.01          -18.73           0.11

The flip is a mirror ABOUT ZERO, so where there is little tilt there is little
to be ambiguous about: at true 0 the branches are "ambiguous" and they disagree
by 3.3 deg, both saying *you are square*. That is a usable answer, and a ratio
gate discards it.

So this reports an INTERVAL rather than refusing. `yaw_spread_deg` /
`pitch_spread_deg` are how far apart the two branches are, and a caller fires
when `off_axis_deg + spread` is inside its own tolerance. The ambiguity becomes
a bounded uncertainty the mission can reason about instead of a coin flip or a
blanket refusal.

The chosen branch is then refined by an iterative (Levenberg-Marquardt) solve
seeded from it -- the virtual-visual-servoing step the model-based-tracking
literature uses to turn an analytic initialisation into a precise pose.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# A pose whose own reprojection is worse than this is not describing the pixels
# it was fitted to, whatever the ambiguity says.
MAX_REPROJ_PX = 4.0


@dataclass
class TargetPose:
    """Where the target is, and how much of it to believe."""
    ok: bool
    yaw_deg: float = float('nan')     # + = target's normal points RIGHT of us
    pitch_deg: float = float('nan')   # + = normal points DOWN
    roll_deg: float = float('nan')    # in-plane
    range_m: float = float('nan')    # Euclidean distance, ||tvec||
    reproj_px: float = float('nan')
    ambiguity: float = float('nan')   # best/second reproj error; 1.0 = hopeless
    # How far apart the two flip branches are. THE number a firing gate reads:
    # the pose could legitimately be either, so this is the width of the answer.
    yaw_spread_deg: float = 0.0
    pitch_spread_deg: float = 0.0
    n_points: int = 0
    reason: str = ''
    # The other branch, and where the target is. A planar solve has two
    # answers mirrored about the viewing ray; `yaw_deg` is one, `alt_yaw_deg`
    # the other, and `bearing_deg` (+ = right of the optical axis) is that ray.
    # With the hull's heading these let `pose_cluster.resolve_mirror` tell the
    # branches apart by geometry instead of by which one the solver preferred
    # (issue #55). NaN when the solver returned one branch only.
    alt_yaw_deg: float = float('nan')
    bearing_deg: float = float('nan')
    # Pinhole scale/aim uses Z, which is not the slant distance above.
    # A normal's tilt (`off_axis_deg`) cannot reconstruct this component.
    optical_depth_m: float = float('nan')

    @property
    def off_axis_deg(self) -> float:
        """Single number for a gate: total angle off the board's normal."""
        if not self.ok:
            return float('nan')
        # The normal's direction is (tan yaw, tan pitch, 1) under `_angles`,
        # so cos(off) = 1/sqrt(1 + tan^2 yaw + tan^2 pitch). The product
        # cos(yaw) cos(pitch) is another angle: 41.4 for 39.2 at 30/30.
        ty = math.tan(math.radians(self.yaw_deg))
        tp = math.tan(math.radians(self.pitch_deg))
        return math.degrees(math.acos(1.0 / math.sqrt(1.0 + ty * ty + tp * tp)))

    def square_within(self, tol_deg: float) -> bool:
        """Is the target square to us to within `tol_deg`, ALLOWING for the
        flip ambiguity? This is what a firing gate should ask.

        Both branches are legitimate answers, so being square only counts if
        the WORSE of them is also inside tolerance. Reading `off_axis_deg`
        alone would fire on the lucky branch.
        """
        if not self.ok:
            return False
        worst = self.off_axis_deg + max(self.yaw_spread_deg,
                                        self.pitch_spread_deg)
        return worst <= float(tol_deg)


def patch_object_points(ref_pts, centre_px, width_px: float, width_m: float):
    """Scale an explicitly Euclidean 2-D grid into plane metres, or None.

    This helper does not calibrate a photograph. Perspective in a snapped
    reference is not removed by scaling its width; using such coordinates as
    a target plane invents the enrollment orientation. Runtime anchors must
    not use this adapter. It remains useful for constructed frontal grids in
    solver tests; measured feature coordinates go directly to `solve_pnp`.

    `centre_px`, `ref_pts` and `width_px` must describe the same Euclidean
    grid. The origin is the region's centre and the grid has z = 0.

    The origin is the region's centre in frame pixels, not half its width:
    the anchor keeps FULL-FRAME keypoints, so `w / 2` put the origin at the
    frame's left edge plus half a box, and a box away from the corner moved
    every object point by its own offset (second-pass audit 2026-11-19).
    """
    ref = np.asarray(ref_pts, np.float64).reshape(-1, 2)
    if not (width_px > 0.0 and width_m > 0.0) or len(ref) == 0:
        return None
    m_per_px = float(width_m) / float(width_px)
    obj = np.zeros((len(ref), 3), np.float64)
    obj[:, 0] = (ref[:, 0] - float(centre_px[0])) * m_per_px
    obj[:, 1] = (ref[:, 1] - float(centre_px[1])) * m_per_px
    return obj


def ambiguity_ratio(errs) -> float:
    """Best branch's error over the second's: 0 is decisive, 1.0 a coin flip.

    IPPE reports the errors best first. Two branches that BOTH fit perfectly
    (second error 0) cannot be told apart, which is 1.0 -- it was 0.0,
    "certain", the best possible answer for the worst case. One branch has
    nothing to compare against, which is unknown (NaN), and every gate
    downstream refuses NaN.
    """
    e = [float(x) for x in errs]
    if len(e) < 2:
        return float('nan')
    if not (math.isfinite(e[0]) and math.isfinite(e[1])):
        return float('nan')          # an absent error is unknown, not a coin flip
    return (e[0] / e[1]) if e[1] > 0 else 1.0


def solve_pnp(obj_pts, img_pts, K, *, dist=None,
              max_reproj_px: float = MAX_REPROJ_PX) -> TargetPose:
    """6-DoF pose from 2D-3D correspondences. THE solver; there is one.

    `obj_pts` are (N,3) points in the TARGET's own frame, in METRES -- that is
    what makes the answer metric and what lets a caller use a published board
    layout instead of a snapped patch. `img_pts` are the matching (N,2) pixels
    in the frame `K` describes. Coplanar object points get IPPE's two branches
    and therefore the flip INTERVAL; a non-coplanar set does not, and its
    spreads are reported as 0.0 because there is genuinely no second branch.

    Pixels and `K` must be in the same optics. Underwater, a flat port is not
    a pinhole, so points either both go through `optics.RefractiveRectifier`
    with the rectified `K`, or neither does. Rectifying one side compares water
    geometry against air geometry and puts the entire error into the pose,
    quietly. The caller rectifies the image points first (`pnp_node` does, for
    OPTICS_RAW); a correspondence publisher must say which it sent, which is why
    the message carries it.

    Refuses -- with a reason -- rather than returning a pose it cannot defend.
    """
    import cv2
    obj = np.asarray(obj_pts, np.float64).reshape(-1, 3)
    live = np.asarray(img_pts, np.float64).reshape(-1, 2)
    if len(obj) < 4 or len(obj) != len(live):
        return TargetPose(ok=False, n_points=len(obj), reason='too few points')

    D = np.zeros((1, 5)) if dist is None else np.asarray(dist, np.float64)
    try:
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
            obj, live, np.asarray(K, np.float64), D, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error as exc:
        return TargetPose(ok=False, n_points=len(obj),
                          reason=f'solvePnP: {exc.err if hasattr(exc, "err") else exc}')
    if not n:
        return TargetPose(ok=False, n_points=len(obj), reason='no solution')

    e = [float(x) for x in np.asarray(errs).ravel()] or [float('nan')]
    best = 0
    ratio = ambiguity_ratio(e)
    # Both branches' angles, so the ambiguity can be REPORTED as a width rather
    # than resolved by luck or refused wholesale. See the module docstring.
    angs = [_angles(np.asarray(rvecs[i], np.float64)) for i in range(n)]
    yaw_spread = (abs(angs[0][0] - angs[1][0]) if n > 1 else 0.0)
    pitch_spread = (abs(angs[0][1] - angs[1][1]) if n > 1 else 0.0)
    if e[0] > max_reproj_px:
        return TargetPose(ok=False, n_points=len(obj), reproj_px=e[0],
                          ambiguity=ratio, yaw_spread_deg=yaw_spread,
                          pitch_spread_deg=pitch_spread,
                          reason='reprojection too large')

    Kd = np.asarray(K, np.float64)

    def rms(rv, tv):
        """OUR reprojection RMS, computed the same way for every candidate.

        `solvePnPGeneric`'s own reportedError is NOT an RMS -- measured, it
        gives 1.3862 where the true RMS is 1.9604 for the same pose. Comparing
        a locally computed RMS against it is comparing two different
        quantities, and it silently made a better solver always lose. The
        reported errors are still used for the ambiguity RATIO, where both
        sides are the same quantity and the comparison is legitimate.
        """
        proj, _ = cv2.projectPoints(obj, rv, tv, Kd, D)
        return float(np.sqrt(np.mean(np.sum(
            (proj.reshape(-1, 2) - live) ** 2, axis=1))))

    rvec, tvec = np.asarray(rvecs[best], np.float64), np.asarray(tvecs[best], np.float64)
    best_rms = rms(rvec, tvec)
    # IPPE CAN RETURN NaN ON A PERFECT FRAME. Measured 2026-10-01: an exact,
    # noiseless projection of a 0.30 m board at 3 m came back from
    # `solvePnPGeneric(IPPE)` with NaN errors and NaN rotations, while SQPnP
    # solved the same points to the right yaw (19.0 = 25 - 6). A NaN `best_rms`
    # then made every `<=` below False, the healthy SQPnP answer lost, and the
    # frame was refused as "non-finite pose". A non-finite fit is infinitely
    # bad, not incomparable. The alternate branch stays NaN for such a frame,
    # so it carries no branch pair and the fuser treats it accordingly.
    if not math.isfinite(best_rms):
        best_rms = float('inf')
    # The point estimate comes from SQPnP, which is measurably better at the
    # tail than IPPE's branch (see the table above). IPPE's job was the
    # interval, and it has already done it.
    try:
        oks, rs, ts = cv2.solvePnP(obj, live, np.asarray(K, np.float64), D,
                                   flags=cv2.SOLVEPNP_SQPNP)
        if oks:
            # Like for like: both measured with `rms`, never against OpenCV's
            # reportedError. A global optimum of the wrong cost is still wrong,
            # and the reprojection is the only thing here that can tell.
            rs_err = rms(rs, ts)
            if rs_err <= best_rms * 1.02:
                rvec, tvec, best_rms = rs, ts, rs_err
    except cv2.error:
        pass
    # Then one iterative polish from that seed -- best of the four at high
    # noise, and 5x slower, which is affordable once at 3 Hz.
    try:
        okr, rvec2, tvec2 = cv2.solvePnP(
            obj, live, np.asarray(K, np.float64), D, rvec.copy(), tvec.copy(),
            useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        if okr:
            # Keep the polish only if it improved the fit: an iterative solver
            # seeded near a flip can walk to the other branch.
            r2 = rms(rvec2, tvec2)
            if r2 <= best_rms:
                rvec, tvec, best_rms = rvec2, tvec2, r2
    except cv2.error:
        pass

    yaw, pitch, roll = _angles(rvec)
    rng = float(np.linalg.norm(tvec))

    # Non-finite is a refusal -- the same guard `geometry.py` calls
    # load-bearing rather than defensive, applied at the other end of the same
    # pipeline. MEASURED 2026-09-10: a refraction-rectified 0.30 m square at
    # 1.0 m and 0.35 m off-axis comes back from solvePnP as ok with
    # range=nan, reproj=nan, yaw=nan. Every downstream comparison against NaN
    # is silently False, so `range_m < tol` reads as OUT of tolerance while
    # `abs(yaw) < tol` reads as out too -- and a caller that tests the other
    # way round gets "in tolerance" from an answer that does not exist.
    # `lock_node` nan-guards reproj and ambiguity but publishes range raw.
    if not all(math.isfinite(v) for v in (yaw, pitch, roll, rng, best_rms)):
        return TargetPose(ok=False, n_points=len(obj), ambiguity=ratio,
                          yaw_spread_deg=yaw_spread,
                          pitch_spread_deg=pitch_spread,
                          reason='non-finite pose')
    # The bar again, on OUR RMS of the pose being published: the first check
    # read OpenCV's reportedError, and refinement can land above the bar
    # (122 of 300 noisy boards did, audit vl_4 M1).
    if best_rms > max_reproj_px:
        return TargetPose(ok=False, n_points=len(obj), reproj_px=float(best_rms),
                          ambiguity=ratio, yaw_spread_deg=yaw_spread,
                          pitch_spread_deg=pitch_spread,
                          reason='reprojection too large')

    # The alternate is the IPPE branch FARTHER from the yaw actually reported,
    # never "index 1": the SQPnP seed and the iterative polish above can walk
    # to the other branch, and choosing by index would then hand back the
    # reported answer twice.
    alt = float('nan')
    if n > 1:
        ys = [a[0] for a in angs]
        alt = max(ys, key=lambda v: abs(((v - yaw + 180.0) % 360.0) - 180.0))
    t = np.asarray(tvec, np.float64).ravel()
    bearing = math.degrees(math.atan2(float(t[0]), float(t[2])))
    return TargetPose(ok=True, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll,
                      range_m=rng, reproj_px=float(best_rms), ambiguity=ratio,
                      yaw_spread_deg=yaw_spread, pitch_spread_deg=pitch_spread,
                      n_points=len(obj), alt_yaw_deg=alt, bearing_deg=bearing,
                      optical_depth_m=float(t[2]))


def _angles(rvec):
    """(yaw, pitch, roll) in degrees from a rotation vector.

    SIGN, and it is verified against a constructed rotation rather than
    reasoned: `yaw_deg` matches a right-handed rotation of the BOARD about the
    camera's vertical axis, so a board turned to show us its left face reads
    positive. Getting this backwards sends the hull the wrong way to square up
    -- the same class of error as the anchor's `findHomography` argument order,
    which is why both are pinned by tests.
    """
    import cv2
    R, _ = cv2.Rodrigues(np.asarray(rvec, np.float64))
    nrm = R[:, 2]
    if nrm[2] > 0:
        nrm = -nrm
    return (math.degrees(math.atan2(-nrm[0], -nrm[2])),
            math.degrees(math.atan2(nrm[1], -nrm[2])),
            math.degrees(math.atan2(R[1, 0], R[0, 0])))
