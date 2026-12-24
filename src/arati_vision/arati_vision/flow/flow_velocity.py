"""Optical flow -> BODY VELOCITY. The observation an estimator can actually use.

Why velocity and not distance. A distance accumulator (`flow_math`) sums metres
travelled, which is an INTEGRAL: its error grows without bound and it cannot be
fused as a measurement, because a filter needs a quantity with a stationary
error, not a running sum of one. Velocity is that quantity. This module
produces it; the accumulator stays where it is for the operator readout it was
written for.

The geometry, and the one fact the whole thing turns on.

A camera looking at a plane a distance `h` away sees two kinds of image motion,
and they scale differently:

    TRANSLATION   dx_px = f * (v / h) * dt        <- depends on h
    ROTATION      dx_px = f * omega * dt          <- DOES NOT depend on h

That asymmetry is the entire design. It means:

  * rotation must be subtracted BEFORE scaling by `h`, never after, because
    scaling a rotation term by range is meaningless;
  * you can separate the two at all only because you measure `omega`
    independently -- a gyro is not an optional refinement here, it is the only
    thing that makes the translation term recoverable;
  * an error in `h` scales the ANSWER proportionally but leaves the rotation
    subtraction untouched. A 10 % height error is a 10 % velocity error and
    nothing worse, which is a well-behaved failure and worth knowing.

So:  v = h * (flow_px/dt - f*omega) / f

The axes, for a downward camera whose picture has the bow at the top. Image x
is then starboard and image y is aft, and the floor moves opposite to the hull:

    forward   the floor slides aft            vx = +h * dy / (f dt)
    starboard the floor slides to port        vy = -h * dx / (f dt)
    roll right / nose up                      dx = +f roll dt,  dy = +f pitch dt

The two velocity signs always differ. Equal signs describe a mirror, which no
camera is; this module had them equal until 2026-12-23 and called a move to
starboard a move to port (BUGS B-170). A camera turned half round flips all
four, which `flow_node` reads off the sign of the de-rotation gains.

And the failure mode that does not announce itself. When the vehicle rotates
much more than it translates, `flow_px/dt` and `f*omega` are two large numbers
whose DIFFERENCE is the small quantity we want. Ordinary noise on either then
dominates the result, and the answer stays plausible while meaning nothing --
same shape as the planar-pose flip. `rot_fraction` reports exactly this ratio,
and a consumer must gate on it rather than on the velocity looking reasonable.

What this does not do. It does not integrate, does not filter, and does not
guess `h`. A missing height is a refusal, not a default: a default height turns
an unknown scale into a confident wrong speed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

# Above this share of the flow being rotational, the translation is a small
# difference of large numbers. Measured against the model in the tests: at 0.9
# a 1 px flow error already moves the velocity by more than the velocity.
ROT_FRACTION_MAX = 0.80

# Below this many pixels of NET flow over the interval, the measurement is
# indistinguishable from the matcher's own noise (~1.5 px on our footage).
MIN_NET_FLOW_PX = 0.5

# COHERENCE. Maximum ratio of per-point flow DISPERSION to flow MAGNITUDE.
#
# A sanity bound, not a noise discriminator -- and this constant started life
# at 0.5 on evidence that turned out to be contaminated. Recorded in full,
# because the mistake is more instructive than the number.
#
# The original reasoning: over a flat surface at constant range a translation
# moves every point by nearly the same vector, so points that disagree as much
# as they move cannot be observing one. A run on a "static" camera showed 21
# intervals with large flow and a dispersion/magnitude ratio of 0.84-1.03, and
# 0.5 was set to exclude them.
#
# What was wrong: the operator had knocked the camera during that run. Those 21
# intervals were REAL MOTION, and they sit squarely inside the distribution
# real motion actually has -- measured over four controlled slides, moving
# intervals run to a ratio median of 0.40-0.89 with a p90 of 1.02-3.76. The
# assumption fails because a downward camera is never exactly fronto-parallel
# to the floor: a small tilt makes range vary across the image, so a genuine
# translation produces genuine dispersion.
#
# What it cost, measured on a 50 cm one-way slide at 0.50 m:
#
#     gate   intervals   net cm   path cm
#     0.5       104       -12.3     15.9     <- the shipped value
#     1.0       212       -17.4     27.5
#     2.0       304       -25.2     35.6
#     3.0       346       -28.1     38.7
#     off       396       -30.9     41.6
#
# The gate was discarding SIXTY PER CENT of the real displacement, and every
# rejected interval is displacement the integral never sees.
#
# And it was never load-bearing: on a genuinely static camera -- 727 intervals,
# peak flow 0.069 px -- the MAGNITUDE floor alone produced zero false
# velocities without this gate doing anything at all. So 5.0 is kept purely as
# insurance against wildly incoherent flow (a moving object crossing the view,
# a non-planar scene), which costs 3.5 % of intervals, rather than as the thing
# separating signal from noise. That job belongs to `MIN_NET_FLOW_PX`.
MAX_DISPERSION_RATIO = 5.0


@dataclass
class FlowVelocity:
    """Body-frame velocity from one flow interval."""
    ok: bool
    vx: float = float('nan')        # m/s, + = body forward (image +y sense)
    vy: float = float('nan')        # m/s, + = body right
    rot_fraction: float = 0.0       # |rotational flow| / |total flow|
    dispersion_ratio: float = 0.0   # per-point disagreement / flow magnitude
    net_flow_px: float = 0.0        # what is left after de-rotation
    height_m: float = 0.0
    reason: str = ''
    low_motion: bool = False

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy) if self.ok else float('nan')


def picture_sign(gain_x: float, gain_y: float) -> float:
    """+1 when the bow is at the top of the picture, -1 when the stern is.

    Read off the de-rotation gains, which are fitted on the mount: with the bow
    at the top both are negative, and turning the camera half round flips both.
    One fitted fact, so the rotation and the travel cannot disagree about the
    mount. Gains of 0 say nothing and mean bow at the top. One of each sign is a
    mirror, or a bad fit, and is refused.
    """
    if gain_x * gain_y < 0.0:
        raise ValueError(
            f'de-rotation gains {gain_x:+.3f}/{gain_y:+.3f} have opposite signs: '
            f'no camera can be mounted that way. Fit both again '
            f'(tools/bench/flow_derot_calibrate.py)')
    return -1.0 if gain_x > 0.0 or gain_y > 0.0 else 1.0


def flow_velocity(dx_px: float, dy_px: float, dt: float, *,
                  f_px: float,
                  fy_px: Optional[float] = None,
                  height_m: Optional[float],
                  pitch_rate: float = 0.0,
                  roll_rate: float = 0.0,
                  dispersion_px: Optional[float] = None,
                  rot_fraction_max: float = ROT_FRACTION_MAX,
                  min_net_flow_px: float = MIN_NET_FLOW_PX,
                  max_dispersion_ratio: float = MAX_DISPERSION_RATIO,
                  low_motion_dispersion_px: Optional[float] = None,
                  ) -> FlowVelocity:
    """Body velocity from a de-rotated flow measurement.

    `dx_px`/`dy_px` are the TOTAL image shift over `dt`, `pitch_rate`/
    `roll_rate` the body rates over the same interval (rad/s), and `height_m`
    the distance to the plane being observed -- the altimeter's altitude for a
    downward camera, or a known-size target's range for a forward one. They are
    the same quantity in this equation.

    `fy_px` is not a refinement. Pixels are not square on this sensor:
    calibration gives fx 513.94 and fy 516.93 at 640 px, a ratio of 1.0058.
    The two image axes therefore convert to metres with DIFFERENT constants,
    and using one for both makes the axis that rides image-y read 0.58 % high.
    Measured on the vehicle, three real 30 cm slides: forward and back over-read
    by 3.5 % while lateral over-read by 0.4 % -- an axis asymmetry that a height
    error cannot produce, because height is isotropic. This is part of it.

    Defaults to `f_px` so an existing caller is unchanged, but a caller with a
    real calibration should pass both.

    Refuses rather than returning a number it cannot stand behind.
    """
    # Written `not (x > 0)` and with isfinite, so a NaN refuses: `NaN <= 0`
    # is False, and a NaN height once published an ok=True NaN velocity.
    if not (math.isfinite(dt) and dt > 0.0):
        return FlowVelocity(ok=False, reason='non-positive dt')
    if not (math.isfinite(f_px) and f_px > 0.0):
        return FlowVelocity(ok=False, reason='no focal length (uncalibrated)')
    fy = (float(fy_px) if fy_px and math.isfinite(fy_px) and fy_px > 0.0
          else float(f_px))
    if height_m is None or not (math.isfinite(height_m) and height_m > 0.0):
        # A default height would turn an unknown SCALE into a confident wrong
        # speed -- the error would be a clean multiplier, invisible in every
        # plot, and it would be integrated by whatever consumes this.
        return FlowVelocity(ok=False, reason='no height/range')

    # Every comparison below is False on NaN, so a NaN flow or rate reached
    # the end and came out ok=True with a NaN velocity.
    if not all(math.isfinite(float(v)) for v in (dx_px, dy_px, roll_rate, pitch_rate)):
        return FlowVelocity(ok=False, height_m=height_m,
                            reason='a flow or gyro rate is not a number')

    # Rotation-induced shift over the SAME interval. Range-independent, which
    # is why it is removed here rather than after the scaling.
    rot_x = f_px * roll_rate * dt
    rot_y = fy * pitch_rate * dt
    net_x, net_y = dx_px - rot_x, dy_px - rot_y

    total = math.hypot(dx_px, dy_px)
    rot = math.hypot(rot_x, rot_y)
    net = math.hypot(net_x, net_y)
    frac = (rot / total) if total > 1e-9 else 0.0
    # An opt-in, well-tracked interval can resolve slow motion with a larger
    # covariance. Preserve the measured velocity, including any small drift. The
    # hull may rock meanwhile: the caller's covariance carries what the gyro leaves.
    if (net < min_net_flow_px
            and low_motion_dispersion_px is not None and dispersion_px is not None
            and math.isfinite(dispersion_px) and 0.0 <= dispersion_px <= low_motion_dispersion_px):
        return FlowVelocity(ok=True, vx=net_y * height_m / (fy * dt),
                            vy=-net_x * height_m / (f_px * dt),
                            rot_fraction=frac, net_flow_px=net,
                            height_m=height_m, low_motion=True)

    # ORDER MATTERS, and it is about the OPERATOR, not the decision: with a
    # motionless camera `total` is ~0.1 px of noise, `rot/total` is a ratio of
    # two noise quantities, and it read 1.83 on a bench console -- reporting
    # "rotation-dominated" on a rig whose measured rates were 0.006 rad/s.
    # Ask whether anything moved BEFORE asking whether it was rotation. Every
    # interval refused before is still refused; only the reason changes.
    if total < min_net_flow_px:
        return FlowVelocity(ok=False, net_flow_px=net, height_m=height_m,
                            reason=f'no measurable flow ({total:.2f}px total, '
                                   f'below the {min_net_flow_px}px noise floor)')
    if frac > rot_fraction_max:
        return FlowVelocity(ok=False, rot_fraction=frac, net_flow_px=net,
                            height_m=height_m,
                            reason=f'rotation-dominated ({frac:.2f} of the flow)')
    if net < min_net_flow_px:
        # Not "stationary" -- UNMEASURABLE. Reporting 0 m/s here would feed a
        # filter a confident zero, which is a measurement, not an absence.
        return FlowVelocity(ok=False, rot_fraction=frac, net_flow_px=net,
                            height_m=height_m,
                            reason=f'net flow {net:.2f}px below the noise floor')

    # COHERENCE, and it is the gate the magnitude floor cannot supply. See
    # MAX_DISPERSION_RATIO: on a static camera the spurious intervals were
    # large AND incoherent, which is the only thing distinguishing them.
    ratio = 0.0
    if dispersion_px is not None:
        ratio = float(dispersion_px) / max(net, 1e-9)
        # NaN fails every comparison, so `ratio > max` let it through as
        # coherent (issue #300). A spread that is not a number is not evidence.
        if not (math.isfinite(ratio) and ratio <= max_dispersion_ratio):
            return FlowVelocity(ok=False, rot_fraction=frac, net_flow_px=net,
                                dispersion_ratio=ratio, height_m=height_m,
                                reason=f'incoherent flow (dispersion '
                                       f'{ratio:.2f}x the motion)')

    # Per-axis scale: image-x converts through fx, image-y through fy.
    sx = height_m / (f_px * dt)
    sy = height_m / (fy * dt)
    return FlowVelocity(ok=True, vx=net_y * sy, vy=-net_x * sx,
                        rot_fraction=frac, net_flow_px=net,
                        dispersion_ratio=ratio, height_m=height_m)
