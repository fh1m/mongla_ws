"""The floor's motion when something stands on it.

One height scales the whole picture, and it is the floor's. A bin, a drum or a table is nearer, so
it moves faster in the picture, and when it holds most of the tracks the fit follows it: a 30 cm
prop under a hull 1.2 m up reads 33 % fast, with a clean residual and nothing to say it is wrong.

Both are the same hull moving, so their shifts lie on one line (once the gyro's part, the same for
every depth, is out) and turn alike. The floor is the farther one: the shorter shift. That holds
only where the view really is two flat things. On a rough seabed there is always something a little
farther, and the same rule made real footage worse, so it speaks only when two planes explain most
of the tracks and few lie between them (measured-bars §143).
"""
from __future__ import annotations

import math

import numpy as np

from .flow_math import PLANAR_MIN_POINTS, PlanarMotion, solve_planar_motion

# measured-bars §143, chosen on half the data and confirmed on the other half.
FIT_PX = 1.0                # tighter than the main fit: a 15 cm prop is 3 px from its floor
MIN_SHARE = 0.4             # the smaller plane's tracks, against the larger's
MIN_EXPLAINED = 0.7         # of all tracks, by the two together
MAX_BETWEEN = 0.2           # of the tracks along the line, in the middle 40 % between the two
MAX_RATIO = 2.5             # shifts further apart: the slow one is a speck on the glass, not a floor
MAX_ANGLE_RAD = 0.2
MAX_TURN_DIFF_RAD = 0.02
MOST_PLANES = 3


def _planes(p0, p1):
    """[(2x3 motion, track numbers)], largest first, each from the tracks the last left over."""
    import cv2
    found, left = [], np.arange(len(p0))
    while len(left) >= PLANAR_MIN_POINTS and len(found) < MOST_PLANES:
        if found and len(left) < MIN_SHARE * found[0][1].size:
            break                               # nothing left could be the second plane
        m, inl = cv2.estimateAffinePartial2D(
            p0[left], p1[left], method=cv2.RANSAC, ransacReprojThreshold=FIT_PX,
            maxIters=2000, confidence=0.995)
        if m is None:
            break
        keep = inl.reshape(-1).astype(bool)
        if keep.sum() < PLANAR_MIN_POINTS:
            break
        found.append((m, left[keep]))
        left = left[~keep]
    return found


def floor_motion(prev_pts, next_pts, status, dt: float, *, cx: float, cy: float,
                 turn_px=(0.0, 0.0)) -> PlanarMotion | None:
    """The farther of two flat planes in view, or None when the view is not that.

    `turn_px` is the shift the hull's pitch and roll put on every point alike.
    """
    keep = np.asarray(status).reshape(-1).astype(bool)
    p0 = np.asarray(prev_pts, np.float32).reshape(-1, 2)[keep]
    p1 = np.asarray(next_pts, np.float32).reshape(-1, 2)[keep]
    planes = _planes(p0, p1)
    if len(planes) < 2:
        return None
    centre, turn = np.array([cx, cy]), np.asarray(turn_px, float)

    def travel(m):
        return m[:, :2] @ centre + m[:, 2] - centre - turn

    first, mine = planes[0]
    for other, theirs in planes[1:]:
        if len(theirs) < MIN_SHARE * len(mine) or \
                len(theirs) + len(mine) < MIN_EXPLAINED * len(p0):
            continue
        a, b = travel(first), travel(other)
        (far, inliers), near = ((b, theirs), a) if b @ b < a @ a else ((a, mine), b)
        nf, nn = float(np.hypot(*far)), float(np.hypot(*near))
        turned = math.atan2(first[1, 0], first[0, 0]) - math.atan2(other[1, 0], other[0, 0])
        if nf * MAX_RATIO < nn or far @ near <= 0.0 or abs(turned) > MAX_TURN_DIFF_RAD or \
                abs(far[0] * near[1] - far[1] * near[0]) > MAX_ANGLE_RAD * nf * nn:
            continue
        # Where each track lies on the way from one plane to the other: 0 on the first, 1 on the second.
        gap = b - a
        off = p1 - (p0 @ first[:, :2].T + first[:, 2])
        along = off @ gap / (gap @ gap)
        near_line = np.abs(off @ np.array([-gap[1], gap[0]])) < 2.0 * math.sqrt(gap @ gap)
        on = near_line & (along > -0.3) & (along < 1.3)
        middle = on & (along > 0.3) & (along < 0.7)
        if middle.sum() > MAX_BETWEEN * max(1, on.sum()):
            continue
        got = solve_planar_motion(p0[inliers], p1[inliers], None, dt, cx=cx, cy=cy, ransac_px=FIT_PX)
        return got if got.ok else None
    return None
