"""Absolute position from bearings to props whose positions we know.

The inversion that makes this worth building. A team that could not localise
underwater fixed it by putting extra obstacles in their pool, and wrote the
method off because you cannot do that at a venue. That has it backwards: a
Competition course is the densest landmark field we will ever see. Gate,
slalom, bins, torpedo board, octagon -- every one at a surveyed position, with
the rulebook fixing its size, and a detector that already finds them. The thing
they had to fake is the thing the venue hands us.

So this is not SLAM. There is no map to build and no loop to close: the map is
the rulebook plus a tape measure, and the only unknown is where WE are.
Surveyors solved that in 1615.

The heading is what makes it two lines crossing. Once it is anchored on a
landmark (`heading_anchor`), each sighting puts us on a LINE through that
prop, and two lines cross: well conditioned unless the props are nearly in
line with us, which is a geometry check, not a tuning knob.

Without a heading only the ANGLES BETWEEN sightings are usable, three props
are needed (the Snellius-Pothenot problem), and every point on the circle
through the three props gives the same answer, the danger circle. That solve
is not built: a fix is asked for only after the anchor, and three props in
view at once has never been recorded. Its degeneracy check went with it
(2026-11-20); build both together if a heading-free fix is ever needed.

Pure geometry. No ROS, no cv2.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Sequence, Tuple

from mongla_localization.heading_anchor import _wrap180

# Two bearings that differ by less than this cross at a shallow angle, and the
# crossing point slides a long way for a small bearing error. A geometric
# condition, not a tuned threshold: at 10 deg of separation, 1 deg of bearing
# error moves the fix by roughly a tenth of the range.
MIN_SEPARATION_DEG = 12.0


@dataclass(frozen=True)
class Fix:
    ok: bool
    x_m: float = float('nan')
    y_m: float = float('nan')
    used: int = 0                     # landmarks that contributed
    residual_m: float = float('nan')  # how far the fix misses the bearing lines
    separation_deg: float = float('nan')  # widest angle between sightings
    reason: str = ''


def _unit(bearing_deg: float) -> Tuple[float, float]:
    """Unit vector for a compass bearing in the pool frame.

    Frame stated once, and it is the course file's: +x is bearing 0, +y is
    bearing 90. Every other reading of these numbers puts the fix somewhere
    else with nothing logging a fault.
    """
    a = math.radians(float(bearing_deg))
    return math.cos(a), math.sin(a)


def fix_from_bearings(sightings: Dict[str, float],
                      positions: Dict[str, Tuple[float, float]], *,
                      min_separation_deg: float = MIN_SEPARATION_DEG) -> Fix:
    """Where we are, from ABSOLUTE bearings to props at known positions.

    `sightings` maps prop name to the compass bearing FROM us TO that prop,
    already in world terms (relative bearing plus an anchored heading).

    Each sighting says we lie on the ray leaving the prop along the reverse
    bearing. The solve uses the whole LINE, undirected: two lines intersect;
    more are least-squared, in normal form -- for a line through `L` with
    direction `d`, every point `P` on it satisfies `n . (P - L) = 0` where `n`
    is perpendicular to `d` -- because that is linear in `P` and needs no
    per-landmark range as an unknown. The residual is the mean perpendicular
    distance to those lines and cannot see direction, so the RAY is enforced
    separately after the solve: every prop must lie ahead of the fix along its
    bearing, or the fix is refused (a bearing reversed by 180 deg crosses at
    zero residual).

    The geometry is checked before the algebra. Two nearly parallel lines
    still intersect, just a long way away and with enormous sensitivity: at
    10 deg of separation a 1 deg bearing error moves the fix by a tenth of the
    range. The solve would succeed and hand back a confident, wrong position,
    so a thin geometry is REFUSED rather than reported with a large residual.
    """
    named = [(k, v) for k, v in sightings.items() if k in positions]
    bad = [k for k, b in named
           if not (math.isfinite(float(b)) and all(math.isfinite(float(c))
                                                   for c in positions[k]))]
    if bad:
        return Fix(False, used=len(named),
                   reason=f'non-finite bearing or position for {", ".join(sorted(bad))}')
    if len(named) < 2:
        return Fix(False, used=len(named),
                   reason=f'{len(named)} sighted props have known positions, '
                          f'need 2')

    bearings = [b for _, b in named]
    sep = _widest_separation(bearings)
    if sep < min_separation_deg:
        return Fix(False, used=len(named), separation_deg=sep,
                   reason=f'sightings span only {sep:.1f} deg; below '
                          f'{min_separation_deg:.0f} the crossing slides too '
                          f'far for a small bearing error')

    # Normal-form least squares: rows n^T, right-hand side n . L.
    ata = [[0.0, 0.0], [0.0, 0.0]]
    atb = [0.0, 0.0]
    for name, bearing in named:
        lx, ly = positions[name]
        dx, dy = _unit(bearing)
        nx, ny = -dy, dx                      # perpendicular to the sight line
        c = nx * lx + ny * ly
        ata[0][0] += nx * nx
        ata[0][1] += nx * ny
        ata[1][0] += ny * nx
        ata[1][1] += ny * ny
        atb[0] += nx * c
        atb[1] += ny * c

    det = ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0]
    if abs(det) < 1e-12:
        return Fix(False, used=len(named), separation_deg=sep,
                   reason='sight lines are singular (collinear geometry)')
    x = (atb[0] * ata[1][1] - ata[0][1] * atb[1]) / det
    y = (ata[0][0] * atb[1] - atb[0] * ata[1][0]) / det

    resid = 0.0
    for name, bearing in named:
        lx, ly = positions[name]
        dx, dy = _unit(bearing)
        nx, ny = -dy, dx
        resid += abs(nx * (x - lx) + ny * (y - ly))
    resid /= len(named)
    # A bearing is a direction, not a line: the prop must lie AHEAD of the fix
    # along it. Two lines also cross where every sighting points away from its
    # prop, at zero residual, so that case is refused here (issue #341).
    behind = []
    for name, bearing in named:
        lx, ly = positions[name]
        dx, dy = _unit(bearing)
        if (lx - x) * dx + (ly - y) * dy <= 0.0:
            behind.append(name)
    if behind:
        return Fix(False, used=len(named), residual_m=resid, separation_deg=sep,
                   reason=f'the crossing is not behind {", ".join(sorted(behind))} '
                          f'along its bearing; the sightings contradict the map')
    return Fix(True, x_m=x, y_m=y, used=len(named), residual_m=resid,
               separation_deg=sep)


def _widest_separation(bearings: Sequence[float]) -> float:
    """Best CROSSING angle between any two sight lines, in [0, 90].

    Not the angle between the bearings (issue #37). A sight line is a line,
    not a ray: two props 175 deg apart put the hull nearly BETWEEN them, the
    lines are almost the same line, and position along it is unobservable --
    exactly as for two props 5 deg apart. That case scored 175 and passed a
    12 deg gate. What conditions the crossing is min(sep, 180 - sep).
    """
    widest = 0.0
    for i in range(len(bearings)):
        for j in range(i + 1, len(bearings)):
            sep = abs(_wrap180(bearings[i] - bearings[j]))
            widest = max(widest, min(sep, 180.0 - sep))
    return widest
