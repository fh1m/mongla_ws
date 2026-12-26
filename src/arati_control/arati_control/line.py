"""A line to swim: points in metres from the hull, how they are written, and what the board makes of them (`follow`).

A point is `ahead,right`, and when wanted `,depth` (metres, negative below the surface, as everywhere in Arati), `,heading` (degrees
from the way the hull is held when it starts, + right) and `@speed` (m/s at most on the way to it):

    3,0  5,2  8,2,-1.5@0.2          three points, the last one at 1.5 m and slowly
    [(3, 0), (5, 2), (8, 2, -1.5)]  the same from a mission, without the speed

The board draws one smooth curve through all of them (firmware docs/TRAJECTORY.md); `curve` is that curve, for showing it before it is
swum. Pure Python: no ROS, no link.
"""
from __future__ import annotations

import math
from typing import NamedTuple

MOST = 32               # points the board takes
LONGEST_M = 100.0
NEAREST_M = 0.05        # two points nearer than this are one
NONE = 999999           # a depth or a heading not given, in the line's check


class Point(NamedTuple):
    ahead: float
    right: float
    depth: float = math.nan         # negative below the surface; NaN: as deep as the point before
    heading: float = math.nan       # degrees from the start's, + right; NaN: as the point before
    speed: float = 0.0              # m/s at most on the way to it; 0: the line's own


def parse(way) -> list:
    """`way`, the text or a list of tuples, as Points. Raises ValueError saying which point is wrong."""
    given = way.replace(';', ' ').split() if isinstance(way, str) else list(way)
    points = []
    for n, one in enumerate(given, 1):
        try:
            if isinstance(one, str):
                place, _, speed = one.partition('@')
                numbers = [float(v) if v.strip() else math.nan for v in place.split(',')]
                numbers += [math.nan] * (4 - len(numbers)) + ([float(speed)] if speed else [])
            else:
                numbers = [math.nan if v is None else float(v) for v in one]
            p = Point(*numbers)
        except (TypeError, ValueError):
            raise ValueError(f'point {n}, {one!r}: write ahead,right in metres, then depth, heading and @speed when wanted') from None
        points.append(p)
    why = refused(points)
    if why:
        raise ValueError(why)
    return points


def refused(points) -> str:
    """Why this is no line to swim, or ''."""
    if not points:
        return 'a line needs a point to go to'
    if len(points) > MOST:
        return f'{len(points)} points: the board takes {MOST}'
    x = y = 0.0
    z = None
    long = 0.0
    for n, p in enumerate(points, 1):
        if not (math.isfinite(p.ahead) and math.isfinite(p.right)):
            return f'point {n} has no place'
        if p.depth > 0:
            return f'point {n} is {p.depth:g} m above the water: depths are negative below the surface'
        if not 0.0 <= p.speed <= 10.0:
            return f'point {n}: {p.speed:g} m/s is no speed'
        down = 0.0 if math.isnan(p.depth) or z is None else p.depth - z
        way = math.hypot(p.ahead - x, p.right - y, down)
        if way < NEAREST_M and not (n == 1 and math.isfinite(p.depth)):
            return f'point {n} is where the one before it is'
        x, y, z, long = p.ahead, p.right, z if math.isnan(p.depth) else p.depth, long + way
    return f'{long:.0f} m of line: the board takes {LONGEST_M:.0f}' if long > LONGEST_M else ''


def text(points) -> str:
    """The points as `parse` reads them."""
    out = []
    for p in points:
        parts = [f'{p.ahead:.4g}', f'{p.right:.4g}', '' if math.isnan(p.depth) else f'{p.depth:.4g}',
                 '' if math.isnan(p.heading) else f'{p.heading:.4g}']
        while not parts[-1]:
            parts.pop()
        out.append(','.join(parts) + (f'@{p.speed:.3g}' if p.speed else ''))
    return ' '.join(out)


def from_here(points, x: float, y: float, bow: float) -> list:
    """Points of a map as they lie from a hull at (x, y) whose bow points `bow` radians on it. Headings of the map become the hull's."""
    c, s = math.cos(bow), math.sin(bow)
    return [p._replace(ahead=c * (p.ahead - x) + s * (p.right - y), right=c * (p.right - y) - s * (p.ahead - x),
                       heading=p.heading if math.isnan(p.heading) else (p.heading - math.degrees(bow) + 180.0) % 360.0 - 180.0)
            for p in points]


def thinned(points, most: int = MOST, off_m: float = 0.03) -> tuple:
    """`(points, off)`: what a finger drew, with only the points that make its shape: the straight pieces between those left are no
    further than `off` from every point left out (Douglas and Peucker). `off` grows until `most` are left."""
    points = list(points)
    while True:
        kept = _shape(points, off_m)
        if len(kept) <= most:
            return kept, off_m
        off_m *= 1.4


def _shape(points, off_m):
    if len(points) < 3:
        return points
    a, b = points[0], points[-1]
    dx, dy = b.ahead - a.ahead, b.right - a.right
    long2 = dx * dx + dy * dy

    def off(p):
        u = 0.0 if long2 == 0 else max(0.0, min(1.0, ((p.ahead - a.ahead) * dx + (p.right - a.right) * dy) / long2))
        return math.hypot(p.ahead - a.ahead - u * dx, p.right - a.right - u * dy)
    k = max(range(1, len(points) - 1), key=lambda i: off(points[i]))
    if off(points[k]) <= off_m:
        return [a, b]
    return _shape(points[:k + 1], off_m)[:-1] + _shape(points[k:], off_m)


def curve(points, step: int = 12) -> list:
    """[(ahead, right)] of the curve the board swims, from the hull on: centripetal Catmull-Rom (firmware control/path_leg.h)."""
    p = [(0.0, 0.0), *((q.ahead, q.right) for q in points)]
    p = [tuple(2 * a - b for a, b in zip(p[0], p[1])), *p, tuple(2 * a - b for a, b in zip(p[-1], p[-2]))]
    out = []
    for a, b, c, d in zip(p, p[1:], p[2:], p[3:]):
        t = [0.0]
        for q, r in ((a, b), (b, c), (c, d)):
            t.append(t[-1] + max(math.sqrt(math.dist(q, r)), 1e-3))
        for k in range(step):
            u = t[1] + (t[2] - t[1]) * k / step

            def mix(q, r, i, j, u=u, t=t):
                w = (u - t[i]) / (t[j] - t[i])
                return tuple((1 - w) * m + w * n for m, n in zip(q, r))
            ab, bc, cd = mix(a, b, 0, 1), mix(b, c, 1, 2), mix(c, d, 2, 3)
            out.append(mix(mix(ab, bc, 0, 2), mix(bc, cd, 1, 3), 1, 2))
    return [*out, p[-2]]


def length_m(points) -> float:
    c = curve(points)
    return sum(math.dist(a, b) for a, b in zip(c, c[1:]))


class Item(NamedTuple):
    """A point as the board reads it (MISSION_ITEM_INT)."""
    x: int                  # 1e-4 m
    y: int
    down_mm: int
    bow_cdeg: int
    slow_mms: int


def items(points) -> list:
    return [Item(round(1e4 * p.ahead), round(1e4 * p.right), NONE if math.isnan(p.depth) else round(-1000 * p.depth),
                 NONE if math.isnan(p.heading) else round(100 * p.heading), round(1000 * p.speed)) for p in points]


def check(line) -> int:
    """The number that says to the board which line is meant (firmware docs/TRAJECTORY.md). `line`: Items."""
    return sum(n * (i.x + 3 * i.y + 5 * i.down_mm + 7 * i.bow_cdeg + 11 * i.slow_mms) for n, i in enumerate(line, 1)) % 65521
