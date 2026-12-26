"""The track the downward camera alone says the hull drove: flow and heading.

Dead reckoning from the gated downward-flow velocity (moved to the IMU, see
`fc.srot_uplink.remove_lever_arm`) rotated by the board's heading. It is the
redundant path beside the localization filter's odometry (bumblebee reflex 1):
the filter depends on many switches and, with no flow, ran away to 934 m on
2026-12-18, while this needs only the camera and the compass. A leg's length,
a lateral drift and a square's closure can be read straight off it, and where
it and the filter disagree one of them is wrong.

Frame: origin where it was last reset, x north and y east (NED), from body FRD
velocity and the board's yaw (clockwise from north).

A gap is bridged and said. Two samples further apart than `hole_s` count as
blind time, and what the hull did meanwhile is read off the speeds on either
side: over the drums' plain mat the camera went blind at 0.4 m/s, the hull
glid on for 1.35 m, and a path that counted nothing put every drum so far
wrong. A gap longer than `BRIDGE_S` is not bridged. The path says how much of
it was blind, because what was read across a hole is no measurement.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, fields

# The flow node publishes every accepted interval, 20 to 90 per second when
# the floor is tracked; 0.3 s without one is a refusal, not a slow frame.
HOLE_S = 0.3
# The gaps of 8 flights over the mat, simulated: up to 5.2 s the two speeds beside a gap give the way across it to within 0.19 m, where
# as much as 1.35 m was lost (measured-bars 181). Longer ones were never seen on the move.
BRIDGE_S = 6.0
# The board's ATTITUDE comes at 50 Hz or more: two headings further apart than
# this do not say what the heading was between them.
HEADING_GAP_S = 0.1
# A capture newer than the newest heading by up to this takes that heading
# (ATTITUDE crosses the link in about 10 ms; a frame is 20 to 50 ms old).
HEADING_AHEAD_S = 0.05


def _bracket(history, t, gap_s, ahead_s):
    """(a, b, f) around t in a time-ordered [(t, ...)] history, or None: the
    samples on both sides at most gap_s apart (or the newest, when t is at most
    ahead_s past it, as (newest, newest, 0))."""
    if not history or not math.isfinite(t):
        return None
    if t >= history[-1][0]:
        return (history[-1], history[-1], 0.0) if t - history[-1][0] <= ahead_s else None
    if t < history[0][0]:
        return None
    lo, hi = 0, len(history) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if history[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    a, b = history[lo], history[hi]
    if b[0] - a[0] > gap_s:
        return None
    return a, b, ((t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0)


def heading_at(history, t: float, gap_s: float = HEADING_GAP_S,
               ahead_s: float = HEADING_AHEAD_S):
    """Heading (rad) at instant t from [(t, yaw_deg)] in time order, or None.

    Interpolated between the two headings around t, the short way round (359 to
    1 degree passes through 0, not 180). None when they are further apart than
    gap_s, or t is outside them by more than ahead_s: a sample rotated by the
    heading at the wrong instant is a wrong direction, not a rough one.
    """
    br = _bracket(history, t, gap_s, ahead_s)
    if br is None:
        return None
    (_, ya), (_, yb), f = br[0][:2], br[1][:2], br[2]
    d = (yb - ya + 180.0) % 360.0 - 180.0
    return math.radians((ya + f * d) % 360.0)


def rates_at(history, t: float, gap_s: float = HEADING_GAP_S,
             ahead_s: float = HEADING_AHEAD_S):
    """Body rates at instant t from [(t, p, q, r)] (rad/s), as the dict
    `fc.srot_uplink.remove_lever_arm` takes, or None.

    The rate at the frame's own instant, not the newest one (up to 100 ms
    later): at 0.3 rad/s of pitch the 119 mm lens arm is 36 mm/s, so a stale
    rate is a velocity error of that order whenever the rate is changing. A
    flow sample is the mean over its frame interval and is stamped at its
    midpoint; the rate interpolated there is that interval's mean to first order.
    """
    br = _bracket(history, t, gap_s, ahead_s)
    if br is None:
        return None
    a, b, f = br
    p, q, r = (a[k] + f * (b[k] - a[k]) for k in (1, 2, 3))
    return {'roll_rate': p, 'pitch_rate': q, 'yaw_rate': r, 'age_s': 0.0}


class FlowPath:
    def __init__(self, hole_s: float = HOLE_S):
        self.hole_s = float(hole_s)
        self.run = 0                 # counts restarts: two readings compare only within one
        self.reset()

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.length_m = 0.0
        self.seen_s = 0.0
        self.blind_s = 0.0
        self.holes = 0
        self.n = 0
        self._last = None            # (t, vn, ve)
        self._places = deque(maxlen=100)     # (t, x, y): 1 to 5 s, for a picture taken a while ago
        self.run += 1
        self.start_heading_deg = self.heading_deg = math.nan
        self.vx = self.vy = math.nan  # the newest sample, body FRD, m/s

    def add(self, t: float, vx: float, vy: float, yaw_rad: float) -> bool:
        """One accepted sample: capture time (s), body FRD velocity (m/s) at the
        IMU, heading (rad). Returns False for a sample it cannot use."""
        if not all(math.isfinite(v) for v in (t, vx, vy, yaw_rad)):
            return False
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        vn, ve = vx * c - vy * s, vx * s + vy * c
        last = self._last
        if last is not None and t <= last[0]:
            return False             # a repeat or an older sample
        if last is not None:
            dt = t - last[0]
            if dt > self.hole_s:
                self.blind_s += dt
                self.holes += 1
            else:
                self.seen_s += dt
            if dt <= max(self.hole_s, BRIDGE_S):
                # The mean of the two velocities over the interval between them.
                dn = 0.5 * (vn + last[1]) * dt
                de = 0.5 * (ve + last[2]) * dt
                self.x += dn
                self.y += de
                self.length_m += math.hypot(dn, de)
        self._last = (t, vn, ve)
        self._places.append((t, self.x, self.y))
        self.vx, self.vy = vx, vy
        self.heading_deg = math.degrees(yaw_rad) % 360.0
        if self.n == 0:
            self.start_heading_deg = self.heading_deg
        self.n += 1
        return True

    def at(self, t: float):
        """`(x, y)` at capture time `t`, or None when the path was blind then."""
        got = _bracket(self._places, t, self.hole_s, self.hole_s)
        if got is None:
            return None
        a, b, f = got
        return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])

    def summary(self, now: float | None = None) -> dict:
        """The path so far. With `now` (the samples' clock), a gap still open
        counts as blind: no sample is needed to know the camera went quiet."""
        blind, holes = self.blind_s, self.holes
        if now is not None and self._last is not None and now - self._last[0] > self.hole_s:
            blind += now - self._last[0]
            holes += 1
        return {'x_m': self.x, 'y_m': self.y, 'length_m': self.length_m,
                'from_start_m': math.hypot(self.x, self.y),
                'seen_s': self.seen_s, 'blind_s': blind,
                'holes': holes, 'samples': self.n, 'run': self.run,
                'heading_deg': self.heading_deg, 'start_heading_deg': self.start_heading_deg,
                'vx_mps': self.vx, 'vy_mps': self.vy,
                'age_s': math.nan if now is None or self._last is None else now - self._last[0]}


@dataclass(frozen=True)
class Travel:
    """One reading of the path, and what was driven between two of them.

    Built from `FlowPath.summary`, so the verb, the line after a move and the
    mission call say the same numbers. A value nobody measured is NaN.
    """
    x_m: float = math.nan
    y_m: float = math.nan
    length_m: float = math.nan
    blind_s: float = math.nan
    samples: int = 0
    run: int = 0
    heading_deg: float = math.nan
    start_heading_deg: float = math.nan
    held_deg: float = math.nan           # the heading the board holds; NaN while it holds none
    vx_mps: float = math.nan
    vy_mps: float = math.nan
    age_s: float = math.nan
    board_vx_mps: float = math.nan       # the board's own model, from its thrusters
    board_vy_mps: float = math.nan
    board_sigma_mps: float = math.nan

    @classmethod
    def of(cls, summary: dict, board: dict | None = None) -> 'Travel':
        known = {f.name for f in fields(cls)}
        # JSON has no NaN that every reader takes, so the topic sends null for one.
        got = {k: math.nan if v is None else v for k, v in summary.items() if k in known}
        if board:
            got.update(board_vx_mps=board['vx'], board_vy_mps=board['vy'],
                       board_sigma_mps=board['sigma'])
        return cls(**got)

    @property
    def measuring(self) -> bool:
        """The camera is giving a speed now."""
        return self.age_s <= HOLE_S

    def origin(self) -> 'Travel':
        """Where this path started: the last arm or disarm."""
        return Travel(x_m=0.0, y_m=0.0, length_m=0.0, blind_s=0.0, run=self.run,
                      heading_deg=self.start_heading_deg)

    def since(self, mark: 'Travel') -> 'Leg | None':
        """Driven since `mark`, along and across the heading held at it. None
        when the path restarted in between: the two do not share an origin.

        The bow swings some 10 degrees about the heading held, and a leg goes along the
        latter: read off the bow, a straight 3.7 m was reported as 0.75 m to the side."""
        if self.run != mark.run or not self.samples:
            return None
        dn, de, h = self.x_m - mark.x_m, self.y_m - mark.y_m, math.radians(
            mark.held_deg if math.isfinite(mark.held_deg) else mark.heading_deg)
        return Leg(forward_m=dn * math.cos(h) + de * math.sin(h),
                   right_m=de * math.cos(h) - dn * math.sin(h),
                   distance_m=math.hypot(dn, de), length_m=self.length_m - mark.length_m,
                   blind_s=max(0.0, self.blind_s - mark.blind_s))


@dataclass(frozen=True)
class Leg:
    forward_m: float
    right_m: float
    distance_m: float        # straight line, what a tape reads
    length_m: float          # along the path driven
    blind_s: float

    def __str__(self) -> str:
        seen = (f'blind {self.blind_s:.1f} s, not all of it measured' if self.blind_s >= 0.05
                else 'seen throughout')
        return (f'{self.forward_m:+.2f} m forward, {self.right_m:+.2f} m right '
                f'({self.distance_m:.2f} m straight, {self.length_m:.2f} m driven, {seen})')
