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

It never bridges a gap it did not see. Two samples further apart than `hole_s`
are not integrated: the time between them is counted as blind, and the path
says how much of it was blind, because a distance with a hole in it is a lower
bound and not a measurement.
"""
from __future__ import annotations

import math

# The flow node publishes every accepted interval, 20 to 90 per second when
# the floor is tracked; 0.3 s without one is a refusal, not a slow frame.
HOLE_S = 0.3


class FlowPath:
    def __init__(self, hole_s: float = HOLE_S):
        self.hole_s = float(hole_s)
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
                # The mean of the two velocities over the interval between them.
                dn = 0.5 * (vn + last[1]) * dt
                de = 0.5 * (ve + last[2]) * dt
                self.x += dn
                self.y += de
                self.length_m += math.hypot(dn, de)
                self.seen_s += dt
        self._last = (t, vn, ve)
        self.n += 1
        return True

    def summary(self) -> dict:
        return {'x_m': self.x, 'y_m': self.y, 'length_m': self.length_m,
                'from_start_m': math.hypot(self.x, self.y),
                'seen_s': self.seen_s, 'blind_s': self.blind_s,
                'holes': self.holes, 'samples': self.n}
