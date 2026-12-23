"""Where the downward lens sits from the point the hull turns about, from its turns.

In a turn in place the lens rides a circle: at the body rate r it moves at
r x offset, sideways for an offset ahead and backwards for one to the right. A
current moves the whole hull too, but it keeps its direction on the earth while
the lens's circle turns with the hull, so over a good part of a turn the two come
apart. Each turn has its own current; the offset is the one thing they share, so
the turns of a whole mission add up.

What it measures is the offset from the TURNING point, which is the one a held turn
needs (the board's MOVE_HOLD_XY 2). `frames.yaml` states the offset from the IMU; where
the hull turns about the IMU the two are one number.

The sigma comes from the fit's own misses: it says how noisy the turns were, not
whether the answer is right. A floor height that is wrong scales the answer, a
current that changes within a turn bends it. The check is a tape.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# The answer is said only when it is within 1 cm 19 times in 20: two equal axes put
# 95 % inside 2.45 sigma (measured-bars 148 checks that the sigma is honest).
MAX_SIGMA_M = 0.01 / 2.45
# Before and after the turn proper the board may brake or hold a point, which stops the
# current this fit takes as steady, and a camera speed averaged over a sudden start lags the
# rate: only the stretch above this share of the top rate is used (measured-bars 148).
TURNING_SHARE = 0.5
BASELINE_S = 0.12            # the control flow's window: samples closer than this share noise


@dataclass(frozen=True)
class CameraArm:
    ahead_m: float
    right_m: float
    sigma_m: float
    turns: int
    turned_deg: float

    @property
    def sure(self) -> bool:
        return self.sigma_m <= MAX_SIGMA_M

    def __str__(self) -> str:
        where = f'{self.turned_deg:.0f} degrees in {self.turns} turn(s)'
        if not self.sure:
            return f'not measured yet after {where} (sd {100 * self.sigma_m:.1f} cm)'
        return (f'lens {100 * self.ahead_m:+.1f} cm ahead, {100 * self.right_m:+.1f} cm right of the '
                f'turning point (sd {100 * self.sigma_m:.1f} cm, {where})')


class ArmFit:
    def __init__(self):
        self._info = np.zeros((2, 2))
        self._rhs = np.zeros(2)
        self._sq = 0.0               # what the turns leave once each one's current is out
        self._dof = 0.0
        self.turns = 0
        self.turned_deg = 0.0

    def add_turn(self, samples, down_m: float = 0.0) -> bool:
        """One turn, as [(t, vx, vy, yaw_rad, p, q, r)]: the lens's velocity as flow
        gives it (body FRD, nothing removed), with the heading and body rates at that
        instant. `down_m` is how far the lens is under the hull's centre, which a
        pitch or roll swings. False when there is too little to use."""
        s = np.array([row for row in samples if all(math.isfinite(v) for v in row)],
                     float).reshape(-1, 7)
        if len(s) < 4 or not s[:, 6].any():
            return False
        s = s[np.argsort(s[:, 0])]
        rate = np.abs(s[:, 6])
        turning = np.flatnonzero(rate >= TURNING_SHARE * rate.max())
        s = s[turning[0]:turning[-1] + 1]
        t, vx, vy, yaw, p, q, r = s.T
        # Overlapping windows repeat each other: count one sample per window.
        gap = float(np.median(np.diff(t))) if len(s) > 1 else BASELINE_S
        share = 1.0 / max(1.0, BASELINE_S / max(1e-3, gap))
        if len(s) < 4 or 2 * len(s) * share <= 4:
            return False
        c, k, zero = np.cos(yaw), np.sin(yaw), np.zeros_like(r)
        arm = np.vstack([np.column_stack([zero, -r]), np.column_stack([r, zero])])
        current = np.vstack([np.column_stack([c, k]), np.column_stack([-k, c])])
        seen = np.concatenate([vx - q * down_m, vy + p * down_m])
        # `current` has orthogonal columns of length sqrt(n): take its part out of both.
        n = len(s)
        arm = arm - current @ (current.T @ arm) / n
        seen = seen - current @ (current.T @ seen) / n
        self._info += share * arm.T @ arm
        self._rhs += share * arm.T @ seen
        self._sq += share * float(seen @ seen)
        self._dof += 2 * n * share - 2
        self.turns += 1
        self.turned_deg += math.degrees(float(np.ptp(np.unwrap(yaw))))
        return True

    def result(self) -> CameraArm | None:
        """The offset from every turn so far, or None with nothing to tell it by."""
        if self._dof <= 2 or np.linalg.det(self._info) < 1e-12:
            return None
        arm = np.linalg.solve(self._info, self._rhs)
        var = max(0.0, self._sq - float(arm @ self._rhs)) / (self._dof - 2)
        sigma = math.sqrt(var * float(np.max(np.diag(np.linalg.inv(self._info)))))
        return CameraArm(float(arm[0]), float(arm[1]), sigma, self.turns, self.turned_deg)
