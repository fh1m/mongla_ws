"""How much of the hull's turning the gyro correction really takes out of the picture.

The gains that do it belong to the mount, and the shipped ones were fitted on a bench rig. A
speed sample from a turning hull is only as good as they are, so until something vouches for
them the whole turn counts as error (`_model_variance`), and a measured leg is lost to it.

The hull vouches itself: it rocks. What the correction leaves in a sample follows the gyro,
with the share left as the slope, whatever the height; travel does not follow it. Each second
is fitted about its own mean, so steady travel says nothing. Travel that does go with the
rocking (waves) adds to the slope, which claims less, never more.
"""
from collections import deque

import numpy as np

PIECE_S = 1.0          # fitted about its own mean
GAP_S = 0.25           # a piece with a longer silence in it is dropped
PIECES = 60            # the newest, a minute of rocking
ENOUGH = 6             # pieces before anything is said
ROCKING = 0.005        # rad/s, rms about the mean: over three times the gyro's noise at rest (§12)


class TurnWitness:
    """One axis: the turn left in the picture against the gyro's turn, both rad/s."""

    def __init__(self):
        self._now = []
        self._pieces = deque(maxlen=PIECES)       # (sum of rate * left, sum of rate^2)

    def see(self, t: float, rate: float, left: float) -> None:
        if self._now and not 0.0 < t - self._now[-1][0] <= GAP_S:
            self._now.clear()
        self._now.append((t, rate, left))
        if t - self._now[0][0] < PIECE_S:
            return
        _, r, e = np.array(self._now).T
        self._now.clear()
        r, e = r - r.mean(), e - e.mean()
        if r.std() >= ROCKING:
            self._pieces.append((float(r @ e), float(r @ r)))

    def left(self):
        """(share of the turn left in, its 1 sigma), or None before there is enough."""
        n = len(self._pieces)
        if n < ENOUGH:
            return None
        xy, xx = np.array(self._pieces).T
        share = xy.sum() / xx.sum()
        # Leave each second out in turn: samples inside one are not independent.
        without = (xy.sum() - xy) / (xx.sum() - xx)
        return float(share), float(np.sqrt((n - 1) / n * ((without - without.mean()) ** 2).sum()))

    def residual(self, floor: float) -> float:
        """The share to count as error: 1.0 until known, never below `floor`."""
        got = self.left()
        return 1.0 if got is None else min(1.0, max(floor, abs(got[0]) + 2.0 * got[1]))
