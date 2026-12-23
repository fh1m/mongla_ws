"""Whether the picture itself bears out the shift the tracker says.

A second reading of the floor (whole_picture.py) can catch the tracker following light, but
only where the floor's grain is stronger than the camera's noise. This check needs no grain.
It carries an earlier picture along by what the tracker says and compares it with the new one:

  - nearly nothing is left over: nothing in the picture moves another way, and the tracker
    is believed. That is every floor in even light, faint and noisy ones included;
  - something is left over: light moves, or the hull's own shadow does. Then some of the
    floor must still be seen: patches that match after `BENT_S` and moved as one body.
    Light bends out of shape in that time, and its patches do not agree.

With neither, nothing in the picture is known to be the floor (measured-bars §158).
"""
from collections import deque

import cv2
import numpy as np

SPAN_S = 0.42          # how far back a picture is compared, at most
STEP_S = 0.06          # and how often one is kept
BENT_S = 0.35          # patches of light still match over less than this, and prove nothing
GAP_S = 0.25           # a tracker silent this long says nothing about the time between
SEEN_SHARE = 0.3       # of an earlier picture that is still in this one, or a later one is used
LEFT_OVER = 0.10       # of the mean brightness: even light leaves less, moving light more
PATCH_PX = 40          # at 640 wide
REACH_PX = 4           # a patch is looked for this far round its place: tilt, height
TEXTURE = 3.0          # grey levels a patch must vary by to be looked for
MATCH = 0.8            # correlation of a patch that is still the same
TOGETHER_PX = 1.0      # patches of one body fit one shift, turn and scale within this
PATCHES = 6            # and there are at least this many
BEND_MAX = 0.2         # the turn (rad) or change of scale left for the fit


def _together(at, moved) -> int:
    """How many patches at `at` (px from the middle) `moved` (px) by one shift, turn and scale."""
    n = len(at)
    if n < 3:
        return n
    x, y = at[:, 0], at[:, 1]
    one, none = np.ones(n), np.zeros(n)
    rows = np.stack([np.stack([one, none, x, -y], 1), np.stack([none, one, y, x], 1)], 1)
    most = 0
    # Every pair when there are few, a spread of them when there are many.
    i, j = np.triu_indices(n, 1)
    for k in np.unique(np.linspace(0, len(i) - 1, 200).astype(int)):
        a, b = i[k], j[k]
        dx, dy = at[b] - at[a]
        far = dx * dx + dy * dy
        ex, ey = moved[b] - moved[a]
        scale, turn = (dx * ex + dy * ey) / far, (dx * ey - dy * ex) / far
        if abs(scale) > BEND_MAX or abs(turn) > BEND_MAX:
            continue
        shift = moved[a] - (scale * at[a] + turn * np.array((-at[a][1], at[a][0])))
        fit = rows @ np.array((*shift, scale, turn))
        most = max(most, int((np.hypot(*(fit - moved).T) <= TOGETHER_PX).sum()))
    return most


class LightWitness:
    """Keeps the last pictures and the tracker's shifts between them."""

    def __init__(self):
        self._kept = deque()         # (time, the picture, a little blurred)
        self._said = deque()         # (time in the window's middle, px/s, px/s)
        self.left_over = self.patches = None      # of the last check, for the log and the study

    def _shift(self, t0, t):
        times = [s[0] for s in self._said]
        inside = np.linspace(t0, t, 9)
        return [float(np.mean(np.interp(inside, times, [s[k] for s in self._said]))) * (t - t0) for k in (1, 2)]

    def see(self, gray, t: float) -> None:
        """Take the raw frame at `t`: call it with every one."""
        if self._kept and (gray.shape != self._kept[-1][1].shape or t < self._kept[-1][0]):
            self._kept.clear()
            self._said.clear()
        self._newest = (t, cv2.GaussianBlur(gray, (0, 0), 1.5))
        while self._kept and t - self._kept[0][0] > SPAN_S:
            self._kept.popleft()
        if not self._kept or t - self._kept[-1][0] >= STEP_S:
            self._kept.append(self._newest)

    def bears_out(self, flow, dt: float, turn=None, about=None) -> bool:
        """Whether the pictures agree with the tracker's `flow` (raw px over the last `dt` s, up
        to the frame last seen). `turn(t0, t)` is the picture's turn by the gyro, rad, x
        toward y, round the pixel `about`."""
        t, now = self._newest
        middle = t - dt / 2.0
        if self._said and not 0.0 <= middle - self._said[-1][0] <= GAP_S:
            self._said.clear()
        self._said.append((middle, flow[0] / dt, flow[1] / dt))
        while self._said[0][0] < t - 2 * SPAN_S:
            self._said.popleft()
        since = self._said[0][0] - 0.6 * dt         # a little: the first window began here
        for t0, before in self._kept:
            if since <= t0 <= t - STEP_S:
                verdict = self._compare(before, now, self._shift(t0, t), t - t0 >= BENT_S,
                                        (turn(t0, t) or 0.0) if turn is not None else 0.0, about)
                if verdict is not None:
                    return verdict
        self.left_over = self.patches = None
        return False

    def _compare(self, before, now, shift, bent, turn, about):
        """The verdict, or None when too little of `before` is still in the picture. `bent`
        is whether light has had the time to bend since."""
        h, w = now.shape
        x, y = about if about is not None else ((w - 1) / 2.0, (h - 1) / 2.0)
        c, s = np.cos(turn), np.sin(turn)
        carry = np.float32([[c, -s, x - c * x + s * y + shift[0]], [s, c, y - s * x - c * y + shift[1]]])
        seen = cv2.warpAffine(np.full_like(before, 255), carry, (w, h), flags=cv2.INTER_NEAREST)
        small = (w // 4, h // 4)
        inside = cv2.resize(seen, small, interpolation=cv2.INTER_AREA) == 255
        if inside.mean() < SEEN_SHARE:
            return None
        carried = cv2.warpAffine(before, carry, (w, h), flags=cv2.INTER_LINEAR)
        a = cv2.resize(carried, small, interpolation=cv2.INTER_AREA)[inside].astype(np.float32)
        b = cv2.resize(now, small, interpolation=cv2.INTER_AREA)[inside].astype(np.float32)
        mean, self.patches = max(float(b.mean()), 4.0), None
        self.left_over = float((a * (mean / max(float(a.mean()), 4.0)) - b).std()) / mean
        if self.left_over <= LEFT_OVER:
            return True
        if not bent:
            return False
        size, at, moved = round(PATCH_PX * w / 640.0), [], []
        for top in range(REACH_PX, h - size - REACH_PX + 1, size):
            for left in range(REACH_PX, w - size - REACH_PX + 1, size):
                patch = carried[top:top + size, left:left + size]
                if not seen[top:top + size:size - 1, left:left + size:size - 1].all() or patch.std() < TEXTURE:
                    continue
                near = now[top - REACH_PX:top + size + REACH_PX, left - REACH_PX:left + size + REACH_PX]
                _, best, _, (px, py) = cv2.minMaxLoc(cv2.matchTemplate(near, patch, cv2.TM_CCOEFF_NORMED))
                if best > MATCH:
                    at.append((left + size / 2 - x, top + size / 2 - y))
                    moved.append((px - REACH_PX, py - REACH_PX))
        self.patches = _together(np.array(at, float).reshape(-1, 2), np.array(moved, float).reshape(-1, 2))
        return self.patches >= PATCHES
