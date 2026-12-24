"""How deep the floor is, from the pictures of a dive, over any floor and in any light.

A picture taken deeper shows the floor larger, by an amount that depends only on how far the floor is.
So for each depth tried, every picture of the dive is levelled, scaled and moved to the
place the hull had gone to (`still_floor.py` says the speed), and laid over all those taken at another
depth. At the true depth the floor adds up; at any other its edges miss each other. Sunlight is new in
each picture and adds up nowhere. Nothing about the floor is assumed, and no typed depth is used
(measured-bars §164).

Each picture is moved once, for each depth, and added to a running sum, so its cost does not grow with
the dive. Hovering adds nothing and soon costs nothing.
"""
import math
from collections import deque
from typing import NamedTuple, Optional

import cv2
import numpy as np
from scipy import fft

from .still_floor import BRIGHTEST, FINE_PX, PAD_H, PAD_W

# The heights tried, m, above the floor where the first picture was: even steps of what a picture shows.
HEIGHTS = 1.0 / np.linspace(1 / 6.0, 1 / 0.7, 16)
AFRESH_M = 2.0          # up or down from there, and it all begins again
EVERY_S = 0.19          # between pictures
STEP_M, APART = 0.05, 2     # pictures are kept by depth in steps, and compared this many steps apart or more
ENOUGH = 5              # pictures at one step of depth; more say nothing new
GAP_S = 0.35            # with no speed for longer than this the place is lost, and the pictures before it with it
# The place wanders as the speed's errors add up, by this much along one axis (heights squared a second:
# 0.6 cm after a second at 1.4 m; five flights gave 1.6e-6 to 15e-6). So the finer the detail, the sooner
# it says nothing.
WANDER = 6e-6
# A picture counts for less the further the hull has gone sideways since, in heights: they share less floor,
# and a floor that slopes along the way looks like a dive (sea floor that fell 0.8 m in 5 m read 50 % too far).
FORGET, KEEP = 0.3, 1.0     # and so does what was said: it is another floor by then
LEAST = 40              # pairs, before anything is said
DRIFT_M = 0.03          # the depth sensor's slow error over a dive (measured-bars 140)
BAND = 0.01, 0.48        # cycles a pixel: all a picture can hold. A floor whose detail was cut off could not win
PARTS = 5               # the error is how far the answer moves with each part of the dive left out

_KY, _KX = np.fft.fftfreq(PAD_H)[:, None], np.fft.rfftfreq(PAD_W)[None]
_KR = np.hypot(_KX, _KY)
_ON = np.flatnonzero((_KR >= BAND[0]) & (_KR <= BAND[1]))
_RING = (_KR.ravel()[_ON] * 64).astype(int)
_FINE = 0.5 * (2 * np.pi * _KR.ravel()[_ON]) ** 2
_IN_RING = np.maximum(np.bincount(_RING), 1)


class Floor(NamedTuple):
    depth_m: float
    sigma_m: float
    pairs: int


class DiveDepth:
    def __init__(self, k):
        """`k`: 3x3 of the pinhole camera the pictures given to `add` are from."""
        self._back, self._f, self._taper = np.linalg.inv(np.asarray(k, float)), float(k[0][0]), None
        self._wait, self._last = deque(maxlen=16), -math.inf
        self._afresh()

    def _afresh(self) -> None:
        self._top = None                    # how deep the first picture was
        self._score, self._pairs, self._seen, self._told = np.zeros((PARTS, len(HEIGHTS))), np.zeros(PARTS), 0, 0.0
        self._gone = self._apart = 0.0      # heights gone sideways; the pairs' depths apart, squared, summed
        self.lost()

    def lost(self) -> None:
        """The place or the heading is no longer known: later pictures do not compare with earlier ones."""
        self._sums, self._held, self._was = {}, {}, None      # by step of depth; the last speed

    def add(self, picture, t: float, level, yaw: float, deep: float) -> None:
        """One picture. `level`, `yaw` as for `StillFloor.add`; `deep`: the lens under the water, m."""
        if 0.0 <= t - self._last < EVERY_S or self._held.get(int(deep / STEP_M), 0) >= ENOUGH:
            return
        if self._top is not None and abs(deep - self._top) > AFRESH_M:
            self._afresh()
        self._last = t
        self._wait.append((t, picture, np.asarray(level) @ self._back, yaw, deep))

    def went(self, t: float, x: float, y: float, yaw: float, deep: float) -> None:
        """The speed at `t`, heights a second along the picture's x and y as `StillFloor` tells it."""
        v = np.array([math.cos(yaw) * x - math.sin(yaw) * y, math.sin(yaw) * x + math.cos(yaw) * y])
        now = t, v, v * deep
        was = self._was
        if was is None or not 0.0 < t - was[0] <= GAP_S:
            self.lost()
            self._way = np.zeros((2, 2))        # the integrals of v and of v * deep: a height is floor - deep
        else:
            while self._wait and self._wait[0][0] <= t:
                one = self._wait.popleft()
                if one[0] >= was[0]:
                    part = (one[0] - was[0]) / (t - was[0])
                    self._lay(one, self._way + (one[0] - was[0]) * np.array(
                        [a + part / 2 * (b - a) for a, b in zip(was[1:], now[1:])]))
            self._way = self._way + (t - was[0]) / 2 * np.array([a + b for a, b in zip(was[1:], now[1:])])
            self._gone += math.hypot(*(was[1] + v)) / 2 * (t - was[0])
        self._was = now

    def _fade(self, then, now):
        """What a sum made at `then` still counts for, whole and for each detail; each a (time, way gone)."""
        much = math.exp((then[1] - now[1]) / FORGET)
        return much, (much * np.exp((then[0] - now[0]) * WANDER * self._f ** 2 * _FINE)).astype(np.float32)

    def _lay(self, one, way) -> None:
        t, picture, level, yaw, deep = one
        if self._taper is None or self._taper.shape != picture.shape:
            self._taper = np.sqrt(cv2.createHanningWindow(picture.shape[::-1], cv2.CV_32F))
        fine = np.log(picture.astype(np.float32) + 4.0)
        fine = np.clip(fine - cv2.GaussianBlur(fine, (0, 0), FINE_PX), -BRIGHTEST, BRIGHTEST) * self._taper
        step, laid, even = int(deep / STEP_M), np.zeros((len(HEIGHTS), len(_ON)), np.complex64), None
        if self._top is None:
            self._top = deep
        for n, high in enumerate(HEIGHTS):
            floor, part = self._top + high, 1.0 + (self._top - deep) / high     # of that height, the height now
            if floor - deep < 0.2:
                continue
            big = self._f * part
            c, s = big * math.cos(yaw), big * math.sin(yaw)
            f = fft.rfft2(cv2.warpPerspective(
                fine, np.array([[c, -s, PAD_W / 2], [s, c, PAD_H / 2], [0, 0, 1]]) @ level, (PAD_W, PAD_H)))
            if even is None:            # every size of detail counts the same
                g = f.ravel()[_ON]
                even = (1.0 / np.sqrt(np.bincount(_RING, g.real ** 2 + g.imag ** 2) / _IN_RING + 1e-9))[_RING].astype(np.float32)
            x, y = (way[0] * floor - way[1]) * self._f / high
            f *= np.exp(2j * np.pi * _KY * y).astype(np.complex64)
            f *= np.exp(2j * np.pi * _KX * x).astype(np.complex64)
            laid[n] = f.ravel()[_ON] * even / part     # a picture drawn small matches less, and not for being wrong
        now, part, told = (t, self._gone), self._seen // 3 % PARTS, math.exp((self._told - self._gone) / KEEP)
        self._score, self._pairs, self._apart, self._told = self._score * told, self._pairs * told, self._apart * told, self._gone
        for at, (w, a, then) in self._sums.items():
            if abs(at - step) >= APART:
                much, old = self._fade(then, now)
                self._score[part] += np.einsum('ij,ij,j->i', a.real, laid.real, old) + np.einsum('ij,ij,j->i', a.imag, laid.imag, old)
                self._pairs[part] += w * much
                self._apart += w * much * ((at + 0.5) * STEP_M - deep) ** 2
        w, a, then = self._sums.get(step, (0.0, 0.0, now))
        much, old = self._fade(then, now)
        self._sums[step] = w * much + 1.0, a * old + laid, now
        self._deep = deep
        self._held[step] = self._held.get(step, 0) + 1
        self._seen += 1

    def floor(self) -> Optional[Floor]:
        """The floor's depth under the water, or None while the dive does not say."""
        if self._pairs.sum() < LEAST:
            return None
        whole = _peak(self._score.sum(0))
        less = [_peak(self._score.sum(0) - one) for one in self._score]
        if whole is None or None in less:
            return None
        less = np.array(less)
        sigma = math.sqrt((PARTS - 1) / PARTS * float(((less - less.mean()) ** 2).sum())) / whole ** 2
        # The slow error of the depth sensor stretches the whole dive, and the height with it. An even dive is
        # the root of 6 longer than its pairs are apart.
        dive = math.sqrt(6.0 * self._apart / self._pairs.sum())
        floor = self._top + 1.0 / whole
        return Floor(floor, math.hypot(sigma, (floor - self._deep) * DRIFT_M / dive), int(self._pairs.sum()))


def _peak(score) -> Optional[float]:
    """Where the score is highest (1/m), or None at an end."""
    k = int(np.argmax(score))
    if not 0 < k < len(score) - 1 or score[k] <= 0.0:
        return None
    a, b, c = score[k - 1:k + 2]
    step = 1 / HEIGHTS[1] - 1 / HEIGHTS[0]
    return 1 / HEIGHTS[k] + step * 0.5 * (a - c) / (a - 2 * b + c)
