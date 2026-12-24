"""The hull's speed over any floor, in any light: what stays still while the light moves.

Sunlight on a floor is brighter than anything drawn on it, but it forgets itself in about 25 ms.
The floor does not. So pictures are compared only with pictures taken at least `APART_S` later, many
pairs at once, and for every speed the hull could have the pairs are laid over each other as that speed
would carry them. Light is new in each pair and averages away; the floor adds up at one speed. Nothing
is assumed about the floor: tiles, creases, grain and cloth are all only a pattern that stays
(measured-bars §164). A repeating floor cannot give a speed one tile off either, because the pairs are
of many ages and a wrong speed is a different part of a tile off in each.

Each picture is first turned level, to one heading and one height, with the board's attitude and depth,
so what is left is a shift.

`Speed.doubt` is the best wrong speed's score as a part of the best one's, across and along the
direction known best. It is near 1 when nothing on the floor stays still, and that is the answer then. A
floor with lines one way only gives the speed across them, and the doubt along them is 1.
"""
import math
from collections import deque
from typing import NamedTuple, Optional

import cv2
import numpy as np
from scipy import fft

WIDE = 320                      # give it pictures about this wide: a 1 cm line 1.4 m off is 2 px
PAD_W, PAD_H = 384, 240         # with room for the shift, so nothing wraps round
FINE_PX = 3.0                   # detail finer than this blur is kept, coarser is the light's
BRIGHTEST = 0.05                # and no detail counts for more than this
APART_S, WINDOW_S = 0.04, 0.16  # the youngest and the oldest pair
LEAST, SLOW_S = 6, 0.3          # pictures, and how far back to go for them
# Between the pictures taken, in turn. Uneven, or a floor that repeats every 25 mm looks the same to all the
# pairs at one tile a gap; and few, because each picture costs time.
GAPS_S = (0.016, 0.016, 0.025)
FASTEST = 0.9                   # heights a second, each way: 0.8 m/s at 0.9 m
BAND = (0.01, 0.35)             # cycles a pixel
NEAR_PX = 6.0                   # over the whole window: a speed nearer than this is the same one
_KY, _KX = np.meshgrid(np.fft.fftfreq(PAD_H), np.fft.rfftfreq(PAD_W), indexing='ij')
_KR = np.hypot(_KX, _KY)
_RING = np.minimum((_KR * 64).astype(int), 40)
_ON = (_KR >= BAND[0]) & (_KR <= BAND[1])


class Speed(NamedTuple):
    x: float                    # heights a second, along the picture's x and y at the newest picture
    y: float
    t0: float                   # over these pictures
    t: float
    across: tuple               # the direction known best (unit, picture x and y)
    doubt: tuple                # across it, and along it


class StillFloor:
    def __init__(self, k):
        """`k`: 3x3 of the pinhole camera that the pictures given to `add` are from."""
        self._back, self.f, self._taper = np.linalg.inv(np.asarray(k, float)), float(k[0][0]), None
        self._kept = deque()    # (time, small picture, 3x3 to level, yaw, height, spectrum)
        self._yaw, self._due, self._taken = None, -math.inf, 0

    def wants(self, t: float) -> bool:
        """Whether a picture taken at `t` is one to `add`. Ask once for each picture."""
        if self._due - max(GAPS_S) <= t < self._due - 2e-3:
            return False
        self._due, self._taken = t + GAPS_S[self._taken % len(GAPS_S)], self._taken + 1
        return True

    def add(self, picture, t: float, level, yaw: float, height: float) -> None:
        """One picture. `level`: 3x3 from dive_floor.level(homography=True); `yaw`: rad, clockwise;
        `height`: above the floor, m, right to a few percent (only its change matters)."""
        if self._taper is None or self._taper.shape != picture.shape:
            self._taper = np.sqrt(cv2.createHanningWindow(picture.shape[::-1], cv2.CV_32F))
            self._kept.clear()
        fine = np.log(picture.astype(np.float32) + 4.0)
        fine -= cv2.GaussianBlur(fine, (0, 0), FINE_PX)
        if self._kept and t <= self._kept[-1][0]:
            self._kept.clear()                      # the clock stepped back
        # A slow camera gets a longer look instead of too few pairs.
        while self._kept and t - self._kept[0][0] > (WINDOW_S if len(self._kept) >= LEAST else SLOW_S) + 1e-3:
            self._kept.popleft()
        if self._yaw is None or abs(math.remainder(yaw - self._yaw, 2 * math.pi)) > 0.12 or not self._kept:
            self._yaw, self._high = yaw, height
            self._kept = deque((*one[:5], self._spectrum(*one[1:5])) for one in self._kept)
        one = np.clip(fine, -BRIGHTEST, BRIGHTEST) * self._taper, np.asarray(level) @ self._back, yaw, height
        self._kept.append((t, *one, self._spectrum(*one)))

    def _spectrum(self, small, level, yaw, height):
        turn, big = math.remainder(yaw - self._yaw, 2 * math.pi), self.f * height / self._high
        c, s = big * math.cos(turn), big * math.sin(turn)
        to = np.array([[c, -s, PAD_W / 2], [s, c, PAD_H / 2], [0, 0, 1]]) @ level
        return fft.rfft2(cv2.warpPerspective(small, to, (PAD_W, PAD_H), flags=cv2.INTER_LINEAR))

    def read(self) -> Optional[Speed]:
        """The speed over the pictures kept, or None with too few of them."""
        if len(self._kept) < LEAST - 1 or self._kept[-1][0] - self._kept[0][0] < 0.8 * WINDOW_S:
            return None
        t = np.array([one[0] for one in self._kept])
        f = [one[5] for one in self._kept]
        power = np.mean([u.real ** 2 + u.imag ** 2 for u in f], axis=0)
        ring = np.bincount(_RING.ravel(), power.ravel(), 41) / np.maximum(np.bincount(_RING.ravel(), minlength=41), 1)
        weigh = np.where(_ON, 1.0 / (ring[_RING] + 1e-9), 0.0).astype(np.float32)
        sums = {}
        for a in range(len(t)):
            for b in range(a + 1, len(t)):
                old = t[b] - t[a]
                if old >= APART_S:
                    n = round(old * 250.0)               # pairs within 4 ms of one age are one
                    if n in sums:
                        sums[n][0] += f[b] * np.conj(f[a])
                        sums[n][1].append(old)
                    else:
                        sums[n] = [f[b] * np.conj(f[a]), [old]]
        layers = [(float(np.mean(old)), np.roll(fft.irfft2(s * weigh, (PAD_H, PAD_W)), (PAD_H // 2, PAD_W // 2), (0, 1)).astype(np.float32))
                  for s, old in sums.values()]

        def score(vx, vy, how=cv2.INTER_LINEAR):
            return sum(cv2.remap(c, (vx * q + PAD_W // 2).astype(np.float32), (vy * q + PAD_H // 2).astype(np.float32),
                                 how) for q, c in layers)
        far = FASTEST * self.f
        every = np.arange(-far, far + 1, 0.8 / np.ptp(t))
        gx, gy = np.meshgrid(every, every)
        s = score(gx, gy)
        y, x = np.unravel_index(int(np.argmax(s)), s.shape)
        v, top = np.array([gx[y, x], gy[y, x]]), max(float(s[y, x]), 1e-9)
        rough = s, v.copy()
        for fine in (0.25, 0.06):
            q = np.arange(-4, 5) * fine * 0.8 / np.ptp(t)
            ax, ay = np.meshgrid(v[0] + q, v[1] + q)
            s = score(ax, ay, cv2.INTER_LANCZOS4)      # linear would pull it to whole pixels
            y, x = np.unravel_index(int(np.argmax(s)), s.shape)
            v = np.array([ax[y, x], ay[y, x]])
        e = 1.5 / np.ptp(t)
        c = score(*np.meshgrid(v[0] + np.array([-e, 0, e]), v[1] + np.array([-e, 0, e])), cv2.INTER_LANCZOS4) / top
        bend = -np.array([[c[1, 0] + c[1, 2] - 2 * c[1, 1], (c[2, 2] + c[0, 0] - c[0, 2] - c[2, 0]) / 4],
                          [0, c[0, 1] + c[2, 1] - 2 * c[1, 1]]]) / e ** 2
        bend[1, 0] = bend[0, 1]
        way = np.linalg.eigh(bend)[1][:, 1]
        s, was = rough
        ax, ay = gx - was[0], gy - was[1]
        doubt = tuple(float(s[np.abs(ax * a + ay * b) > NEAR_PX / np.ptp(t)].max()) / top for a, b in (way, (-way[1], way[0])))
        turn = math.remainder(self._kept[-1][3] - self._yaw, 2 * math.pi)
        back = np.array([[math.cos(turn), math.sin(turn)], [-math.sin(turn), math.cos(turn)]])
        vx, vy = back @ v / self.f
        return Speed(float(vx), float(vy), float(t[0]), float(t[-1]), tuple(back @ way), doubt)
