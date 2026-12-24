"""The hull's speed over any floor, in any light: what stays still while the light moves.

Sunlight on a floor is brighter than anything drawn on it, but it forgets itself in about 25 ms.
The floor does not. So pictures are compared only with pictures taken at least `APART_S` later, many
pairs at once, and for every speed the hull could have the pairs are laid over each other as that speed
would carry them. Light is new in each pair and averages away; the floor adds up at one speed. Waves that
all run one way carry their light along with them for a while, and that adds up too, but it fades with the
pair's age and the floor does not: a speed counts for what the weaker of the young and the old pairs give it. Nothing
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
BLANK = 1e-4                    # no detail at all: one grey level in a hundred pixels is ten times this
APART_S, WINDOW_S = 0.04, 0.16  # the youngest and the oldest pair
LEAST, SLOW_S = 6, 0.3          # pictures, and how far back to go for them
# Between the pictures taken, in turn. Uneven, or a floor that repeats every 25 mm looks the same to all the
# pairs at one tile a gap; and few, because each picture costs time.
GAPS_S = (0.016, 0.016, 0.025)
# A speed is told when the hull could have come to it since the last one told: a floor that repeats matches
# nearly as well one tile off, but that is 15 cm/s or more away. Twelve flights changed speed by under 1.2 m/s2,
# but for one kick at the surface.
REACH, SPARE = 1.2, 0.03        # m/s2, and m/s for the two readings' own errors
HELD = 0.92                     # the most doubt it is told with
# With none told lately it must be under SURE, AGREE times over, each time nearly what it was before.
SURE, AGREE = 0.85, 2
TWICE = 0.05                    # heights a second
# The best rival that has no twin as far to the other side, as a part of the best. A floor that repeats has its
# rivals in pairs (0.5 and under); light over a faint floor is one, on one side (0.5 and over). With these four
# none of 128 films of moving light, faint grain and mosaic had a wrong speed told; half of them chose the numbers.
ALONE = 0.55
# The old pairs' match as a part of the young ones'. Light that waves carry along was at 0.29 to 0.57 where it won, a
# faint floor at 0.54 to 1.05 and any other at 0.78 or more.
KEEPS = 0.6
FASTEST = 0.9                   # heights a second, each way: 0.8 m/s at 0.9 m
BAND = (0.01, 0.35)             # cycles a pixel
NEAR_PX = 6.0                   # over the whole window: a speed nearer than this is the same one
_KY, _KX = np.meshgrid(np.fft.fftfreq(PAD_H), np.fft.rfftfreq(PAD_W), indexing='ij')
_KR = np.hypot(_KX, _KY)
_RING = np.minimum((_KR * 64).astype(int), 40)
_ON = (_KR >= BAND[0]) & (_KR <= BAND[1])


class Speed(NamedTuple):
    x: float                    # heights (as given to `add`) a second, along the picture's x and y halfway from t0 to t
    y: float
    t0: float                   # over these pictures
    t: float
    across: tuple               # the direction known best (unit, picture x and y)
    doubt: tuple                # across it, and along it


class Pace:
    """Which pictures to give to `StillFloor.add`."""
    def __init__(self):
        self._due, self._taken = -math.inf, 0

    def wants(self, t: float) -> bool:
        """Whether to take the picture of `t`. Ask once for each picture."""
        if self._due - 0.5 < t < self._due - 2e-3:          # too soon, or late; further back the clock stepped
            return False
        self._due, self._taken = t + GAPS_S[self._taken % len(GAPS_S)], self._taken + 1
        return True


class StillFloor:
    def __init__(self, k):
        """`k`: 3x3 of the pinhole camera that the pictures given to `add` are from."""
        self._back, self.f, self._taper = np.linalg.inv(np.asarray(k, float)), float(k[0][0]), None
        self._kept = deque()    # (time, small picture, 3x3 to level, yaw, height, spectrum)
        self._yaw = self.last = self._told = None
        self._agree, self.alone = 0, 1.0     # sure readings running that say the same; see ALONE

    def add(self, picture, t: float, level, yaw: float, height: float) -> None:
        """One picture. `level`: 3x3 from `pinhole.level`; `yaw`: rad, clockwise;
        `height`: above the floor, m, right to a few percent (only its change matters)."""
        if self._taper is None or self._taper.shape != picture.shape:
            self._taper = np.sqrt(cv2.createHanningWindow(picture.shape[::-1], cv2.CV_32F))
            self._kept.clear()
        fine = np.log(picture.astype(np.float32) + 4.0)
        fine -= cv2.GaussianBlur(fine, (0, 0), FINE_PX)
        if float(fine.std()) < BLANK:               # a covered lens: what is left is the arithmetic's own rounding
            self._kept.clear()
            return
        if self._kept and t <= self._kept[-1][0]:
            self._kept.clear()                      # the clock stepped back
        # A slow camera gets a longer look instead of too few pairs.
        while self._kept and t - self._kept[0][0] > (WINDOW_S if len(self._kept) >= LEAST else SLOW_S) + 1e-3:
            self._kept.popleft()
        if (not self._kept or abs(math.remainder(yaw - self._yaw, 2 * math.pi)) > 0.12
                or abs(height / self._high - 1.0) > 0.05):
            self._yaw, self._high = yaw, height
            self._kept = deque((*one[:5], self._spectrum(*one[1:5])) for one in self._kept)
        one = np.clip(fine, -BRIGHTEST, BRIGHTEST) * self._taper, np.asarray(level) @ self._back, yaw, height
        self._kept.append((t, *one, self._spectrum(*one)))

    def _spectrum(self, small, level, yaw, height):
        turn, big = math.remainder(yaw - self._yaw, 2 * math.pi), self.f * height / self._high
        c, s = big * math.cos(turn), big * math.sin(turn)
        to = np.array([[c, -s, PAD_W / 2], [s, c, PAD_H / 2], [0, 0, 1]]) @ level
        return fft.rfft2(cv2.warpPerspective(small, to, (PAD_W, PAD_H), flags=cv2.INTER_LINEAR))

    def sure(self) -> Optional[Speed]:
        """`read`, when the hull could have come to that speed, or it was read several times running."""
        was, got = self.last, self.read()
        self.last = got
        if got is None or max(got.doubt) >= HELD or self.alone >= ALONE:
            self._agree = 0
            return None
        high, yaw = (self._kept[0][4] + self._kept[-1][4]) / 2, (self._kept[0][3] + self._kept[-1][3]) / 2
        now = high * (got.x + 1j * got.y) * complex(math.cos(yaw), math.sin(yaw))       # m/s, one heading for all
        told = self._told
        if not (told is not None and 0.0 < got.t - told[0] <= SLOW_S
                and abs(now - told[1]) <= SPARE + REACH * (got.t - told[0])):
            if (was is None or not 0.0 < got.t - was.t <= SLOW_S or max(*got.doubt, *was.doubt) >= SURE
                    or math.hypot(got.x - was.x, got.y - was.y) > TWICE):
                self._agree = 0
                return None
            self._agree += 1
            if self._agree < AGREE:
                return None
        self._told = got.t, now
        return got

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
        middle = np.median([q for _, old in sums.values() for q in old])
        parts = [sum(len(old) for _, old in sums.values() if (np.mean(old) > middle) == late) for late in (False, True)]
        layers = [(float(np.mean(old)), 1.0 / max(parts[int(np.mean(old) > middle)], 1), int(np.mean(old) > middle), np.roll(fft.irfft2(s * weigh, (PAD_H, PAD_W)), (PAD_H // 2, PAD_W // 2), (0, 1)).astype(np.float32))
                  for s, old in sums.values()]

        def score(vx, vy, how=cv2.INTER_LINEAR, weaker=False, apart=False):
            each = [0.0, 0.0]
            for q, part, late, c in layers:
                each[late] = each[late] + part * cv2.remap(c, (vx * q + PAD_W // 2).astype(np.float32), (vy * q + PAD_H // 2).astype(np.float32), how)
            return np.minimum(*each) if weaker else each if apart else each[0] + each[1]
        far = FASTEST * self.f
        every = np.arange(-far, far + 1, 0.8 / np.ptp(t))
        gx, gy = np.meshgrid(every, every)
        s = score(gx, gy, weaker=True)
        y, x = np.unravel_index(int(np.argmax(s)), s.shape)
        v, top = np.array([gx[y, x], gy[y, x]]), max(float(s[y, x]), 1e-9)
        rough = s, v.copy(), top
        for fine in (0.25, 0.06):
            q = np.arange(-4, 5) * fine * 0.8 / np.ptp(t)
            ax, ay = np.meshgrid(v[0] + q, v[1] + q)
            s = score(ax, ay, cv2.INTER_LANCZOS4)      # linear would pull it to whole pixels
            y, x = np.unravel_index(int(np.argmax(s)), s.shape)
            v = np.array([ax[y, x], ay[y, x]])
        e = 1.5 / np.ptp(t)
        c = score(*np.meshgrid(v[0] + np.array([-e, 0, e]), v[1] + np.array([-e, 0, e])), cv2.INTER_LANCZOS4)
        bend = -np.array([[c[1, 0] + c[1, 2] - 2 * c[1, 1], (c[2, 2] + c[0, 0] - c[0, 2] - c[2, 0]) / 4],
                          [0, c[0, 1] + c[2, 1] - 2 * c[1, 1]]]) / e ** 2
        bend[1, 0] = bend[0, 1]
        way = np.linalg.eigh(bend)[1][:, 1]
        s, was, top = rough
        ax, ay = gx - was[0], gy - was[1]
        doubt = tuple(float(s[np.abs(ax * a + ay * b) > NEAR_PX / np.ptp(t)].max()) / top for a, b in (way, (-way[1], way[0])))
        y, x = np.unravel_index(int(np.argmax(s)), s.shape)
        n = min(x, y, s.shape[1] - 1 - x, s.shape[0] - 1 - y)
        near = s[y - n:y + n + 1, x - n:x + n + 1]
        far = np.hypot(ax, ay)[y - n:y + n + 1, x - n:x + n + 1] > NEAR_PX / np.ptp(t)
        self.alone = max(0.0, float((near - np.maximum(near[::-1, ::-1], 0.0))[far].max(initial=0.0))) / top
        young, late = (float(one[0, 0]) for one in score(*v.reshape(2, 1, 1), cv2.INTER_LANCZOS4, apart=True))
        if late < KEEPS * young:
            doubt = 1.0, 1.0                        # it fades: this is light too
        turn = math.remainder((self._kept[0][3] + self._kept[-1][3]) / 2 - self._yaw, 2 * math.pi)
        back = np.array([[math.cos(turn), math.sin(turn)], [-math.sin(turn), math.cos(turn)]])
        now = (self._kept[0][4] + self._kept[-1][4]) / 2         # the heights the speed is told in
        vx, vy = back @ v / self.f * self._high / now
        return Speed(float(vx), float(vy), float(t[0]), float(t[-1]), tuple(back @ way), doubt)
