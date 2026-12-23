"""The floor's shift read from the whole picture at once, for when the light moves.

Sun through waves paints bright lines on the floor, and they move on their own. The
tracker (LK) follows the strongest corners, which are then the light's: it goes
silent, or it agrees with itself on the waves' speed. The light has no detail finer
than the sun's own blurred disc, while the floor has, so with every spatial frequency
given the same vote (phase correlation) the floor wins by numbers.

The reading must be able to say "I do not know" (measured-bars §154):
  - the picture's four quarters are read apart, and three of them must fit one shift,
    turn and change of scale: refuses noise, a weak floor, a hull part in one quarter;
  - the two halves of the window must be one speed and add up to the whole: refuses a
    repeating floor matched one repeat off;
  - a camera's own fixed pattern says "still" at every speed: when the strongest answer
    is still, a second one the quarters and halves agree on is the floor's. With no
    second one, still is believed while nothing speaks against it: a hull that rocks
    shifts the floor and not the pattern, and no hull stops within one window. After
    either, still is not believed again until a motion is seen.
"""
import math
from typing import NamedTuple, Optional

import cv2
import numpy as np

# The local mean is taken out at this blur (px at 640 wide): slow light goes with it.
FINE_SIGMA_PX = 2.5
# Three quarters fit one motion within this (px, rms), and the halves sum to the whole.
AGREE_PX = 1.0
HALVES_PX = 1.5
# At one speed; a hull at 0.5 m/s2 makes the halves differ by 2 px at 0.9 m, a repeat by
# a tile.
HALVES_DIFFER_PX = 4.0
# The most the picture may turn (rad) or change scale in one window.
WARP_MAX = 0.06
# A fixed pattern's answer reaches this far (px) round zero.
PATTERN_PX = 2
# The gyro's own shift (px a window) past which a still picture is not the floor. The
# hull passed 3 px in 20 to 40 % of the windows it was under way (water, 2026-12-15).
ROCKS_PX = 3.0
# Still follows from a reading this recent (s) and this near (px a window; 8 px in 0.13 s
# at 0.9 m is 0.5 m/s2, past what the thrusters and drag can do).
FOLLOWS_S = 0.5
FOLLOWS_PX = 8.0
# The tracker is overruled when it differs by more than this (px) and this share.
OVERRULE_PX = 2.0
OVERRULE_SHARE = 0.2
# After it was overruled the tracker needs a reading that agrees, for this long: what
# the board coasts on its own speed model before it gives a hold up.
DOUBT_S = 3.0


class Reading(NamedTuple):
    """The picture's shift at its middle over [t0, t] (px), and the fit's rms (px)."""
    dx: float
    dy: float
    spread: float
    t0: float
    t: float


class WholePicture:
    """Reads the shift between frames a window apart, twice a window."""

    def __init__(self, window_s: float):
        self._half_s = window_s / 2.0
        self._kept = []              # (time, spectra), at most three, half a window apart
        self._second = None          # the surfaces of the newest half: the next one's first
        self._shape = None
        self._last = None            # the newest Reading given
        self._pattern = False        # still was caught being the camera, not the floor

    def _resize(self, h, w):
        self._shape, self._kept, self._second = (h, w), [], None
        self._th, self._tw = 32 * (h // 64), 32 * (w // 64)
        self._taper = cv2.createHanningWindow((self._tw, self._th), cv2.CV_32F)
        y0, x0 = (h // 2 - self._th) // 2, (w // 2 - self._tw) // 2
        self._at = [(y + y0, x + x0) for y in (0, h // 2) for x in (0, w // 2)]
        # Rows of the fit: shift, scale and turn about the picture's middle.
        rows = []
        for y, x in self._at:
            rx, ry = x + self._tw / 2 - w / 2, y + self._th / 2 - h / 2
            rows += [(1.0, 0.0, rx, -ry), (0.0, 1.0, ry, rx)]
        self._rows = np.array(rows)
        self._threes = [[2 * q + k for q in range(4) if q != out for k in (0, 1)]
                        for out in range(4)]
        self._solve = [np.linalg.pinv(self._rows[i]) for i in self._threes]

    def _spectra(self, gray):
        """The four quarters' spectra, every frequency at the same strength."""
        f = gray.astype(np.float32)
        fine = f / np.maximum(cv2.GaussianBlur(f, (0, 0), FINE_SIGMA_PX), 4.0) - 1.0
        out = []
        for y, x in self._at:
            q = cv2.dft(fine[y:y + self._th, x:x + self._tw] * self._taper,
                        flags=cv2.DFT_COMPLEX_OUTPUT)
            re, im = cv2.split(q)
            size = cv2.max(cv2.magnitude(re, im), 1e-9)
            out.append(cv2.merge((cv2.divide(re, size), cv2.divide(im, size))))
        return out

    def _surfaces(self, a, b):
        """For each quarter, how well every shift from spectra `a` to `b` matches."""
        return [cv2.dft(cv2.mulSpectrums(fb, fa, 0, conjB=True),
                        flags=cv2.DFT_INVERSE | cv2.DFT_REAL_OUTPUT) for fa, fb in zip(a, b)]

    def _shift(self, surfaces):
        """(shift at the middle, rms px) of the best three quarters, or None."""
        got = []
        for r in surfaces:
            y, x = divmod(int(np.argmax(r)), self._tw)
            rows, cols = np.arange(y - 2, y + 3), np.arange(x - 2, x + 3)
            p = np.maximum(r[np.ix_(rows % self._th, cols % self._tw)], 0.0)
            s = max(float(p.sum()), 1e-9)
            dy, dx = float((p.sum(1) * rows).sum()) / s, float((p.sum(0) * cols).sum()) / s
            got += [dx - self._tw * (dx > self._tw / 2), dy - self._th * (dy > self._th / 2)]
        got = np.array(got)
        best = None
        for i, solve in zip(self._threes, self._solve):
            fit = solve @ got[i]
            rms = float(np.sqrt(np.mean((self._rows[i] @ fit - got[i]) ** 2)))
            if max(abs(fit[2]), abs(fit[3])) <= WARP_MAX and (best is None or rms < best[1]):
                best = fit[:2], rms
        return best if best is not None and best[1] <= AGREE_PX else None

    def _confirmed(self, whole, halves, share):
        """`_shift` of the whole window, when its two halves are one speed and add up to it.
        `share` is the part of the window's time the first half took."""
        got = self._shift(whole)
        parts = [self._shift(h) for h in halves] if got is not None else [None]
        if None in parts:
            return None
        (first, _), (second, _) = parts
        if (math.hypot(*(first + second - got[0])) > HALVES_PX
                or 0.5 * math.hypot(*(first / share - second / (1.0 - share))) > HALVES_DIFFER_PX):
            return None
        return got

    def _read(self, a, m, b, share, t, turn_px):
        first = self._second if self._second is not None else self._surfaces(a, m)
        whole, halves = self._surfaces(a, b), (first, self._surfaces(m, b))
        self._second = halves[1]
        got = self._confirmed(whole, halves, share)
        if got is not None and math.hypot(*got[0]) > PATTERN_PX:
            self._pattern = False
            return got
        moving = self._confirmed([self._past_still(r) for r in whole],
                                 [[self._past_still(r) for r in half] for half in halves], share)
        if moving is not None:
            self._pattern = False
            return moving
        return got if got is not None and self._at_rest(got[0], t, turn_px) else None

    @staticmethod
    def _past_still(surface):
        """The surface without the answers round zero, where a fixed pattern's is."""
        out, at = surface.copy(), range(-PATTERN_PX, PATTERN_PX + 1)
        out[np.ix_(at, at)] = -1.0
        return out

    def _at_rest(self, shift, t, turn_px) -> bool:
        """Whether a still answer can be the floor's."""
        last = self._last if self._last is not None and t - self._last.t <= FOLLOWS_S else None
        if last is not None and math.hypot(shift[0] - last.dx, shift[1] - last.dy) > FOLLOWS_PX:
            self._pattern = True
        if turn_px is not None and math.hypot(*turn_px) > ROCKS_PX:
            self._pattern = True
        # With no gyro to speak against it, only the end of a seen motion is a rest.
        return not self._pattern and (turn_px is not None or last is not None)

    def step(self, gray, t: float, turn_px=None) -> Optional[Reading]:
        """Take the raw frame at `t`. A Reading every half window, else None.

        Call it with every frame: only one each half window costs anything. `turn_px(t0,
        t)` is the shift the gyro's pitch and roll put on the picture, px, or None. After
        a gap in the frames it starts again: a long window still holds a motion that the
        tracker's has seen end.
        """
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        if self._kept and not 0.0 < t - self._kept[-1][0] <= 2.0 * self._half_s:
            self._kept, self._second = [], None
        if self._kept and t - self._kept[-1][0] < self._half_s:
            return None
        self._kept.append((float(t), self._spectra(gray)))
        if len(self._kept) < 3:
            return None
        (t0, a), (tm, m), (t1, b) = self._kept
        self._kept = self._kept[1:]
        got = self._read(a, m, b, (tm - t0) / (t1 - t0), t1,
                         turn_px(t0, t1) if turn_px is not None else None)
        if got is None:
            return None
        self._last = Reading(*map(float, got[0]), got[1], t0, t1)
        return self._last


class LightWatch:
    """Who is believed about the floor's motion: the tracker, or the whole picture."""

    def __init__(self):
        self._doubted = -math.inf

    def judge(self, reading: Reading, flow, dt: float) -> bool:
        """Compare a reading with the tracker's `flow` (px over `dt`; None when it has
        none). True when the reading is to be used in its place."""
        if flow is not None and dt > 0.0:
            k = (reading.t - reading.t0) / dt
            off = math.hypot(flow[0] * k - reading.dx, flow[1] * k - reading.dy)
            if off <= max(OVERRULE_PX, OVERRULE_SHARE * math.hypot(reading.dx, reading.dy)):
                self._doubted = -math.inf
                return False
            self._doubted = reading.t
        return True

    def doubts(self, t: float) -> bool:
        """Whether the tracker was overruled lately and nothing has cleared it since."""
        return 0.0 <= t - self._doubted <= DOUBT_S
