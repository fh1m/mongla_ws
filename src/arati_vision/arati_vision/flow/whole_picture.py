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
A turn takes the quarters past each other, so past `TURNED` the window's frames are first
turned to one heading by the gyro. The pattern does not turn with the floor, so still in
a turn is the floor's.
"""
import math
from typing import NamedTuple, Optional

import cv2
import numpy as np

# The local mean is taken out at this blur (px at 640 wide): slow light goes with it.
FINE_SIGMA_PX = 2.5
# The detail that votes (cycles a pixel at 640 wide), the first that gives an answer. Coarser is
# the light's, and finer the camera's noise, whose votes hide a faint floor; but a floor far off
# or in clean water has its detail there, and is read by all of it (measured-bars §158).
VOTES = ((0.05, 0.15), (0.0, 1.0))
# Three quarters fit one motion within this for each of VOTES (px, rms). On the faintest floor
# the band can read, true answers fit within 0.24 nine times in ten; light it was fooled by, 0.75.
AGREE_PX = (0.5, 1.0)
# The halves sum to the whole within this (px).
HALVES_PX = 1.5
# At one speed; a hull at 0.5 m/s2 makes the halves differ by 2 px at 0.9 m, a repeat by
# a tile.
HALVES_DIFFER_PX = 4.0
# The most the picture may turn (rad) or change scale in one window.
WARP_MAX = 0.06
# A window that turned more than this (rad) is turned back by the gyro first.
TURNED = 0.01
# A fixed pattern's answer reaches this far (px) round zero.
PATTERN_PX = 4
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
# After it was overruled the tracker is not believed for this long (s) unless a reading
# agrees with it. Sun does not go in within a leg; at 3 s a tight arc outlasted the doubt
# and the light's speed went out as the hull's (measured-bars §154).
DOUBT_S = 30.0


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
        self._kept = []              # (time, spectra, fine picture), at most three, half a window apart
        self._second = {}            # for each of VOTES, the surfaces of the newest half: the next one's first
        self._shape = None
        self._last = None            # the newest Reading given
        self._pattern = False        # still was caught being the camera, not the floor

    def _resize(self, h, w):
        self._shape, self._kept, self._second = (h, w), [], {}
        self._th, self._tw = 32 * (h // 64), 32 * (w // 64)
        self._taper = cv2.createHanningWindow((self._tw, self._th), cv2.CV_32F)
        y0, x0 = (h // 2 - self._th) // 2, (w // 2 - self._tw) // 2
        fy, fx = np.meshgrid(np.fft.fftfreq(self._th), np.fft.fftfreq(self._tw), indexing='ij')
        size = np.hypot(fy, fx) * w / 640.0
        self._votes = [cv2.merge([((size >= lo) & (size <= hi)).astype(np.float32)] * 2) for lo, hi in VOTES]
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

    @staticmethod
    def _fine(gray):
        """The picture against its local mean."""
        f = gray.astype(np.float32)
        return f / np.maximum(cv2.GaussianBlur(f, (0, 0), FINE_SIGMA_PX), 4.0) - 1.0

    def _spectra(self, fine, turn=0.0, about=None):
        """The four quarters' spectra, every frequency at the same strength, of the
        picture turned by `turn` (rad, x toward y) round the pixel `about`."""
        if turn:
            c, s, (x, y) = math.cos(turn), math.sin(turn), about
            fine = cv2.warpAffine(fine, np.float32([[c, -s, x - c * x + s * y], [s, c, y - s * x - c * y]]),
                                  fine.shape[1::-1], flags=cv2.INTER_LINEAR)
        out = []
        for y, x in self._at:
            q = cv2.dft(fine[y:y + self._th, x:x + self._tw] * self._taper,
                        flags=cv2.DFT_COMPLEX_OUTPUT)
            re, im = cv2.split(q)
            size = cv2.max(cv2.magnitude(re, im), 1e-9)
            out.append(cv2.merge((cv2.divide(re, size), cv2.divide(im, size))))
        return out

    def between(self, a, b):
        """The shift (px, at the middle) from raw picture `a` to `b`, or None. Nothing is remembered."""
        if a.shape[:2] != self._shape:
            self._resize(*a.shape[:2])
        fa, fb = self._spectra(self._fine(a)), self._spectra(self._fine(b))
        for votes, agree in zip(self._votes, AGREE_PX):
            got = self._shift(self._surfaces(fa, fb, votes), agree)
            if got is not None:
                return got[0]
        return None

    def _surfaces(self, a, b, votes):
        """For each quarter, how well every shift from spectra `a` to `b` matches."""
        return [cv2.dft(cv2.mulSpectrums(fb, fa, 0, conjB=True) * votes,
                        flags=cv2.DFT_INVERSE | cv2.DFT_REAL_OUTPUT) for fa, fb in zip(a, b)]

    def _shift(self, surfaces, agree, turn_max=WARP_MAX):
        """(shift at the middle, rms px) of the best three quarters, or None."""
        got = self._motion(surfaces, agree, turn_max)
        return None if got is None else (got[0][:2], got[1])

    def _motion(self, surfaces, agree, turn_max=WARP_MAX):
        """((shift x, y, growth, turn) at the middle, rms px) of the best three quarters, or None."""
        got = []
        for r in surfaces:
            y, x = divmod(int(np.argmax(r)), self._tw)
            # The top of the parabola through the peak and its neighbours.
            top, up, down = r[y, x], r[y - 1, x], r[(y + 1) % self._th, x]
            left, right = r[y, x - 1], r[y, (x + 1) % self._tw]
            dy = y + 0.5 * float(up - down) / min(float(up - 2 * top + down), -1e-9)
            dx = x + 0.5 * float(left - right) / min(float(left - 2 * top + right), -1e-9)
            got += [dx - self._tw * (dx > self._tw / 2), dy - self._th * (dy > self._th / 2)]
        got = np.array(got)
        best = None
        for i, solve in zip(self._threes, self._solve):
            fit = solve @ got[i]
            rms = float(np.sqrt(np.mean((self._rows[i] @ fit - got[i]) ** 2)))
            if abs(fit[2]) <= WARP_MAX and abs(fit[3]) <= turn_max and (best is None or rms < best[1]):
                best = fit, rms
        return best if best is not None and best[1] <= agree else None

    def _confirmed(self, whole, halves, share, agree, turn_max=WARP_MAX):
        """`_shift` of the whole window, when its two halves are one speed and add up to it.
        `share` is the part of the window's time the first half took."""
        got = self._shift(whole, agree, turn_max)
        parts = [self._shift(h, agree, turn_max) for h in halves] if got is not None else [None]
        if None in parts:
            return None
        (first, _), (second, _) = parts
        if (math.hypot(*(first + second - got[0])) > HALVES_PX
                or 0.5 * math.hypot(*(first / share - second / (1.0 - share))) > HALVES_DIFFER_PX):
            return None
        return got

    def _read(self, a, m, b, share, t, turn_px):
        kept, self._second = self._second, {}
        for k, votes in enumerate(self._votes):
            first = kept[k] if k in kept else self._surfaces(a, m, votes)
            self._second[k] = self._surfaces(m, b, votes)
            got = self._read_by(self._surfaces(a, b, votes), (first, self._second[k]), share, AGREE_PX[k], t, turn_px)
            if got is not None:
                return got
        return None

    def _read_by(self, whole, halves, share, agree, t, turn_px):
        got = self._confirmed(whole, halves, share, agree)
        if got is not None and math.hypot(*got[0]) > PATTERN_PX:
            self._pattern = False
            return got
        moving = self._confirmed([self._past_still(r) for r in whole],
                                 [[self._past_still(r) for r in half] for half in halves], share, agree)
        if moving is not None:
            self._pattern = False
            return moving
        return got if got is not None and self._at_rest(got[0], t, turn_px) else None

    def _read_turned(self, share, turns, about):
        """`_read` for a window that turned by `turns` (rad, each half): the frames are
        turned to the middle one's heading, which is where the velocity is stamped."""
        (_, _, a), (_, m, _), (_, _, b) = self._kept
        a, b = self._spectra(a, turns[0], about), self._spectra(b, -turns[1], about)
        self._second = {}
        for votes, agree in zip(self._votes, AGREE_PX):
            # What turns with the camera is left with minus the turn, so it is refused.
            got = self._confirmed(self._surfaces(a, b, votes),
                                  (self._surfaces(a, m, votes), self._surfaces(m, b, votes)),
                                  share, agree, 0.5 * abs(sum(turns)))
            if got is not None:
                break
        self._pattern = self._pattern and got is None
        return got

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

    def step(self, gray, t: float, turn_px=None, turn=None, about=None) -> Optional[Reading]:
        """Take the raw frame at `t`. A Reading every half window, else None.

        Call it with every frame: only one each half window costs anything. `turn_px(t0,
        t)` is the shift the gyro's pitch and roll put on the picture, px, or None;
        `turn(t0, t)` how far it turned the picture round the pixel `about`, rad. A few
        lost frames make one longer window, as a Reading says; more, and it starts again.
        """
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        if self._kept and not 0.0 < t - self._kept[-1][0] < 3.0 * self._half_s:
            self._kept, self._second = [], {}
        if self._kept and t - self._kept[-1][0] < self._half_s:
            return None
        fine = self._fine(gray)
        self._kept.append((float(t), self._spectra(fine), fine))
        if len(self._kept) < 3:
            return None
        (t0, a, _), (tm, m, _), (t1, b, _) = self._kept
        share = (tm - t0) / (t1 - t0)
        turns = (turn(t0, tm) or 0.0, turn(tm, t1) or 0.0) if turn is not None else (0.0, 0.0)
        if abs(sum(turns)) > TURNED:
            got = self._read_turned(share, turns, about)
        else:
            got = self._read(a, m, b, share, t1, turn_px(t0, t1) if turn_px is not None else None)
        self._kept = self._kept[1:]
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
        return 0.0 <= self.since(t) <= DOUBT_S

    def since(self, t: float) -> float:
        """Seconds since the tracker was last overruled."""
        return t - self._doubted
