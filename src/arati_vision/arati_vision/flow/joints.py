"""The floor's shift read from the joints between its tiles, all of them at once.

Low over big plain tiles there are few corners to track, and a part of the picture often holds
one straight joint, which says nothing about sliding along it. All the joints in the picture
together do fix the motion, so one shift, turn and change of scale is fitted to every one of them.

Only thin dark lines take part (a black top-hat). Sunlight on the floor is bright and broad, and
the hull's own shadow is broad, so neither is seen. What is left of moving light is told from
joints by its directions: joints run two ways, square to each other, and light runs every way.
A second reader takes thin light lines instead, for a floor with no dark ones: a sheet laid over
the tiles shows its creases that way. The directions are all that tells those from sunlight.
The lens and the port are taken out of the picture first, so a joint is straight and a turn is the
turn's own shape. One crossing of two joints looks the same when it grows round itself, and would
trade growth for a shift, so the fit is told the turn and the growth that the gyro and the depth
sensor saw, and how well they know them. Measured over the real SAUVC arena's floor in simulation: measured-bars §160.
"""
import math
from collections import deque

import cv2
import numpy as np

from .flow_math import unbend
from .tile_pitch import read
from .whole_picture import Reading

WIDE = 320             # the picture is read at this width
JOINT_M = 0.01         # the widest joint between tiles; one that looks wider is not seen
THIN_PX = 5, 15        # the fewest and most px a thin line may be, at WIDE: the lens blurs a hairline
DARKER = 0.04          # and darker than the floor beside it by this share
LIGHTER = 0.015        # or lighter by this: a crease of a dark sheet stands out by 0.05 to 0.1
ON_A_LINE = 0.02       # a place this much darker, after DARKER, is on a joint
BROAD = 0.75           # a broad part darker than this share of the floor is a lane line or a shadow
STEP_S = 1.0 / 31.0    # a frame is taken this often; the last ones before it carry the guess
SQUARE = 0.55          # how much of the lines runs two ways square to each other, 0 to 1
MATCH = 0.6            # correlation of the lines after the fit
REPEAT = 0.8           # and of the lines with themselves a step away: more, and it could be a repeat off
FASTEST = 0.5          # m/s, for how far that step can be
POINTS = 4000, 800     # the strongest places, and how many of them are used
FEWEST = 50
FAINTEST = 0.002, 0.0005     # and the least slope of the lines there, dark and light
KNOWN = 0.003, 0.001    # how well the depth sensor says the change of scale over a window, and the gyro the turn, rad
NOISE = 0.03           # the lines' values are off by 0.01 after a good fit; neighbours are off together
HELD = 0.1             # a direction with less than this share of the strongest one's grip is not known
STRAY_PX = 1.2         # two half windows add up to the whole within this, at WIDE
LOST_S = 0.12          # after a gap this long the last motion is no guess
TOLD = NOISE ** 2 / np.square(KNOWN)
BLURS = (5.0, 2.0, 0.8)     # px: the first finds the lines, the last places them


class Joints:
    """Call `step` with every frame: a Reading for each one taken, once a window is full."""

    def __init__(self, window_s: float, true_points=None, light=False):
        """`true_points(pixels)`: the same places with the lens and the port taken out.
        `light`: read thin lines lighter than the floor, as the creases of a dark sheet are."""
        self._light = light
        self._window_s, self._true_points = window_s, true_points or (lambda p: p)
        self._shape = None
        self._took = None
        self._kept = deque()          # (time, lines, chain): the motion since the first one, summed
        self._speed = None            # px/s at WIDE, the gyro's part taken out
        self.square = self.match = None

    def _resize(self, h, w):
        """Where each place of the true picture, at WIDE, is in the camera's."""
        self._shape, k = (h, w), w / WIDE
        y, x = np.mgrid[:round(h / k), :WIDE].astype(np.float32)
        want = np.stack([(x + 0.5) * k - 0.5, (y + 0.5) * k - 0.5], -1).reshape(-1, 1, 2)
        at = want.copy()
        for _ in range(12):
            at += want - np.asarray(self._true_points(at), np.float32).reshape(at.shape)
        at = at.reshape(*x.shape, 2) / k + (0.5 / k - 0.5)
        self._u, self._v = at[..., 0].astype(np.float32), at[..., 1].astype(np.float32)
        seen = ((self._u >= 0) & (self._u <= WIDE - 1) & (self._v >= 0) & (self._v <= x.shape[0] - 1)).astype(np.uint8)
        seen[[0, -1]] = seen[:, [0, -1]] = 0
        self._seen = cv2.erode(seen, np.ones((9, 9), np.uint8), borderValue=0).astype(bool)

    def lines(self, gray, thin=THIN_PX[0]):
        """How much darker (or lighter) than its surroundings each place is, where that is thin; at WIDE."""
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        small = cv2.resize(gray, self._u.shape[::-1], interpolation=cv2.INTER_AREA)
        small = cv2.remap(small, self._u, self._v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        small = cv2.GaussianBlur(small.astype(np.float32), (0, 0), 0.8)
        around = cv2.morphologyEx(small, cv2.MORPH_OPEN if self._light else cv2.MORPH_CLOSE, np.ones((thin, thin), np.uint8))
        self._around = around
        apart = small - around if self._light else around - small
        return np.maximum(apart / np.maximum(around, 4.0) - (LIGHTER if self._light else DARKER), 0.0)

    def tiles(self, gray, focals, middle, height=None):
        """The tile_pitch.Pitch of the joints in the raw frame, or None; arguments as in `step`."""
        k = WIDE / gray.shape[1]
        f, c = np.array(focals) * k, (np.array(middle) + 0.5) * k - 0.5
        dark = cv2.GaussianBlur(self.lines(gray, self._thin(f[0], height)), (0, 0), BLURS[-1]) > ON_A_LINE
        # A lane line hides the joints under it: that is not floor without a joint.
        broad = self._around < BROAD * np.median(self._around[self._seen])
        open_ = self._seen & ~cv2.dilate(broad.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        slopes = [(np.argwhere(some)[:, ::-1] - c) / f for some in (dark & open_, open_)]
        return read(*(one.astype(np.float32) for one in slopes), 1.0 / math.sqrt(f[0] * f[1]))

    @staticmethod
    def _thin(f, height):
        """How many px wide the widest joint looks, odd."""
        looks = 0.0 if not height else JOINT_M * f / height + 2.0
        return 2 * (int(np.clip(looks, *THIN_PX)) // 2) + 1

    def _repeats(self, lines, reach):
        """Whether the lines look the same moved by up to `reach` px, as a fine mosaic does."""
        flat = cv2.GaussianBlur(np.where(self._seen, lines, 0.0).astype(np.float32), (0, 0), BLURS[-1])
        flat -= flat.mean()
        same = cv2.dft(cv2.mulSpectrums(*[cv2.dft(flat)] * 2, 0, conjB=True), flags=cv2.DFT_INVERSE | cv2.DFT_REAL_OUTPUT)
        r = int(min(reach, lines.shape[0] // 3))
        near = np.roll(same, (r, r), (0, 1))[:2 * r + 1, :2 * r + 1] / max(float(same[0, 0]), 1e-9)
        y, x = np.mgrid[-r:r + 1, -r:r + 1]
        return bool(near[np.hypot(x, y) >= THIN_PX[0]].max(initial=0.0) > REPEAT)

    def _soft(self, lines):
        """The lines at each of BLURS, and the same with -1 where the picture does not reach."""
        soft = [cv2.GaussianBlur(lines, (0, 0), s) for s in BLURS]
        return soft, [np.where(self._seen, one, np.float32(-1.0)) for one in soft]

    def _prepare(self, softs):
        """The places that say something, for each blur: (y, x, value, the fit's rows, its inverse)."""
        h, w = softs[0].shape
        out = []
        for soft in softs:
            gx, gy = cv2.Sobel(soft, cv2.CV_32F, 1, 0, ksize=3) / 8, cv2.Sobel(soft, cv2.CV_32F, 0, 1, ksize=3) / 8
            size = cv2.magnitude(gx, gy)
            size[~self._seen] = 0
            few = size[::3, ::3].ravel()
            least = max(np.partition(few, -POINTS[0] // 9)[-POINTS[0] // 9], FAINTEST[self._light])
            y, x = np.nonzero(size > least)
            some = slice(None, None, max(1, len(y) // POINTS[1]))
            y, x = y[some], x[some]
            if len(y) < FEWEST:
                return None
            ix, iy = gx[y, x], gy[y, x]
            rx, ry = x - (w - 1) / 2, y - (h - 1) / 2
            rows = np.stack([ix, iy, ix * rx + iy * ry, iy * rx - ix * ry], 1).astype(np.float64)
            out.append((y, x, soft, rows, np.linalg.inv(rows.T @ rows + np.diag((1e-9, 1e-9, *TOLD)))))
        way = np.angle(ix + 1j * iy)
        weight = np.hypot(ix, iy)
        self.square = float(abs((weight * np.exp(4j * way)).sum()) / weight.sum())
        return out if self.square >= SQUARE and self._held(rows) else None

    @staticmethod
    def _held(rows):
        """Whether these places say how far the picture moved both ways, not only across one joint."""
        least, most = np.linalg.eigvalsh(rows[:, :2].T @ rows[:, :2])
        return least >= HELD * most

    def _fit(self, a, b_soft, guess, rock, blurs=slice(None)):
        """(shift x, y, scale, turn) of `a`'s lines in the picture b, from `guess`, or None.
        `rock` is the part of the shift that is a turn's, which moves the edges further."""
        p = np.array(guess, float)
        told = p.copy()
        h, w = b_soft[0].shape
        for (y, x, soft, rows, inv), b in zip(a[blurs], b_soft[blurs]):
            here = soft[y, x]
            rx, ry = x - (w - 1) / 2, y - (h - 1) / 2
            at = np.stack([x, y], 1).astype(float)
            start = p[:2].copy()
            to = 2.0 * (at + start) - unbend(at, at + start, rock, self._f, self._c)
            for _ in range(8):
                u = (to[:, 0] + p[0] - start[0] + p[2] * rx - p[3] * ry).astype(np.float32)
                v = (to[:, 1] + p[1] - start[1] + p[2] * ry + p[3] * rx).astype(np.float32)
                there = cv2.remap(b, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1.0).ravel()
                inside = there >= 0
                if inside.sum() < FEWEST:
                    return None
                off = np.where(inside, here - there, 0.0)
                far = 2.0 * np.abs(off).sum() / inside.sum() + 0.004
                off *= np.minimum(1.0, far / np.maximum(np.abs(off), 1e-9))       # light crossing a joint does not pull
                step = inv @ (rows.T @ off + (0.0, 0.0, *(TOLD * (told - p)[2:])))
                p += step
                if math.hypot(step[0], step[1]) < 0.02:
                    break
        if not self._held(rows[inside]):         # the only joint across left the picture
            return None
        a_, b_ = here[inside] - here[inside].mean(), there[inside] - there[inside].mean()
        self.match = float((a_ * b_).sum() / math.sqrt(max(float((a_ * a_).sum() * (b_ * b_).sum()), 1e-12)))
        self.spread = float(max(np.sqrt(np.mean(np.square(off[inside]))), NOISE) * math.sqrt(inv[0, 0] + inv[1, 1]))
        return p if self.match >= MATCH and abs(p[2]) < 0.1 and abs(p[3]) < 0.15 else None

    def follows(self, t: float) -> bool:
        """Whether it has hold of the lines now, and a reading will come."""
        return bool(self._kept) and t - self._kept[-1][0] < LOST_S

    def step(self, gray, t: float, focals, middle, turn_px, turn, height=None, sinks=0.0):
        """Take the raw frame at `t`. `focals` and `middle` (px) are of the picture with the lens
        out; `turn_px(t0, t)` is the gyro's shift of it and `turn(t0, t)` its turn, x toward y;
        `height` (m) above the floor, when it is known; `sinks` (m/s) how fast it goes down."""
        if self._kept and not 0.0 < t - self._kept[-1][0] < LOST_S:
            self._kept.clear()
            self._speed = None
        if self._took is not None and 0.0 < t - self._took < STEP_S:
            return None
        self._took = float(t)
        k = WIDE / gray.shape[1]
        self._f, self._c = np.array(focals) * k, (np.array(middle) + 0.5) * k - 0.5
        lines = self.lines(gray, self._thin(self._f[0], height))
        soft, seen = self._soft(lines)
        ready = self._prepare(soft)            # None: it cannot be measured from, but it can be measured to
        if not self._kept:
            reach = 2.0 * FASTEST * STEP_S * self._f[0] / (height or 1.0)
            if ready is not None and not self._repeats(lines, reach):
                self._kept.append((float(t), ready, np.zeros(2)))
            return None
        before, last, chain = self._kept[-1]
        grows = sinks / height if height else 0.0
        dt, rock, spin = t - before, turn_px(before, t), turn(before, t)
        if rock is None or spin is None:
            return None
        rock, new = np.array(rock) * k, self._speed is None
        speed = np.zeros(2) if new else self._speed
        moved = self._fit(last, seen, (*(rock + speed * dt), grows * dt, spin), rock, slice(0 if new else 1, None))
        if moved is None:
            return None
        self._speed = (moved[:2] - rock) / dt
        chain = chain + moved[:2]
        if ready is not None:
            self._kept.append((float(t), ready, chain))
        while len(self._kept) > 2 and t - self._kept[1][0] >= self._window_s:
            self._kept.popleft()
        t0, first, start = self._kept[0]
        if not self._window_s <= t - t0 <= 1.6 * self._window_s:
            return None
        rock, spin = turn_px(t0, t), turn(t0, t)
        if rock is None or spin is None:
            return None
        whole = self._fit(first, seen, (*(chain - start), grows * (t - t0), spin), np.array(rock) * k, slice(2, None))
        if whole is None or math.hypot(*(whole[:2] - (chain - start))) > STRAY_PX * max(1.0, abs(spin) * 60):
            return None
        h, w = lines.shape                      # the shift at `middle`, not at the picture's
        rx, ry = self._c - ((w - 1) / 2, (h - 1) / 2)
        dx, dy = whole[0] + whole[2] * rx - whole[3] * ry, whole[1] + whole[2] * ry + whole[3] * rx
        # In the heading of the window's middle, where the velocity is stamped.
        c, s = math.cos(-whole[3] / 2), math.sin(-whole[3] / 2)
        dx, dy = c * dx - s * dy, s * dx + c * dy
        return Reading(float(dx / k), float(dy / k), max(self.spread / k, 0.05), t0, float(t))
