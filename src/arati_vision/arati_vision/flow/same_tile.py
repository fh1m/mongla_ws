"""Whether the picture was followed to the right tile, on a floor that looks the same every few centimetres.

Over 25 mm mosaic at 0.3 m/s the floor moves a tile and a half between two pictures 0.12 s apart.
A match one tile off is as good as the right one, and both readers of the floor made it: 9 to 14 %
of the speeds were 20 to 80 cm/s wrong (measured-bars §162). The hull itself says which it is.
Nothing it does changes its speed by a tile a window, so a speed is taken when it follows from the
last sure one. The first sure one, and every sudden change, is checked on two pictures so close
together that the hull cannot have passed half a tile between them, or comes from a floor that does
not repeat at all. Nothing here needs to know the floor.
"""
import math

import cv2
import numpy as np

KEPT_S = 0.3           # the last speed says nothing after this
FASTEST = 0.5          # m/s, for how far a repeat can be mistaken
CLOSE_S = 0.006, 0.036 # s. Pictures this far apart are close: no hull of ours passes half a 25 mm tile in it
BEST_S = 0.016         # and the nearest to this is the pair used: half a tile at 0.8 m/s
CLOSE_MS = 0.10        # m/s: speeds nearer than this are one speed. A 25 mm tile in 0.12 s is 0.21 m/s
REPEATS = 0.55         # how much liker itself a step away than half a step. Mosaic: 0.63 and up, sunlit grain: 0.21


def repeats(gray, reach_px: float) -> bool:
    """Whether the picture looks like itself moved by 5 px or more, up to `reach_px`."""
    k = 2 if gray.shape[1] >= 960 else 1
    small = gray[::k, ::k].astype(np.float32)
    fine = cv2.GaussianBlur(small, (0, 0), 1.0) / np.maximum(cv2.GaussianBlur(small, (0, 0), 2.5), 4.0) - 1.0
    most = 2.0 * float(fine.std())
    fine = np.clip(fine, -most, most)
    h, w = 32 * (fine.shape[0] // 32), 32 * (fine.shape[1] // 32)
    f = cv2.dft(fine[:h, :w] * cv2.createHanningWindow((w, h), cv2.CV_32F))
    same = cv2.dft(cv2.mulSpectrums(f, f, 0, conjB=True), flags=cv2.DFT_INVERSE | cv2.DFT_REAL_OUTPUT)
    r = int(min(math.ceil(reach_px / k) + 2, h // 3))
    near = np.roll(same, (r, r), (0, 1))[:2 * r + 1, :2 * r + 1] / max(float(same[0, 0]), 1e-9)
    y, x = np.mgrid[-r:r + 1, -r:r + 1].astype(np.float32)
    near = near.astype(np.float32)
    # A streak of light is like itself all along; a tile is not, half way to the next.
    dip = near - cv2.remap(near, r + x / 2, r + y / 2, cv2.INTER_LINEAR)
    return bool(dip[np.hypot(x, y) >= 5.0].max(initial=0.0) > REPEATS)


class SameTile:
    """The floor's last sure speed, px/s with the gyro's part taken out."""

    def __init__(self):
        self._at, self._speed = -math.inf, np.zeros(2)

    def knows(self, t: float) -> bool:
        return 0.0 <= t - self._at <= KEPT_S

    def sure(self, t: float, speed) -> None:
        self._at, self._speed = float(t), np.array(speed, float)

    def guess(self, t0: float, t: float):
        """How far the floor went over [t0, t] beside the gyro's part, px; still, when nothing is known."""
        return self._speed * (t - t0) if self.knows(t) else np.zeros(2)

    def takes(self, t: float, speed, px_per_m: float, close_speed, floor_repeats) -> bool:
        """Whether `speed` at `t` can be the floor's. `close_speed()` (px/s of two close pictures, or
        None) and `floor_repeats()` are asked only when the last sure speed does not vouch for it."""
        speed = np.array(speed, float)
        near = CLOSE_MS * px_per_m
        good = self.knows(t) and math.hypot(*(speed - self._speed)) <= near
        if not good:
            close = close_speed()
            good = not floor_repeats() if close is None else math.hypot(*(speed - close)) <= near
        if good:
            self.sure(t, speed)
        return good
