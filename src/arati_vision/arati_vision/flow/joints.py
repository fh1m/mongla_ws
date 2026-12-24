"""The joints between big tiles, thin and dark, for the height read from their spacing (tile_pitch.py).

Sunlight on the floor is bright and broad, and the hull's own shadow is broad, so neither is seen. The
lens and the port are taken out of the picture first, so a joint is straight.
"""
import math

import cv2
import numpy as np

from .tile_pitch import read

WIDE = 320             # the picture is read at this width
JOINT_M = 0.01         # the widest joint between tiles; one that looks wider is not seen
THIN_PX = 5, 15        # the fewest and most px a thin line may be, at WIDE: the lens blurs a hairline
DARKER = 0.04          # and darker than the floor beside it by this share
ON_A_LINE = 0.02       # a place this much darker, after DARKER, is on a joint
BROAD = 0.75           # a broad part darker than this share of the floor is a lane line or a shadow
SOFT_PX = 0.8


class Joints:
    def __init__(self, true_points=None):
        """`true_points(pixels)`: the same places with the lens and the port taken out."""
        self._true_points, self._shape = true_points or (lambda p: p), None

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
        """How much darker than its surroundings each place is, where that is thin; at WIDE."""
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        small = cv2.resize(gray, self._u.shape[::-1], interpolation=cv2.INTER_AREA)
        small = cv2.remap(small, self._u, self._v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        small = cv2.GaussianBlur(small.astype(np.float32), (0, 0), 0.8)
        around = cv2.morphologyEx(small, cv2.MORPH_CLOSE, np.ones((thin, thin), np.uint8))
        self._around = around
        return np.maximum((around - small) / np.maximum(around, 4.0) - DARKER, 0.0)

    def tiles(self, gray, focals, middle, height=None):
        """The tile_pitch.Pitch of the joints in the raw frame, or None. `focals` and `middle`: px of the raw
        frame; `height`: m, near enough."""
        k = WIDE / gray.shape[1]
        f, c = np.array(focals) * k, (np.array(middle) + 0.5) * k - 0.5
        dark = cv2.GaussianBlur(self.lines(gray, self._thin(f[0], height)), (0, 0), SOFT_PX) > ON_A_LINE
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
