"""How far a thing in a box is, by two eyes side by side: no ROS here.

`Pair` levels the two raw pictures (lens, flat port, and how the right eye is turned) so that a point lies on one row of both;
`distance` slides pieces of the box along their rows. Scored on drawn pictures with the truth known (arati_sim `tools/score_stereo.py`,
2026-12-26): of the flares from 2 to 8 m the box's size put 32 % more than a quarter wrong and two eyes 2 %; for gates the box is better.
"""
from __future__ import annotations

import json
import math
import os

import cv2
import numpy as np

from .optics import N_WATER, rectifier_for

TALL, WIDE = 24, 9          # px: a piece, and the least of it across, so that a pole 3 px wide has its two edges and the water beside them
NEAREST_M, SURE, SHARE = .5, .6, .2
LEAST_PX = .8               # a smaller shift than this is no distance
MATCH_PX = .25              # what a match is wrong by at the best


def distance(left, right, box, f, baseline, off_px=0.0):
    """`(metres ahead, its 1 sigma)` of what is in `box` (x0, y0, x1, y1) of the left picture, or None. Both grey and level.

    The box holds the wall behind the thing as well, a gate's hardly anything else: of the distances found in it the nearest that several
    pieces agree on is the thing's. `off_px` is what the calibration may be wrong by along a row: it is most of the sigma."""
    x0, y0, x1, y1 = box
    wide, most, got = x1 - x0, int(f * baseline / NEAREST_M), []
    tall, cols = min(TALL, max(8, int(y1 - y0))), 1 if wide < 3 * TALL else 7
    for c in range(cols):
        u0, u1 = x0 + wide * c / cols, x0 + wide * (c + 1) / cols
        pad = max(3., (WIDE - (u1 - u0)) / 2)
        a, b = max(0, int(u0 - pad)), min(left.shape[1], int(math.ceil(u1 + pad)))
        lo = max(0, a - most)
        for y in np.linspace(y0, y1 - tall, max(1, min(12, int((y1 - y0) / tall * 1.5)))).astype(int):
            y = max(2, min(left.shape[0] - tall - 3, y))
            piece = left[y:y + tall, a:b]
            if piece.size == 0 or piece.std() < 2. or b - lo <= b - a + 2:
                continue
            row = cv2.matchTemplate(right[y - 2:y + tall + 2, lo:b], piece, cv2.TM_CCOEFF_NORMED)
            v, u = np.unravel_index(int(row.argmax()), row.shape)
            best = float(row[v, u])
            apart = np.r_[row[v, :max(0, u - 6)], row[v, u + 7:]]
            if best < SURE or len(apart) and apart.max() > best - .05 or not 0 < u < row.shape[1] - 1:
                continue                                    # not found, or as well somewhere else
            before, m, after = (float(row[v, u + k]) for k in (-1, 0, 1))
            got.append(a - lo - u - .5 * (before - after) / (before - 2 * m + after - 1e-9))
    got = np.sort(np.array(got))[::-1]
    need = 1 if y1 - y0 < 2 * TALL else max(2, math.ceil(SHARE * len(got)))
    for d in got:
        near = got[np.abs(got - d) < 1. + .03 * d]
        if len(near) >= need and d >= LEAST_PX:
            d = float(np.median(near))
            spread = 1.48 * float(np.median(np.abs(near - d))) / math.sqrt(len(near))
            z = f * baseline / d
            return z, z * math.sqrt(MATCH_PX ** 2 + spread ** 2 + off_px ** 2) / d
    return None


def raw_from_level(K, D, turn, f, middle, size, n):
    """`(map x, map y)`: where in the raw picture each pixel of the level one comes from."""
    wide, tall = size
    x, y = np.meshgrid((np.arange(wide) - middle[0]) / f, (np.arange(tall) - middle[1]) / f)
    ray = np.stack([x, y, np.ones_like(x)], -1).reshape(-1, 3) @ np.asarray(turn, float)      # into the eye's own axes
    p = ray[:, :2] / ray[:, 2:]
    r = np.hypot(*p.T)
    s = np.minimum(n * r / np.sqrt(1 + r * r), .999)        # Snell: the ray in the air inside
    p = p * np.where(r > 1e-9, s / np.sqrt(1 - s * s) / np.maximum(r, 1e-9), n)[:, None]
    raw = cv2.projectPoints(np.column_stack([p, np.ones(len(p))]), np.zeros(3), np.zeros(3), np.asarray(K, float), np.asarray(D, float))[0]
    return tuple(raw[:, 0, i].reshape(tall, wide).astype(np.float32) for i in (0, 1))


class Pair:
    """Two eyes from their calibration in air: `{image_width, image_height, left: {K, D}, right: {K, D}, R, T_m, off_px}`, where a point
    of the left eye's axes is `R p + T` in the right one's, as OpenCV's stereoCalibrate says it."""

    def __init__(self, said: dict, medium: str = 'water'):
        n = 1.0 if medium == 'air' else N_WATER
        self.size = int(said['image_width']), int(said['image_height'])
        eyes = [(np.array(said[e]['K'], float).reshape(3, 3), np.array(said[e]['D'], float).ravel()) for e in ('left', 'right')]
        R, T = np.array(said['R'], float).reshape(3, 3), np.array(said['T_m'], float).ravel()
        self.baseline, self.off_px = float(np.linalg.norm(T)), float(said['off_px'])
        if not (.02 < self.baseline < 1. and abs(np.linalg.det(R) - 1.) < 1e-3 and T[0] < 0. and self.off_px >= 0.):
            raise ValueError(f'not a pair side by side, the right eye on the right: T {T.tolist()} m, off by {self.off_px} px')
        K = eyes[0][0]
        self.f, self.middle = K[0, 0] * n, (K[0, 2], K[1, 2])
        turn = cv2.stereoRectify(K, None, eyes[1][0], None, self.size, R, T.reshape(3, 1))[:2]
        self.turn, (self.rect, self.K_rect, _) = turn[0], rectifier_for(K, medium, eyes[0][1])
        self.maps = [raw_from_level(*eye, t, self.f, self.middle, self.size, n) for eye, t in zip(eyes, turn)]

    @classmethod
    def load(cls, path: str, medium: str = 'water'):
        with open(os.path.expanduser(path)) as f:
            return cls(json.load(f), medium)

    def level(self, left, right):
        for picture in (left, right):
            if picture.shape[1::-1] != self.size:
                raise ValueError(f'a picture of {picture.shape[1::-1]}, a calibration of {self.size}')
        return [cv2.remap(p, *m, cv2.INTER_LINEAR) for p, m in zip((left, right), self.maps)]

    def on_level(self, box):
        """A box `(cx, cy, w, h)` of the raw left picture on the level one, `(x0, y0, x1, y1)`, or None when it is not on it."""
        cx, cy, w, h = box
        edges = np.array([[cx - w / 2, cy], [cx + w / 2, cy], [cx, cy - h / 2], [cx, cy + h / 2]], float)
        p, k = (edges if self.rect is None else self.rect.rectify(edges)), self.K_rect
        ray = np.column_stack([(p[:, 0] - k[0][2]) / k[0][0], (p[:, 1] - k[1][2]) / k[1][1], np.ones(4)]) @ self.turn.T
        x, y = (ray[:, i] / ray[:, 2] * self.f + self.middle[i] for i in (0, 1))
        at = max(0., float(x[:2].min())), max(0., float(y[2:].min())), min(self.size[0], float(x[:2].max())), min(self.size[1], float(y[2:].max()))
        return at if at[2] - at[0] >= 1. and at[3] - at[1] >= 8. else None

    def range(self, left, right, box):
        """`(horizontal metres from the left eye, 1 sigma)` of the thing in the raw box, from two level pictures; or None."""
        at = self.on_level(box)
        got = at and distance(left, right, at, self.f, self.baseline, self.off_px)
        if not got:
            return None
        slant = math.hypot(1., ((at[0] + at[2]) / 2 - self.middle[0]) / self.f)
        return got[0] * slant, got[1] * slant
