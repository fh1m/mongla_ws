"""The bottom camera's picture as a pinhole camera would have taken it: the lens and the port out."""
import cv2
import numpy as np


class Pinhole:
    def __init__(self, true_points, focals, middle, wide: int):
        """`true_points(pixels)`: the same places with the lens and the port taken out, where the
        camera is a pinhole of `focals` and `middle` (px of the raw picture). `wide`: of the pictures made."""
        self._true_points, self._focals, self._middle, self._wide = true_points, focals, middle, wide
        self._shape = None
        self.k = None               # 3x3 of the pictures made

    def _resize(self, h, w):
        self._shape, k = (h, w), w / self._wide
        y, x = np.mgrid[:round(h / k), :self._wide].astype(np.float32)
        want = np.stack([(x + 0.5) * k - 0.5, (y + 0.5) * k - 0.5], -1).reshape(-1, 1, 2)
        at = want.copy()
        for _ in range(12):
            at += want - np.asarray(self._true_points(at), np.float32).reshape(at.shape)
        at = at.reshape(*x.shape, 2) / k + (0.5 / k - 0.5)
        self._u, self._v = at[..., 0], at[..., 1]
        self.size = x.shape[::-1]
        cx, cy = ((c + 0.5) / k - 0.5 for c in self._middle)
        self.k = np.array([[self._focals[0] / k, 0, cx], [0, self._focals[1] / k, cy], [0, 0, 1]])

    def take(self, gray):
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        small = gray if gray.shape[1] == self._wide else cv2.resize(gray, self.size, interpolation=cv2.INTER_AREA)
        return cv2.remap(small, self._u, self._v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
