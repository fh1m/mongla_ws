"""How much the floor grew between two pictures of a dive, over any floor that can be seen.

`dive_floor.py` turns growth and the depth sensor into the floor's depth. It was fed by the tracker,
which has nothing on big plain tiles and follows sunlight. Here each picture is levelled with the
board's attitude and two of them are compared, in two ways (measured-bars §164):

  quarters  each quarter's shift, read through moving light (whole_picture.py). How far the
            quarters moved apart is the growth. A tile too far is the same for all four, so a
            floor that repeats cannot fool it.
  the whole for a floor with a few lines and nothing else, where a quarter says nothing along its
            one line: the pictures are laid over each other, every pixel at once. How well the
            growth is known comes from the lines themselves, so one crossing is refused.

The second picture is first shrunk by the growth expected and what is left is measured, so the
expectation only has to be near: what it is wrong by comes back in the measurement.
"""
import math

import cv2
import numpy as np

from .whole_picture import AGREE_PX, WholePicture

WIDE = 640
SPREAD_PX = 0.35        # what a quarter's shift is off by, one sigma, after the last pass
KEPT_S = 0.6            # a picture is tried against later ones for this long before the run breaks
# Laying one over the other, at half size: the blurs it goes through (px), what counts as the
# brightest detail (sunlight is brighter, a line is not), the least the two must be alike, and the
# growth's error past which nothing is said.
BLURS = (4.0, 2.0, 1.0)
BRIGHTEST = 0.12
ALIKE = 0.35
UNSURE = 0.02


class DivePictures:
    def __init__(self, true_points, focals, middle):
        """`true_points(pixels)`: the same places with the lens and the port taken out, where the
        camera is a pinhole of `focals` and `middle` (px of the raw picture)."""
        self._true_points, self._focals, self._middle, self._shape = true_points, focals, middle, None
        self._whole = WholePicture(1.0)
        self._held = None

    def _resize(self, h, w):
        self._shape, k = (h, w), w / WIDE
        y, x = np.mgrid[:round(h / k), :WIDE].astype(np.float32)
        want = np.stack([(x + 0.5) * k - 0.5, (y + 0.5) * k - 0.5], -1).reshape(-1, 1, 2)
        at = want.copy()
        for _ in range(12):
            at += want - np.asarray(self._true_points(at), np.float32).reshape(at.shape)
        at = at.reshape(*x.shape, 2) / k + (0.5 / k - 0.5)
        self._u, self._v = at[..., 0], at[..., 1]
        self._size = x.shape[::-1]
        cx, cy = ((c + 0.5) / k - 0.5 for c in self._middle)
        self._k = np.array([[self._focals[0] / k, 0, cx], [0, self._focals[1] / k, cy], [0, 0, 1]])
        self._whole._resize(*x.shape)
        h2, w2 = x.shape[0] // 2, x.shape[1] // 2
        y, x = np.mgrid[:h2, :w2].astype(np.float32)
        self._x, self._y = x - (w2 - 1) / 2, y - (h2 - 1) / 2
        self._edge = cv2.createHanningWindow((w2, h2), cv2.CV_32F)

    def take(self, gray):
        """The picture, small and with the lens out, to give to `growth`."""
        if gray.shape[:2] != self._shape:
            self._resize(*gray.shape[:2])
        small = gray if gray.shape[1] == WIDE else cv2.resize(gray, self._size, interpolation=cv2.INTER_AREA)
        return cv2.remap(small, self._u, self._v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    def follow(self, gray, level, depth: float, t: float, height: float):
        """(t0, depth0, growth) from an earlier picture to this one; growth None when the run broke;
        None while there is nothing to say yet. `height`: near enough, above the floor now."""
        now = self.take(gray), level, depth, t
        if self._held is None or not 0.0 < t - self._held[3] <= KEPT_S:
            broke, self._held = self._held, now
            return None if broke is None else (broke[3], broke[2], None)
        before = self._held
        g = self.growth(before[0], before[1], now[0], level, (depth - before[2]) / max(height, 0.2))
        if g is None:
            return None
        self._held = now
        return before[3], before[2], g

    def growth(self, a, level_a, b, level_b, expected: float):
        """(ln growth, its sigma, shift in heights) from picture `a` to `b`, or None.

        `level_a`, `level_b`: 3x3, the camera's rays as one pointing straight down sees them."""
        inverse = np.linalg.inv(self._k)
        first, second = (self._k @ m @ inverse for m in (level_a, level_b))
        got = self._by_quarters(a, first, b, second, expected) or self._laid_over(a, first, b, second, expected)
        if got is None:
            return None
        p, sigma = got
        # The picture's middle is not the lens's axis: the shift is taken there, in heights.
        ax, ay = self._k[0, 2] - self._size[0] / 2, self._k[1, 2] - self._size[1] / 2
        shift = (p[0] + p[2] * ax - p[3] * ay, p[1] + p[3] * ax + p[2] * ay)
        return (math.log(math.hypot(1.0 + p[2], p[3])), sigma,
                math.hypot(shift[0] / self._k[0, 0], shift[1] / self._k[1, 1]))

    def _moved(self, p):
        """3x3: a place in the first picture to the second's; p = shift x, y (px), growth, turn."""
        cx, cy = self._size[0] / 2, self._size[1] / 2
        c, s = 1.0 + p[2], p[3]
        return np.array([[c, -s, cx - c * cx + s * cy + p[0]], [s, c, cy - s * cx - c * cy + p[1]], [0, 0, 1]])

    @staticmethod
    def _then(p, d):
        """Moved by d and then by p."""
        c, s = 1.0 + p[2], p[3]
        return np.array([p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1],
                         c * (1 + d[2]) - s * d[3] - 1.0, s * (1 + d[2]) + c * d[3]])

    def _by_quarters(self, a, to_a, b, to_b, expected):
        spectra = self._whole._spectra
        first = spectra(self._fine(a, to_a))
        p = np.array([0.0, 0.0, expected, 0.0])
        for _ in range(3):
            second = spectra(self._fine(b, np.linalg.inv(self._moved(p)) @ to_b))
            for votes, agree in zip(self._whole._votes, AGREE_PX):
                got = self._whole._motion(self._whole._surfaces(first, second, votes), agree)
                if got is not None:
                    break
            if got is None:
                return None
            d, rms = got
            p = self._then(p, d)
        if math.hypot(d[0], d[1]) > 1.0 or abs(d[2]) > 0.004:
            return None                                    # it did not settle
        return p, max(rms, SPREAD_PX) / (math.sqrt(3.0) * math.hypot(self._size[0] / 4, self._size[1] / 4))

    def _laid_over(self, a, to_a, b, to_b, expected):
        half, size = np.array([[0.5, 0, -0.25], [0, 0.5, -0.25], [0, 0, 1]]), (self._size[0] // 2, self._size[1] // 2)
        a, b = (cv2.resize(np.clip(self._whole._fine(u), -BRIGHTEST, BRIGHTEST), size, interpolation=cv2.INTER_AREA) for u in (a, b))

        def seen(picture, to):
            return cv2.warpPerspective(picture, half @ to @ np.linalg.inv(half), size, flags=cv2.INTER_LINEAR,
                                       borderMode=cv2.BORDER_REPLICATE)
        one, p = seen(a, to_a), np.array([0.0, 0.0, expected, 0.0])
        for n, blur in enumerate(BLURS):
            f = cv2.GaussianBlur(one, (0, 0), blur)
            fx, fy = cv2.Sobel(f, cv2.CV_32F, 1, 0, scale=0.125), cv2.Sobel(f, cv2.CV_32F, 0, 1, scale=0.125)
            for go in range(6 if n else 10):
                g = cv2.GaussianBlur(seen(b, np.linalg.inv(self._moved(p)) @ to_b), (0, 0), blur)
                if n == go == 0:                           # how far sideways: the whole of it at once
                    sx, sy = self._sideways(f, g)
                    p = self._then(p, (2 * sx, 2 * sy, 0.0, 0.0))
                    continue
                gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0, scale=0.125), cv2.Sobel(g, cv2.CV_32F, 0, 1, scale=0.125)
                rows = [(u * self._edge).ravel() for u in self._rows(fx, fy)], [(u * self._edge).ravel() for u in self._rows(gx, gy)]
                left, right = np.stack(rows[0]), np.stack(rows[1])
                # Noise is new in every picture, so in one's slopes against the other's it is gone.
                know = left @ right.T
                know = 0.5 * (know + know.T)
                sure = np.linalg.eigvalsh(know)
                if sure[0] < 0.01 * sure[-1]:
                    return None                            # something it could slide along unseen
                off = ((f - g) * self._edge).ravel()
                d = np.linalg.solve(know, 0.5 * (left + right) @ off)
                p = self._then(p, (2 * d[0], 2 * d[1], d[2] / self._lever, d[3] / self._lever))
                if abs(p[2] - expected) > 0.1 or abs(p[3]) > 0.1:
                    return None
                if np.abs(d).max() < 0.01:
                    break
        if np.abs(d).max() > 0.1:
            return None
        fw, gw = f * self._edge, g * self._edge
        alike = float((fw * gw).sum() / max(math.sqrt(float((fw * fw).sum() * (gw * gw).sum())), 1e-9))
        # Pixels nearer than the blur are off together, so there are fewer of them than there are.
        rms2 = float((off ** 2).sum() / (self._edge ** 2).sum()) * 4 * math.pi * blur ** 2
        sigma = 2.0 * math.sqrt(rms2 * np.linalg.inv(know)[2, 2]) / self._lever
        self.said = alike, sigma
        return (p, max(sigma, 0.002)) if alike > ALIKE and sigma < UNSURE else None

    @property
    def _lever(self):
        return self._size[0] / 8.0

    def _rows(self, gx, gy):
        k = 1.0 / self._lever
        return gx, gy, (gx * self._x + gy * self._y) * k, (gy * self._x - gx * self._y) * k

    def _sideways(self, f, g):
        """The shift (px) that lays `g` best over `f`."""
        c = cv2.idft(cv2.mulSpectrums(cv2.dft(g * self._edge), cv2.dft(f * self._edge), 0, conjB=True))
        h, w = c.shape
        y, x = divmod(int(np.argmax(c)), w)
        return x - w * (x > w // 2), y - h * (y > h // 2)

    def _fine(self, picture, homography):
        return self._whole._fine(cv2.warpPerspective(picture, homography, self._size, flags=cv2.INTER_LINEAR,
                                                     borderMode=cv2.BORDER_REPLICATE))
