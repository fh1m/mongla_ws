"""How much the floor grew between two pictures of a dive, over any floor that can be seen.

`dive_floor.py` turns growth and the depth sensor into the floor's depth. It was fed by the tracker,
which has nothing on big plain tiles and follows sunlight. Here each picture is levelled with the
board's attitude and two of them are compared, in two ways (measured-bars §164):

  quarters  each quarter's shift, read through moving light (`Quarters`). How far the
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

from .pinhole import Pinhole

WIDE = 640
FINE_SIGMA_PX = 2.5     # the local mean is taken out at this blur: slow light goes with it
# The detail that votes (cycles a pixel), the first that gives an answer. Coarser is the light's and finer
# the camera's noise; but a floor far off or in clean water is read by all of it (measured-bars §158).
VOTES = ((0.05, 0.15), (0.0, 1.0))
AGREE_PX = (0.5, 1.0)   # three quarters fit one motion within this for each of VOTES (px, rms)
WARP_MAX = 0.06         # the most two pictures may differ by in turn (rad) and scale, after the expected growth
SPREAD_PX = 0.35        # what a quarter's shift is off by, one sigma, after the last pass
KEPT_S = 0.6            # a picture is tried against later ones for this long before the run breaks
# Laying one over the other, at half size: the blurs it goes through (px), what counts as the
# brightest detail (sunlight is brighter, a line is not), the least the two must be alike, and the
# growth's error past which nothing is said.
BLURS = (4.0, 2.0, 1.0)
BRIGHTEST = 0.12
ALIKE = 0.35
UNSURE = 0.02


def fine(gray):
    """The picture against its local mean."""
    f = gray.astype(np.float32)
    return f / np.maximum(cv2.GaussianBlur(f, (0, 0), FINE_SIGMA_PX), 4.0) - 1.0


class Quarters:
    """How the four quarters of a picture moved, each read by itself, and the one motion three of them fit."""

    def __init__(self, h, w):
        self._th, self._tw = 32 * (h // 64), 32 * (w // 64)
        self._taper = cv2.createHanningWindow((self._tw, self._th), cv2.CV_32F)
        y0, x0 = (h // 2 - self._th) // 2, (w // 2 - self._tw) // 2
        fy, fx = np.meshgrid(np.fft.fftfreq(self._th), np.fft.fftfreq(self._tw), indexing='ij')
        size = np.hypot(fy, fx) * w / 640.0
        self.votes = [cv2.merge([((size >= lo) & (size <= hi)).astype(np.float32)] * 2) for lo, hi in VOTES]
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

    def spectra(self, fine):
        """The four quarters' spectra, every frequency at the same strength: light has no detail finer
        than the sun's blurred disc and the floor has, so the floor wins by numbers."""
        out = []
        for y, x in self._at:
            q = cv2.dft(fine[y:y + self._th, x:x + self._tw] * self._taper,
                        flags=cv2.DFT_COMPLEX_OUTPUT)
            re, im = cv2.split(q)
            size = cv2.max(cv2.magnitude(re, im), 1e-9)
            out.append(cv2.merge((cv2.divide(re, size), cv2.divide(im, size))))
        return out

    def surfaces(self, a, b, votes):
        """For each quarter, how well every shift from spectra `a` to `b` matches."""
        return [cv2.dft(cv2.mulSpectrums(fb, fa, 0, conjB=True) * votes,
                        flags=cv2.DFT_INVERSE | cv2.DFT_REAL_OUTPUT) for fa, fb in zip(a, b)]

    def motion(self, surfaces, agree):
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
            if abs(fit[2]) <= WARP_MAX and abs(fit[3]) <= WARP_MAX and (best is None or rms < best[1]):
                best = fit, rms
        return best if best is not None and best[1] <= agree else None


class DivePictures:
    def __init__(self, true_points, focals, middle):
        """The arguments are those of `Pinhole`."""
        self._lens, self._size = Pinhole(true_points, focals, middle, WIDE), None
        self._held = None

    def take(self, gray):
        """The picture, small and with the lens out, to give to `growth`."""
        got = self._lens.take(gray)
        if self._size != self._lens.size:
            self._size, self._k = self._lens.size, self._lens.k
            self._quarters = Quarters(*got.shape)
            h2, w2 = got.shape[0] // 2, got.shape[1] // 2
            y, x = np.mgrid[:h2, :w2].astype(np.float32)
            self._x, self._y = x - (w2 - 1) / 2, y - (h2 - 1) / 2
            self._edge = cv2.createHanningWindow((w2, h2), cv2.CV_32F)
        return got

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
        spectra = self._quarters.spectra
        first = spectra(self._fine(a, to_a))
        p = np.array([0.0, 0.0, expected, 0.0])
        for _ in range(3):
            second = spectra(self._fine(b, np.linalg.inv(self._moved(p)) @ to_b))
            for votes, agree in zip(self._quarters.votes, AGREE_PX):
                got = self._quarters.motion(self._quarters.surfaces(first, second, votes), agree)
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
        a, b = (cv2.resize(np.clip(fine(u), -BRIGHTEST, BRIGHTEST), size, interpolation=cv2.INTER_AREA) for u in (a, b))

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
        return fine(cv2.warpPerspective(picture, homography, self._size, flags=cv2.INTER_LINEAR,
                                                     borderMode=cv2.BORDER_REPLICATE))
