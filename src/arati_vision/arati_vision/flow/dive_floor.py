"""The floor's depth, measured by diving toward it.

Every speed and distance the downward camera gives is multiplied by the height
above the floor, and that height came from a pool depth somebody typed. A dive
measures it. Going down, the floor grows in the picture as 1/height, and the
barometer says by how many metres the hull went down. With y the height as a
fraction of the height at the start (the picture gives it: the inverse of the
growth so far),

    ln(floor - depth) = ln(height at the start) + ln y

at every sample, and only one floor makes that hold all the way down. No pool
depth goes in.

Three things had to be right for that to work, each measured (measured-bars 140):

  tilt      a camera that pitches sees the floor stretch without going down. The
            tracks are turned level with the board's attitude before the fit.
  tracker   LK reads a tilting patch a few hundredths of a pixel short, always
            inward, and over a dive that adds up to 2 % of height. The end frame
            is warped onto the start frame and tracked again: the second pass
            has almost no motion left to misread.
  slope     the floor under the end of the dive is not the floor under its start.
            Sideways travel widens the sigma by the slope a pool can have.
"""
from __future__ import annotations

import math
from typing import NamedTuple, Optional

import numpy as np

from .flow_math import solve_planar_motion

# Fewest tracks a growth is measured from, and the samples one fit holds: a longer
# run is thinned to half, which keeps its whole depth change.
MIN_TRACKS = 20
MAX_RUN = 40
# Heights the floor is looked for at, metres: even steps of 2 %.
_STEP = 0.02
_HEIGHTS = np.exp(np.arange(math.log(0.15), math.log(15.0), _STEP))
# The barometer's noise on one sample (metres, our Bar30 on ten pool descents) and
# its slow error between the two ends of a dive, which no number of samples averages
# out (2 cm each, against the camera's own path in seven harbour runs); then
# what the growth of one interval is wrong by beyond its own fit residual.
DEPTH_SIGMA_M = 0.010
DEPTH_DRIFT_M = 0.030
GROWTH_SIGMA = 1.0e-3
# Floor slope over the distance a dive drifts, one sigma.
SLOPE_SIGMA = 0.02
# Camera axes in body FRD (columns: image x, image y, lens), the bow at the top.
_CAMERA = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])


class Floor(NamedTuple):
    depth_m: float          # below the surface, where the barometer reads 0
    sigma_m: float
    dive_m: float           # how much depth change it stands on


def refine(gray0, gray1, p0, p1):
    """Tracks measured again with the motion taken out, or None.

    The end frame is warped back onto the start by the tracks' own homography and
    tracked over what is left. Any warp near the truth will do, because the result
    is carried through the same warp, so its own error cancels.
    """
    import cv2
    p0 = np.asarray(p0, np.float32).reshape(-1, 1, 2)
    if len(p0) < MIN_TRACKS:
        return None
    M, _ = cv2.findHomography(p0, np.asarray(p1, np.float32).reshape(-1, 1, 2), cv2.RANSAC, 1.5)
    if M is None:
        return None
    h, w = gray0.shape[:2]
    back = cv2.warpPerspective(gray1, M, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_REPLICATE)
    margin = 16
    there = cv2.perspectiveTransform(p0.astype(np.float64), M).reshape(-1, 2)
    keep = np.all((there > margin) & (there < [w - margin, h - margin]), axis=1)
    q, st, _ = cv2.calcOpticalFlowPyrLK(
        gray0, back, p0, p0.copy(), winSize=(21, 21), maxLevel=1,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.001),
        flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    if q is None:
        return None
    keep &= st.reshape(-1).astype(bool)
    keep &= np.linalg.norm((q - p0).reshape(-1, 2), axis=1) < 3.0
    if int(keep.sum()) < MIN_TRACKS:
        return None
    return (p0.reshape(-1, 2)[keep],
            cv2.perspectiveTransform(q[keep].astype(np.float64), M).reshape(-1, 2))


def level(rays, roll: float, pitch: float, top: float = 1.0, homography: bool = False):
    """Image rays (x, y at depth 1) as a camera pointing straight down would see them;
    with `homography`, the 3x3 that does it."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    tilt = (np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
            @ np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]]))
    C = _CAMERA @ np.diag([top, top, 1.])
    turn = C.T @ tilt @ C
    if homography:
        return turn
    v = np.column_stack([np.asarray(rays, float).reshape(-1, 2), np.ones(np.size(rays) // 2)]) @ turn.T
    return v[:, :2] / v[:, 2:]


def growth(rays0, rays1, f_px: float):
    """(ln growth, its sigma, shift in heights) between two level views, or None."""
    a, b = (np.asarray(r, float) * f_px for r in (rays0, rays1))
    m = solve_planar_motion(a, b, None, 1.0, cx=0.0, cy=0.0, min_points=MIN_TRACKS, ransac_px=0.5)
    if not m.ok or m.n_inliers < 0.5 * m.n_points or m.scale_rate <= -0.5:
        return None
    spread = math.sqrt(float(np.mean(np.sum((a - a.mean(0)) ** 2, axis=1))))
    if spread <= 0.0:
        return None
    s = max(m.residual_px, 0.03) * 1.5 / (spread * math.sqrt(m.n_inliers))
    return (math.log1p(m.scale_rate), math.hypot(s, GROWTH_SIGMA),
            math.hypot(m.dx_px, m.dy_px) / f_px)


class DiveFloor:
    """Adds up one unbroken run of intervals and says where the floor is.

    The model: ln(height) at each sample is ln(floor - depth), and the picture gives
    the same number up to one unknown offset. Growth errors and floor slope add up
    along the run (a random walk), barometer noise does not, and both are in one
    covariance. The floor is read off the likelihood of every height it could be at,
    so a dive too small to tell comes out as a wide sigma. A line fitted through the
    points instead reads low there, by up to 96 % in real water (measured-bars 140).

    A break (a lost anchor, a refused fit) starts a new run, because the growth
    across it is unknown. The best floor so far is kept through a break.
    """

    def __init__(self, depth_sigma: float = DEPTH_SIGMA_M):
        self.depth_sigma = depth_sigma
        self.best: Optional[Floor] = None
        self._travel = 0.0
        self._start()

    @property
    def floor(self) -> Optional[Floor]:
        """The best floor, its sigma widened by the ground covered since."""
        if self.best is None:
            return None
        return self.best._replace(
            sigma_m=math.hypot(self.best.sigma_m, SLOPE_SIGMA * self._travel))

    def moved(self, metres: float) -> None:
        self._travel += abs(metres)

    def _start(self) -> None:
        self._end = None
        self._l, self._d, self._w = [0.0], [], [0.0]    # ln height, depth, walk variance

    def add(self, t0: float, t1: float, g, depth0: float, depth1: float) -> Optional[Floor]:
        """One interval: `g` from `growth`, depths positive down. The floor, when known."""
        if g is None or not (math.isfinite(depth0) and math.isfinite(depth1)):
            self._start()
            return self.best
        if self._end is None or abs(t0 - self._end) > 1e-3:
            self._start()
            self._d = [depth0]
        ln_s, sigma, shift = g
        self._end = t1
        self._l.append(self._l[-1] - ln_s)
        self._d.append(depth1)
        self._w.append(sigma ** 2 + (SLOPE_SIGMA * shift) ** 2)
        if len(self._d) > MAX_RUN:
            self._w[2::2] = [a + b for a, b in zip(self._w[1::2], self._w[2::2])]
            del self._l[1:-1:2], self._d[1:-1:2], self._w[1:-1:2]
        got = self._fit()
        if got is not None and (self.best is None or got.sigma_m <= self.floor.sigma_m):
            self.best, self._travel = got, 0.0
        return self.best

    def _fit(self) -> Optional[Floor]:
        n = len(self._d)
        if n < 4 or np.ptp(self._d) < 5.0 * self.depth_sigma:
            return None
        ln_y, d = np.array(self._l), np.array(self._d)
        walk = np.cumsum([0.0] + self._w[1:])
        walk = np.minimum.outer(walk, walk)
        h = _HEIGHTS[:, None] + d[-1] - d                   # one row per height tried
        real = h.min(axis=1) > 0.0
        cost = np.full(len(_HEIGHTS), np.inf)
        h = h[real]
        cov = walk + np.eye(n) * ((self.depth_sigma / h) ** 2)[:, None, :]
        rhs = np.stack([ln_y - np.log(h), np.ones_like(h)], axis=-1)
        w = np.linalg.solve(cov, rhs)
        rr, ro, oo = (np.einsum('ij,ij->i', rhs[..., i], w[..., j])
                      for i, j in ((0, 0), (0, 1), (1, 1)))
        cost[real] = rr - ro ** 2 / oo
        low = float(cost.min())
        p = np.exp(-0.5 * (cost - low) / max(1.0, low / (n - 2)))
        p /= p.sum()
        if p[0] > 1e-3 or p[-1] > 1e-3:         # the dive does not bound the height
            return None
        height = float(p @ _HEIGHTS)
        dive = float(np.ptp(d))
        sigma = math.sqrt(float(p @ (_HEIGHTS - height) ** 2) + (_STEP * height) ** 2 / 12.0
                          + (height * DEPTH_DRIFT_M / dive) ** 2)
        return Floor(d[-1] + height, sigma, dive)
