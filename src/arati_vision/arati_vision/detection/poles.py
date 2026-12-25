"""Thin upright poles, found by adding up along their length.

A SAUVC flare is 16 mm wide and 0.8 m tall: at 3 m it is 3 px wide and 150 px long. A box
detector needs about 10 px of width (measured-bars, the P6 table), so it sees one within
0.9 m. The same pole darkens or lightens hundreds of pixels in a line, and a sum along the
line finds it several times further out.

One picture, at several widths:
  - a ridge: the strip is darker, in blue or in green, than the water on its left AND on its
    right (a wall's corner is darker than one side only). A pool's water is bright in those two,
    and paint of any colour but white lacks at least one, however well it is lit;
  - added up over `RUN_ROWS` at every small tilt, and judged against the picture's own
    spread at that height, so waves and tiles set their own bar;
  - runs that continue one another are one pole, from its foot to its top.
Its colour is how it differs from the water beside it: far away its own pixels are nearly
the water's. Pure numpy and cv2: no ROS here.
"""
import functools
import math
from typing import List, NamedTuple, Tuple

import cv2
import numpy as np

ROW_PX = 8             # rows of the picture averaged into one, at 640 wide
RUN_ROWS = 5           # of those added up at a time
WIDTHS_PX = (2, 3, 5, 8)
TILTS = np.linspace(-0.105, 0.105, 5)   # rad: the hull's roll, the lens at its sides, a pole that leans
CONTRAST = 0.01        # log: nine tenths of clear water differs from its sides by less
STRONG = 4.0           # a run this many times the usual starts a pole
WEAK = 1.5             # and it goes on through runs this far out
SHORTEST_ROWS = 7
EXPLAINED = 0.9        # of what shows of a pole, the share one of the size looked for must account for
MOST_ROWS = 120        # of a pole's rows, as many as its width and colour are read from
GAP_ROWS = 4           # parts of one pole this far apart are joined
BESIDE_PX = 7          # and lines this close are the same one
UNDER, OVER = 0.035, 0.028      # rad: with no height known, a pole's top is no further below a level line of
                       # sight than the one (floor lines are), its foot at least the other (floats are not)
FOCAL_BY_WIDTH = 0.886 # the forward lens in water, for a picture that comes without its calibration
SURE = 4.0             # what the best stretch of a pole stands out by, at least
SLENDER = 20.0         # a pole is this many times longer than wide, at least; a wall's marks are not


class Pole(NamedTuple):
    """A pole in the picture: its middle at the top and the foot, its width (px), how many
    times the usual it stands out by, and how much more of each colour comes from it than from the
    water beside it (B, G, R; -1 is none at all, 0 the same)."""
    top: Tuple[float, float]
    foot: Tuple[float, float]
    width: float
    score: float
    colour: Tuple[float, float, float]


class Level:
    """What the hull's lean and its height over the floor say of a picture.

    `rays` takes pixels, an array (n, 2), to where their lines of sight cross a plane one ahead
    of the lens: (to the right, down). `pitch` and `roll` are the board's, rad, nose up and right
    side down; `over` is the lens's height over the floor in metres, nan when nothing says it."""

    def __init__(self, rays, pitch=0.0, roll=0.0, over=math.nan):
        self.rays, self.over = rays, float(over)
        self.down = -math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)

    @classmethod
    def plain(cls, shape, pitch=0.0, roll=0.0, over=math.nan):
        """For a picture with no calibration: a pinhole in its middle."""
        middle, focal = (shape[1] / 2.0, shape[0] / 2.0), FOCAL_BY_WIDTH * shape[1]
        return cls(lambda at: (at - middle) / focal, pitch, roll, over)

    def falls(self, *at):
        """How far each line of sight falls for every metre it goes level."""
        ray = np.insert(np.asarray(self.rays(np.asarray(at, np.float64)), np.float64), 0, 1.0, axis=1)
        down = ray @ self.down
        return down / np.sqrt(np.maximum((ray ** 2).sum(1) - down ** 2, 1e-12))

    def stands(self, pole, tall, cut=False) -> bool:
        """Whether it can stand on the floor and be `tall` = (least, most) metres; without the height
        or a size, whether it crosses a level line of sight as what stands there and is tall does.
        `cut`: the picture ends before it does, so its foot is lower than it reads."""
        top, foot = self.falls(pole.top, pole.foot)
        if tall is None or not self.over > 0.0:
            return top <= UNDER and foot >= OVER
        return foot > 0.0 and (cut or tall[0] <= self.over * (1.0 - top / foot) <= tall[1])


def _ridge(log, w):
    """How much darker a strip `w` wide is than both its sides."""
    box = cv2.blur(log, (w, 1))
    off = w + max(1, w // 3)
    out = np.zeros_like(box)
    out[:, off + w:-off - w] = np.maximum(0.0, np.minimum(box[:, w:-2 * off - w], box[:, 2 * off + w:-w])
                                          - box[:, off + w:-off - w])
    return out


@functools.lru_cache(maxsize=4)
def _slides(n, wide):
    """For each tilt, the upright one first, the maps that stand its lines upright and that lean them again."""
    rows, cols = np.mgrid[0:n, 0:wide].astype(np.float32)
    out = []
    for k in sorted(range(len(TILTS)), key=lambda k: abs(TILTS[k])):
        slide = np.round(TILTS[k] * ROW_PX * (rows - n // 2)).astype(np.float32)
        out.append((k, *(cv2.convertMaps(cols + s, rows, cv2.CV_16SC2, nninterpolation=True)[0] for s in (slide, -slide))))
    return out


def _runs(ridge, best, at, width):
    """Put into `best` and `at` (width and tilt, as one number) the runs of this width that stand
    out further than what is there, in units of what the picture shows at that height anyway."""
    n, wide = ridge.shape
    usual = None
    for k, upright, leaning in _slides(n, wide):
        total = cv2.remap(ridge, upright, None, cv2.INTER_NEAREST, borderValue=0)
        total = cv2.blur(total, (1, RUN_ROWS), borderType=cv2.BORDER_CONSTANT)
        if usual is None:                       # the upright one comes first
            usual = np.maximum(CONTRAST, 2.0 * np.percentile(total, 75, axis=1))[:, None].astype(np.float32)
        total /= usual
        total = cv2.remap(total, leaning, None, cv2.INTER_NEAREST, borderValue=0)
        more = cv2.compare(total, best, cv2.CMP_GT)
        cv2.copyTo(total, more, best)
        at[more > 0] = width * len(TILTS) + k


def _follow(peak, r, x, lean):
    """The places of a run that goes on from (r, x) both ways, leaning `lean` px a row. `peak` is a list of rows."""
    places = [(r, int(round(x)))]
    for way in (-1, 1):
        rr, missed = r, 0
        while 0 <= rr + way < len(peak) and missed < 2:
            rr += way
            guess = x + lean * (rr - r)
            lo = max(0, int(round(guess)) - 2)
            near = peak[rr][lo:lo + 5]
            most = max(near, default=0.0)
            if most >= WEAK:
                # The nearest to the line of those about as good.
                places.append((rr, min((abs(lo + c - guess), lo + c) for c, v in enumerate(near) if v >= 0.8 * most)[1]))
                missed = 0
            else:
                missed += 1
    return sorted(places)


def _x(pole, y):
    (x0, y0), (x1, y1) = pole.top, pole.foot
    return x0 + (x1 - x0) * (y - y0) / (y1 - y0)


def _against(bgr, pole, y, x):
    """The picture `x` px beside the pole's line at rows `y`, against the water at that height,
    and how many columns at each end were taken for the water."""
    at = np.asarray(_x(pole, y), np.float32)[:, None] + x[None]
    strip = cv2.remap(bgr, at, np.repeat(y[:, None], len(x), 1), cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_REPLICATE).astype(np.float32) + 4.0
    side = len(x) // 6
    return strip / ((strip[:, :side].mean(1) + strip[:, -side:].mean(1))[:, None] / 2.0) - 1.0, side


def _ends(shows, falls, over, tall, cut=False):
    """The rows a pole runs from and to, given how much each row `shows` it (over 0) or not (under),
    and what share of the best stretch's evidence that one has.

    A stretch is as good as what its rows add up to. One of a known size, standing on the floor
    `over` metres down, is looked for beside the best of any size: a shadow or a tile joint in line
    with a flare adds little to it, and the other half of a gate's leg adds as much again."""
    n = len(shows)
    upto = np.concatenate(([0.0], np.cumsum(shows)))
    rows = np.unique(np.append(np.arange(0, n, max(1, n // 160)), n))
    top, foot = np.meshgrid(rows, rows, indexing='ij')
    adds = np.where(foot - top >= n // 10, upto[foot] - upto[top], -np.inf)
    best = float(adds.max())
    if tall is not None and over > 0.0:
        fall = falls[np.minimum(rows, n - 1)]
        with np.errstate(divide='ignore', invalid='ignore'):
            real = over * (1.0 - fall[:, None] / fall[None, :])
        fits = (real >= tall[0]) & (real <= tall[1])
        if cut:                             # what runs out of the picture goes on below it
            fits[:, -1] = True
        adds = np.where((fall[None, :] > 0.0) & fits, adds, -np.inf)
    k = int(adds.argmax())
    return int(top.flat[k]), int(foot.flat[k]), float(adds.flat[k]) / best if best > 0.0 else 0.0


def _measured(bgr, pole, scale, level, tall):
    """The pole with its ends, width and colour read off the full picture, or None when it is not
    `tall`: the sums that found it blur its ends by two rows of `ROW_PX`, and know its width only
    as one of `WIDTHS_PX`."""
    h = bgr.shape[0]
    reach, more = int(3 * pole.width) + 6, int(3 * ROW_PX * scale)
    (x0, y0), (x1, y1) = pole.top, pole.foot
    y = np.arange(max(0, int(y0) - more), min(h, int(y1) + more), dtype=np.float32)
    off, side = _against(bgr, pole, y, np.arange(-reach, reach + 1.0, dtype=np.float32))
    # Judged along its own colour: the water's unevenness has any.
    each = cv2.blur(off[:, side:-side].mean(1), (1, 5))
    own = np.median(each[(y >= y0 + more) & (y <= y1 - more)], 0) if y1 - y0 > 2 * more + 3 else np.median(each, 0)
    shows = np.clip(each @ own / max(float(own @ own), 1e-9), -0.5, 1.5) - 0.5
    falls = level.falls(*zip(_x(pole, y), y))
    a, b, share = _ends(shows, falls, level.over, tall, cut=y[-1] >= h - 1)
    if share < EXPLAINED or b - a < 3:
        return None
    y0, y1 = float(y[a]), float(y[b - 1]) + 1.0
    x0, x1 = _x(pole, y0), _x(pole, y1)
    y = y[a:b]
    x = np.arange(-reach, reach + 0.25, 0.25, dtype=np.float32)
    y = y[(y >= y0) & (y <= y1)]
    off, side = _against(bgr, pole, y[::max(1, len(y) // MOST_ROWS)], x)
    line = np.median(off, 0)
    one = line[:, np.abs(line).max(0).argmax()]
    lo = hi = at = int(np.abs(one).argmax())
    wide = one * np.sign(one[at]) >= abs(one[at]) / 2.0
    while lo > 0 and wide[lo - 1]:
        lo -= 1
    while hi < len(x) - 1 and wide[hi + 1]:
        hi += 1
    # A camera's colour is coarser than its light, so the whole strip is added up for it.
    colour = line[side:-side].sum(0) / (hi - lo + 1)
    return pole._replace(top=(float(x0), y0), foot=(float(x1), y1), width=(hi - lo + 1) * 0.25,
                         colour=tuple(float(c) for c in colour))


def _joined(poles, scale) -> List[Pole]:
    """One entry a pole, the surest first. Its two edges and its middle are found one by one, and
    so are its parts above and below something behind it."""
    out = []
    for p in sorted(poles, key=lambda p: -p.score * (p.foot[1] - p.top[1])):
        for k, q in enumerate(out):
            top, foot = max(p.top[1], q.top[1]), min(p.foot[1], q.foot[1])
            if top - foot > GAP_ROWS * ROW_PX * scale:
                continue
            y = (top + foot) / 2.0
            if abs(_x(p, y) - _x(q, y)) <= max(BESIDE_PX * scale, 1.5 * q.width, p.width):
                if foot <= top + ROW_PX * scale:        # end to end: one goes on where the other stops
                    ends = sorted((p.top, p.foot, q.top, q.foot), key=lambda e: e[1])
                    out[k] = q._replace(top=ends[0], foot=ends[-1])
                break
        else:
            out.append(p)
    return out


def find(bgr, level=None, strip=None, tall=None) -> List[Pole]:
    """The poles in a picture that can stand on the floor, the surest first. `level` is a `Level`,
    the hull taken as upright if None, and `tall` how many metres such a pole is, (least, most):
    a gate's leg, a mark on a wall and a line in the floor are then told from it by their size.

    `strip` is a pair of columns to look between, and costs that share of the whole picture."""
    level = level or Level.plain(bgr.shape)
    scale, whole = bgr.shape[1] / 640.0, bgr
    if strip is not None:
        left = int(max(0.0, strip[0]) / scale)
        wide = int(min(bgr.shape[1], strip[1]) / scale) - left
        left = int(round(left * scale))
        bgr = bgr[:, left:left + int(round(wide * scale))]
    else:
        left, wide = 0, 640
    high = int(round(ROW_PX * scale))
    n = bgr.shape[0] // high
    small = cv2.resize(bgr[:n * high], (bgr.shape[1], n), interpolation=cv2.INTER_AREA).astype(np.float32) \
        if scale == 1.0 else cv2.resize(bgr[:n * high].astype(np.float32), (wide, n), interpolation=cv2.INTER_AREA)
    log = np.log(small + 4.0)
    peak, at = np.zeros((n, wide), np.float32), np.zeros((n, wide), np.uint8)
    for k, w in enumerate(WIDTHS_PX):
        for channel in (0, 1):
            _runs(_ridge(log[..., channel], w), peak, at, k)
    free = np.ones_like(peak, bool)
    found, lines = [], peak.tolist()
    strong = np.flatnonzero(peak >= STRONG)
    for i in strong[np.argsort(-peak.ravel()[strong])]:
        r, x = divmod(int(i), wide)
        if not free[r, x]:
            continue
        lean = TILTS[at[r, x] % len(TILTS)] * ROW_PX
        # Follow it, lay a straight line through what was found, and follow that.
        for _ in range(3):
            places = _follow(lines, r, x, lean)
            if len(places) < 3:
                break
            row, col = (sum(p[k] for p in places) / len(places) for k in (0, 1))
            lean = sum((p[0] - row) * (p[1] - col) for p in places) / sum((p[0] - row) ** 2 for p in places)
            x = col + lean * (r - row)
        w = float(np.median([WIDTHS_PX[at[p] // len(TILTS)] for p in places]))
        reach = int(max(4, 1.5 * w)) + 1
        for rr in range(max(0, places[0][0] - 2), min(n, places[-1][0] + 3)):
            mid = int(round(x + lean * (rr - r)))
            free[rr, max(0, mid - reach):max(0, mid + reach + 1)] = False
        free[r, max(0, int(i) % wide - 1):int(i) % wide + 2] = False
        if len(places) < SHORTEST_ROWS or abs(lean) > 1.2 * TILTS[-1] * ROW_PX:
            continue
        top, foot = places[0][0], places[-1][0]
        found.append(Pole((left + (x + lean * (top - r) + .5) * scale, top * high),
                        (left + (x + lean * (foot - r) + .5) * scale, (foot + 1) * high),
                        w * scale, float(np.mean([peak[p] for p in places])), ()))
    out = []
    for p in _joined(found, scale):
        if p.score < SURE:
            continue
        if p.foot[1] - p.top[1] < SLENDER * p.width:
            continue
        p = _measured(whole, p, scale, level, tall)
        if p is not None and level.stands(p, tall, cut=p.foot[1] >= bgr.shape[0]):
            out.append(p)
    return out
