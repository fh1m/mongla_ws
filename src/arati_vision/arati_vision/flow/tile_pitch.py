"""How far apart the joints of big tiles are, from as few as two of them side by side.

`tile_grating.py` needs five tiles across the picture. Over an Olympic pool's 25 cm tiles, at the
heights Arati swims, two to four are in view and it reads nothing (measured-bars §161). Here each
joint is found by itself: a line that is dark along most of its length in view. The spacing counts
only when every joint it predicts is there and none is left over, so a hidden joint, a lane line or
a ripple of light gives no answer instead of a wrong one. Of tiles laid like bricks only the
unbroken joints count, so `tile_m` is the distance between those. Spacing is a slope, tile over height.
"""
import math
from typing import NamedTuple

import numpy as np

BIN = 0.004            # slope: a joint's width in the picture at WIDE
BINS = round(3.0 / BIN)
LONG = 0.5             # a joint is dark along this share of its length in view
BESIDE = 0.25          # and the floor a little beside it along less than this
CHORD = 0.25           # a line shorter than this in view (slope) is not judged
OFF = 0.012            # a joint is where the spacing puts it within this
LEAST = 0.05           # slope: closer joints are the grating's to read
BROKEN = 0.2           # joints this much less unbroken than those the other way stop at every row
SAME = 0.05            # the two ways agree on the spacing within this share


class Pitch(NamedTuple):
    pitch: float           # slope between two joints: tile size over height
    sigma: float
    angle: float           # rad, of one family's normal, x toward y, in [-45, 45) degrees
    joints: int

    def height_m(self, focal_px: float, tile_m: float) -> float:
        """Metres above the floor. The slope is free of the lens, so the focal length has no say."""
        return tile_m / self.pitch

    def heading_deg(self) -> float:
        """The hull's heading in the pool, modulo 90 degrees, as `tile_grating.Grating.heading_deg`."""
        return math.degrees(-self.angle) % 90.0


def _count(points, angle):
    """How many points lie at each place across `angle`, in BINs from -1.5 to 1.5, three together."""
    at = points @ np.array([math.cos(angle), math.sin(angle)], points.dtype)
    n = np.bincount(np.clip((at + 1.5) / BIN, 0, BINS - 1).astype(np.intp), minlength=BINS).astype(float)
    return np.convolve(n, (1, 1, 1), 'same')


def _squareness(points, angle):
    """How sharply the points pile up on lines square to `angle` and along it."""
    out = 0.0
    for a in (angle, angle + math.pi / 2):
        n = _count(points, a)
        out += float(n @ n)
    return out


def _joints(dark, every, angle, cell):
    """Where the joints square to `angle` are: (places, which BINs could be judged, how unbroken they are)."""
    at = (np.arange(BINS) + 0.5) * BIN - 1.5
    n, of = _count(dark, angle), _count(every, angle)
    judged = of * cell ** 2 >= CHORD * 3 * BIN
    share = np.where(judged, n / np.maximum(of, 1), 0.0)
    found, shares = [], []
    for i in np.nonzero(share >= LONG)[0]:
        near = share[max(i - 4, 0):i + 5]
        beside = min(share[max(i - 6, 0)], share[min(i + 6, len(share) - 1)])
        if share[i] < near.max() or beside > BESIDE or (found and at[i] - found[-1] < 5 * BIN):
            continue
        k = np.arange(max(i - 3, 0), min(i + 4, BINS))
        found.append(float(share[k] @ at[k] / share[k].sum()))
        shares.append(share[i])
    return found, judged, float(np.mean(shares)) if shares else 0.0


def _spacing(at, judged):
    """(spacing, sigma) that puts a joint at every place found and nowhere else in view; None when
    no spacing does, and () when too little is in view to say."""
    if len(at) < 2:
        return ()
    at = np.array(at)
    step = float(np.diff(at).min())
    if step < LEAST:
        return None
    k = np.round((at - at[0]) / step)
    if len(at) > 2:
        step = float(np.polyfit(k, at, 1)[0])
        k = np.round((at - at[0]) / step)
    zero = float(np.mean(at - k * step))
    if np.abs(at - zero - k * step).max() > OFF:
        return None
    seen = lambda x: judged[np.clip(((x + 1.5) / BIN).astype(int), 0, BINS - 1)]  # noqa: E731
    if not seen(np.arange(at[0], at[-1], step / 2)).all():
        return ()                                 # a lane line may hide the joint that halves it
    edges = np.nonzero(judged)[0][[0, -1]] * BIN - 1.5
    ahead = zero + step * np.arange(math.ceil((edges[0] + OFF - zero) / step), math.floor((edges[1] - OFF - zero) / step) + 1)
    if seen(ahead).sum() > len(at):
        return None                               # one is missing: not a joint's spacing
    return step, 0.3 * BIN / math.sqrt(float(np.square(k - k.mean()).sum()))


def read(dark, every, cell: float):
    """The tiles' Pitch, or None. `dark` and `every` are (n, 2) slopes, x and y over the distance down:
    the places on thin dark lines, and all the places of open floor in view, `cell` apart."""
    if len(dark) < 50:
        return None
    some = dark[::max(1, len(dark) // 1500)]
    best = 0.0
    for step, reach in ((1.0, 45), (0.1, 10)):
        tried = best + np.radians(np.arange(-reach, reach) * step)
        best = float(tried[int(np.argmax([_squareness(some, a) for a in tried]))])
    ways = []
    for a in (best, best + math.pi / 2):
        at, judged, whole = _joints(dark, every, a, cell)
        ways.append((_spacing(at, judged), len(at), whole))
    ways.sort(key=lambda way: -way[2])
    (one, n, whole), (other, m, broken) = ways
    if one and whole >= broken + BROKEN:
        m, other = 0, ()                          # laid like bricks: the joints across stop at every row
    if one is None or other is None or not (one or other):
        return None                               # lines that no one spacing explains
    if one and other and abs(one[0] / other[0] - 1.0) > SAME:
        return None
    got = [way for way in (one, other) if way]
    w = np.array([1.0 / s ** 2 for _, s in got])
    angle = (best + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return Pitch(float(w @ [p for p, _ in got] / w.sum()), float(w.sum() ** -0.5), angle, n * bool(one) + m * bool(other))
