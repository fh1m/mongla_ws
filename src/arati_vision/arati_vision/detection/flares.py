"""SAUVC's bump flares as detections, from the poles in the picture (`poles.py`).

A model's box needs about 10 px of width, which a 16 mm flare has within 0.9 m. A pole is
found down to 2 or 3 px, so at about 4 m (measured-bars §159). The names are the model's
own (`flare_red`, `flare_yellow`, `flare_blue`), so nothing that uses a detection changes, and
where the model has a box, the model's is kept: near by it is the better one.
"""
import math
from dataclasses import replace

from .detector import Detection
from .poles import find

NAMES = ('flare_red', 'flare_yellow', 'flare_blue')
TALL_BY_WIDE = 0.8 / 0.016      # a flare's height over its width (SAUVC rulebook)
THINNEST = 0.5                  # of the width its height makes due: 0.62 at least on real ones, a wall's tile joints 0.3 at most
MISSING = 0.04                  # the share of the water's blue or green a flare lacks, at least
PLAINLY = 0.15                  # a white pole never lacked this much (0.11 at most, of 21)
LACKS = 0.4                     # below that, this much of the red it gains, at least: white, 0.17
YELLOW_RED, RED_BLUE = 0.58, 1.5 # green missing over blue missing: about 0.4, 1.0 and 1.9 for the three
BESIDE_PX = 5                   # a pole this close to the model's box is the same one
FOCAL_BY_WIDTH = 0.886          # the forward lens in water; it only places the horizon


def name_of(colour):
    """The flare a pole is, from what it lacks beside the water behind it (B, G, R), or None.

    Pool water is bright in blue and green, and takes both at about the same rate, so the ratio
    of what is missing of each is the paint's at any distance. Red paint gives back neither,
    yellow gives back green, blue gives back blue. White gives back all, so what sets it apart
    is the red the water behind has lost: it is no flare."""
    blue, green = -colour[0], -colour[1]
    if max(blue, green) < max(MISSING, min(PLAINLY, LACKS * colour[2])):
        return None
    if green < YELLOW_RED * blue:
        return 'flare_yellow'
    return 'flare_red' if green < RED_BLUE * blue else 'flare_blue'


def horizon(height, width, pitch):
    """The row of a level line of sight; `pitch` rad, nose up positive."""
    return height / 2.0 + FOCAL_BY_WIDTH * width * math.tan(pitch)


def wanted(classes):
    """The flares among the classes asked for; none when every class is (it costs a search)."""
    return {c.strip().lower() for c in classes or ()} & set(NAMES)


def flares_in(frame, names, pitch=0.0, strip=None):
    """The flares called one of `names` in a picture taken at `pitch`, as detections; between the columns `strip` alone when given."""
    h, w = frame.shape[:2]
    out = []
    for p in find(frame, horizon(h, w, pitch), strip):
        name = name_of(p.colour)
        # Cut off by the picture it is taller still, so due no less.
        if name not in names or p.width < THINNEST * (p.foot[1] - p.top[1]) / TALL_BY_WIDE:
            continue
        # A pole that ends inside the picture is as wide as its height says, which is read
        # far better than 2 or 3 px are. One cut off by the picture has only its width.
        cut = p.top[1] < 0.03 * h or p.foot[1] > 0.97 * h
        half = 0.5 * (p.width if cut else (p.foot[1] - p.top[1]) / TALL_BY_WIDE)
        x = (p.top[0] + p.foot[0]) / 2.0
        out.append(Detection(class_id=NAMES.index(name), class_name=name,
                             score=min(0.95, 0.5 + p.score / 60.0),
                             xyxy=(x - half, p.top[1], x + half, p.foot[1])))
    return out


def with_flares(detections, flares):
    """The model's detections and the poles found, each flare once, every one as wide as its pole.

    A model boxes a flare with the foot it stands on, 0.22 m of plate under 16 mm of pole, and
    a range is read from a box's width: such a box put a flare 4 m away at 1.3 m, and the bow
    bumped water. So the pole's own box is taken where there is one, and the model's is drawn
    in to what its height says. Cut off by the picture, that is the least it can be wide, so
    the flare is then no farther than it reads."""
    out, left = [], list(flares)
    for d in detections:
        if d.class_name.lower() in NAMES:
            x0, y0, x1, y1 = d.xyxy
            same = [f for f in left if x0 - BESIDE_PX <= f.cx <= x1 + BESIDE_PX]
            left = [f for f in left if f not in same]
            pole = max((f for f in same if f.class_name == d.class_name.lower()), key=lambda f: f.score, default=None)
            half = 0.5 * (y1 - y0) / TALL_BY_WIDE
            d = replace(d, xyxy=(d.cx - half, y0, d.cx + half, y1) if pole is None or pole.xyxy[3] - pole.xyxy[1] < 0.7 * (y1 - y0)
                        else pole.xyxy)
        out.append(d)
    return out + left
