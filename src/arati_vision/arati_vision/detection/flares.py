"""SAUVC's bump flares as detections, from the poles in the picture (`poles.py`).

A model's box needs about 10 px of width, which a 16 mm flare has within 0.9 m. A pole is
found down to 2 or 3 px, so at about 3 to 4 m (measured-bars §159). The names are the model's
own (`flare_red`, `flare_yellow`, `flare_blue`), so nothing that uses a detection changes, and
where the model has a box, the model's is kept: near by it is the better one.
"""
import math

from .detector import Detection
from .poles import find

NAMES = ('flare_red', 'flare_yellow', 'flare_blue')
TALL_BY_WIDE = 0.8 / 0.016      # a flare's height over its width (SAUVC rulebook)
MISSING = 0.04                  # the share of the water's blue or green a flare lacks, at least
PLAINLY = 0.15                  # a white pole never lacked this much (0.09 at most, of 41)
LACKS = 0.4                     # below that, this much of the red it gains, at least: white, 0.17
YELLOW_RED, RED_BLUE = 0.6, 1.5 # green missing over blue missing: about 0.4, 1.0 and 1.9 for the three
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


def flares_in(frame, names, pitch=0.0):
    """The flares called one of `names` in a picture taken at `pitch`, as detections."""
    h, w = frame.shape[:2]
    out = []
    for p in find(frame, horizon(h, w, pitch)):
        name = name_of(p.colour)
        if name not in names:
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
    """The model's detections, and the flares it has no box on."""
    boxes = [d.xyxy for d in detections if d.class_name.lower() in NAMES]
    return detections + [f for f in flares if not any(b[0] - BESIDE_PX <= f.cx <= b[2] + BESIDE_PX for b in boxes)]
