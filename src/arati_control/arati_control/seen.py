"""What a camera saw, as the board is told it: which thing, where, and how sure.

One form for every camera (firmware `comms/sightings.h`):

  forward     a bearing, and a range read from the box when the thing's width is known
  stereo      a bearing and a measured range, with a smaller sigma
  downward    the thing itself, metres ahead and to the right of the middle of the hull (`placed`)

Only what was SEEN goes to the board. It keeps the places and does the predicting itself, with the
hull's own heading and way, so nothing here is smoothed, coasted or held.
"""
from __future__ import annotations

import math
import time
from typing import NamedTuple, Optional

from .fc.srot_protocol import KEEP_CLEAR_FROM

BEARING_SD = 0.01       # rad: a box's middle, and what the picture's time and the lens leave
RANGE_SD = 0.10         # of the range: a box reads the width of a thing about a tenth wrong


class Seen(NamedTuple):
    number: int             # which thing: `Teller.number`
    placed: bool            # False: bearing and range from the camera. True: ahead, right is the thing.
    bearing: float          # rad, + right of the bow
    range_m: float          # horizontal, from the camera; 0 = not known
    sd_1: float             # rad of bearing, or metres ahead
    sd_2: float             # metres of range, or metres to the right
    ahead: float            # metres from the middle of the hull: the camera, or the thing
    right: float

    def sane(self) -> bool:
        return (all(math.isfinite(float(v)) for v in self) and 1 <= self.number <= 255
                and abs(self.bearing) < math.pi / 2 and self.range_m >= 0.0 and self.sd_1 > 0.0
                and (self.sd_2 > 0.0 or not (self.placed or self.range_m)))


def by_bearing(number: int, bearing: float, range_m: Optional[float], lens, *,
               range_sd: Optional[float] = None) -> Seen:
    """From a camera that looks ahead, `lens` metres (ahead, right) of the middle of the hull."""
    away = float(range_m) if range_m and math.isfinite(range_m) and range_m > 0.0 else 0.0
    return Seen(number, False, float(bearing), away, BEARING_SD,
                float(range_sd or RANGE_SD * away), float(lens[0]), float(lens[1]))


def by_place(number: int, ahead: float, right: float, sd_ahead: float, sd_right: float) -> Seen:
    """From a camera that looks down: the thing itself."""
    return Seen(number, True, 0.0, 0.0, float(sd_ahead), float(sd_right), float(ahead), float(right))


class Teller:
    """Which boxes of a picture are told, and how often: the wire carries every camera and the flow.

    The thing a move flies to is told at `WANTED_HZ`, everything else at `OTHER_HZ`, so the board
    already knows where it is when a mission asks. Of several boxes of one name it is the one
    nearest to the last told, while that is fresh, else the largest: the board keeps ONE place for
    a name, and a place that jumps between two drums is neither.

    `number` gives each name its number, from 1, in the order they are met, for as long as the
    manager runs. The board only needs a sighting and a move to agree on it, and both come from
    here; no map of classes is kept, because the models change every day.
    """
    WANTED_HZ, OTHER_HZ = 15.0, 3.0
    SAME_S = 1.0            # the last told box of a name is followed for so long

    def __init__(self) -> None:
        self.wanted: str = ''
        self.numbers: dict[str, int] = {}
        self._last: dict[str, tuple] = {}       # name -> (when, middle x, middle y)
        self._given = 0

    def number(self, name) -> int:
        key = str(name).strip().lower()
        if not key:
            raise ValueError('which thing? target_class is empty')
        return self.numbers.setdefault(key, sum(n < KEEP_CLEAR_FROM for n in self.numbers.values()) + 1)

    def never(self, names) -> tuple:
        """Exactly these must not be touched from now on: the board keeps clear of a thing by its number. Returns the names that
        are new to it, and those that may be touched again. Either way the board begins their places anew."""
        want = {k for k in (str(n).strip().lower() for n in names) if k}
        had = {k for k, n in self.numbers.items() if n >= KEEP_CLEAR_FROM}
        new, free = sorted(want - had), sorted(had - want)
        for key in new:
            self.numbers[key] = self._fresh(True)
        for key in free:
            self.numbers[key] = self._fresh(False)
        return new, free

    def renew(self, name) -> int:
        """A new number for this thing: the board forgets the place it kept, and begins again with what is told next."""
        key = str(name).strip().lower()
        self.numbers[key] = self._fresh(self.numbers.get(key, 0) >= KEEP_CLEAR_FROM)
        return self.numbers[key]

    def _fresh(self, never: bool) -> int:
        """A number no thing has now, and none had lately."""
        while True:
            self._given += 1
            number = KEEP_CLEAR_FROM + self._given % 55 if never else 100 + self._given % 100
            if number not in self.numbers.values():
                return number

    def names(self) -> dict:
        return {n: name for name, n in self.numbers.items()}

    def last_told(self, name) -> str:
        """When this thing was last told, in words, for a move that did not find it."""
        got = self._last.get(str(name).strip().lower())
        return ('no camera has found it since the start (is the detector running, and does its model know it?)'
                if got is None else f'last told {time.monotonic() - got[0]:.1f} s ago')

    def choose(self, boxes, now: float):
        """Of `(name, cx, cy, w, h, score)` boxes, those to tell now. `now` is the picture's time."""
        by_name: dict[str, list] = {}
        for box in boxes:
            by_name.setdefault(str(box[0]).strip().lower(), []).append(box)
        out = []
        for name, some in by_name.items():
            when, x, y = self._last.get(name, (-math.inf, 0.0, 0.0))
            hz = self.WANTED_HZ if name == self.wanted else self.OTHER_HZ
            if now - when < 0.9 / hz:           # 0.9: pictures come on their own beat
                continue
            if now - when < self.SAME_S:
                box = min(some, key=lambda b: math.hypot(b[1] - x, b[2] - y))
            else:
                box = max(some, key=lambda b: b[3] * b[4])
            self._last[name] = (now, box[1], box[2])
            out.append(box)
        return out
