"""Where a thing stands, from many pictures of it laid on the path, and bringing the hull in line with it.

A hull in waves swings its bow five or ten degrees and a picture is a tenth of a second old when it
is read, so steering until a box is 20 px from the middle chases the swing: on 2026-12-25 a flare
4 m away was seen 442 times and never centred in 75 s (simulated board). Each picture put where the
hull stood and pointed when it was taken gives the same place every time, and a measured leg goes
where it is told to 1 to 3 cm. So: look, and then move once.
"""
from __future__ import annotations

import math
import time as _time
from typing import NamedTuple

from .swim import SPEED_MPS, swim

LOOK_S = 1.2          # pictures of it are gathered for this long
SURE = 4              # and so many must agree
SAME_M, SAME_DEG = 0.3, 4.0     # to this much of its range, or this much aside
TURN_DEG = 3.0        # less than this is swum aside instead: the board holds no heading finer in waves


class Stand(NamedTuple):
    """From the middle of the hull, along the heading it holds."""
    ahead_m: float
    right_m: float
    pictures: int

    @property
    def right_deg(self) -> float:
        return math.degrees(math.atan2(self.right_m, self.ahead_m))


def where_it_stands(arati, name: str, camera: str, width_m: float, seconds: float = LOOK_S):
    """The `Stand` of what `name` is called, or None: not seen often enough, or no path to put it on."""
    key, places = str(name).strip().lower(), []
    lens_ahead, lens_right, _ = arati._lens_on_hull(camera)

    def saw(t, records):
        boxes = [r for r in records if r[0] == key]
        here = arati.travel_at(t) if boxes else None
        # The widest: of two boxes of one kind it is the nearer, or the whole one.
        got = arati._box_place(camera, max(boxes, key=lambda r: r[3]), width_m) if here and here.samples else None
        if got is None:
            return
        h, a = math.radians(here.heading_deg), math.radians(got[2])
        x, y = lens_ahead + got[0] * math.cos(a), lens_right + got[0] * math.sin(a)
        places.append((here.x_m + x * math.cos(h) - y * math.sin(h),
                       here.y_m + x * math.sin(h) + y * math.cos(h), here.run))
    arati.tell_detections(camera, saw)
    try:
        end = _time.monotonic() + seconds
        while _time.monotonic() < end:
            if arati.travel() is None:          # waits, and hands `saw` what came meanwhile
                return None
    finally:
        arati.stop_telling(camera, saw)
    here, held = arati.travel(), arati.held_heading()
    if here is None or not math.isfinite(held):
        return None
    h = math.radians(held)
    seen = sorted(_aside((x - here.x_m) * math.cos(h) + (y - here.y_m) * math.sin(h),
                         (y - here.y_m) * math.cos(h) - (x - here.x_m) * math.sin(h))
                  for x, y, run in places if run == here.run)
    if len(seen) < SURE:
        return None
    aside, _ = seen[len(seen) // 2]
    far = sorted(r for a, r in seen if abs(a - aside) < SAME_DEG)
    if 2 * len(far) < len(seen) or len(far) < SURE:     # two things of one name, or a box that jumps
        return None
    away = far[len(far) // 2]
    if 2 * sum(abs(r - away) < SAME_M * away for r in far) < len(far):
        return None
    a = math.radians(aside)
    return Stand(away * math.cos(a), away * math.sin(a), len(far))


def _aside(ahead: float, right: float) -> tuple:
    return math.degrees(math.atan2(right, ahead)), math.hypot(ahead, right)


def in_line(arati, stand: Stand, *, turn: bool, near_m: float, speed_mps: float = SPEED_MPS, clear=None) -> float:
    """One move that brings what stands there dead ahead. Returns the metres still aside.

    With `turn` the bow is turned to it, for what has no front; without, the hull swims
    sideways and keeps its heading, for what must be met square. Less than `near_m` is left.
    """
    if turn and abs(stand.right_deg) > TURN_DEG:
        (arati.yaw_right if stand.right_m > 0 else arati.yaw_left)(abs(stand.right_deg))
        return 0.0
    if abs(stand.right_m) <= near_m:
        return stand.right_m
    if clear is not None and clear.beside(stand.right_m):
        return stand.right_m
    left, _ = swim(arati, stand.right_m, speed_mps, axis='sway')
    return left
