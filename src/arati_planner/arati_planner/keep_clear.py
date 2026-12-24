"""Legs that go round what must not be touched: SAUVC's orange flare ends the attempt.

    clear = KeepClear(arati, {'orange_flare': 0.15})
    ahead = Ahead(arati, 14.0, clear=clear)
    arati.vision.through('final_gate', width=1.5, fallback=ahead, clear=clear)

The forward camera says where a thing of known width stands, by its range and bearing, and the
downward camera's path remembers it: it has left the picture long before the hull is past it.
Seen again from nearer, it is known better. Nothing here is asked of the board but measured legs.

It knows only what was seen. A thing the detector misses is not gone round, and with no floor
speed there is no path to put it on: then a leg is flown as it was asked, and the log says so.
"""
from __future__ import annotations

import math
import time as _time

from .client import MoveFailed, MoveRejected
from .swim import SPEED_MPS, swim

# The hull at SAUVC's widest: 0.16 m to a roll pod, 0.35 m to the bow or the stern.
HULL_ASIDE_M, HULL_ENDS_M = 0.16, 0.35


class Seen:
    """One thing on the path's map: sightings, the nearer the heavier."""

    def __init__(self):
        self.n, self.w, self.x, self.y, self.sigma = 0, 0.0, 0.0, 0.0, math.inf

    def add(self, x: float, y: float, sigma: float) -> None:
        w = 1.0 / max(sigma, 0.02) ** 2
        self.x += (x - self.x) * w / (self.w + w)
        self.y += (y - self.y) * w / (self.w + w)
        self.w, self.n = self.w + w, self.n + 1
        self.sigma = min(self.sigma, sigma)     # its best look, never better by looking again: a box errs one way


class KeepClear:
    GAP_M = 0.35      # water left between the hull and the thing: a hull swings and a box errs
    STEP_M = 2.0      # looked for again this often until one has been passed
    LOOK_S = 1.0      # a thin pole is not in every picture
    SURE = 3          # sightings that make it one: a single box can be anything
    SAME_M = 1.0      # sightings this near each other, or nearer than their sigma, are one thing
    BOX_PX = 2.0      # how well a detector's box says a pole's width
    FAR_M = 0.35      # a range no better than this says nothing yet: 5.4 m from a 15 cm pole

    def __init__(self, arati, widths: dict):
        self.arati, self.widths = arati, {str(k).strip().lower(): float(v) for k, v in widths.items()}
        self.things, self._run = [], None
        arati.tell_detections('forward', self._saw)

    # ---- where they stand

    def look(self, seconds: float | None = None) -> None:
        """Hold still for a second of pictures. Those taken on a leg are put on the map as well."""
        end = _time.monotonic() + (self.LOOK_S if seconds is None else seconds)
        while True:
            here = self.arati.travel()                  # waits, and hands `_saw` what came meanwhile
            if here is None or not here.samples:
                self.arati.log.warning('[CLEAR] no path from the downward camera: nothing can be gone round')
                return
            if _time.monotonic() >= end:
                return

    def _saw(self, t: float, records) -> None:
        """One picture taken at `t`: its boxes, put where the hull was then."""
        boxes = [(r, self.widths[r[0]]) for r in records if r[0] in self.widths]
        here = self.arati.travel_at(t) if boxes else None
        if here is None or not here.samples:
            return
        if here.run != self._run:                       # another arm: the old places mean nothing now
            self._run, self.things = here.run, []
        ahead, right, _ = self.arati._lens_on_hull('forward')
        h = math.radians(here.heading_deg)
        for box, width in boxes:
            got = self.arati._box_place('forward', box, width)
            if got is None or self.BOX_PX * got[1] > self.FAR_M:
                continue
            far, sigma, aside = got[0], got[1], math.radians(got[2])
            a, c = ahead + far * math.cos(aside), right + far * math.sin(aside)
            self._put(here.x_m + a * math.cos(h) - c * math.sin(h),
                      here.y_m + a * math.sin(h) + c * math.cos(h), self.BOX_PX * sigma)

    def _put(self, x: float, y: float, sigma: float) -> None:
        near = [t for t in self.things
                if math.hypot(t.x - x, t.y - y) < max(self.SAME_M, 2.0 * sigma, 2.0 * t.sigma)]
        thing = min(near, key=lambda t: math.hypot(t.x - x, t.y - y)) if near else Seen()
        thing.add(x, y, sigma)
        if not near:
            self.things.append(thing)
        if thing.n == self.SURE:
            self.arati.log.info(f'[CLEAR] something not to be touched, at {thing.x:.1f}, {thing.y:+.1f} m '
                                f'on the path +/- {thing.sigma:.1f}')

    def places(self) -> list:
        """`(forward, right)` metres to each thing from the hull, along the heading held."""
        here = self.arati.travel() if any(t.n >= self.SURE for t in self.things) else None
        return self._from(here, self.arati.held_heading()) if here else []

    def _from(self, here, held_deg: float) -> list:
        if here is None or here.run != self._run:
            return []
        h = math.radians(held_deg)                          # a leg goes along this, not along the bow
        return [((t.x - here.x_m) * math.cos(h) + (t.y - here.y_m) * math.sin(h),
                 (t.y - here.y_m) * math.cos(h) - (t.x - here.x_m) * math.sin(h))
                for t in self.things if t.n >= self.SURE]

    # ---- the leg

    def swim(self, metres: float, speed_mps: float = SPEED_MPS) -> tuple:
        """`swim`, ahead only, round what stands in the way: `(left_m, refused)` as there.

        It steps aside, to the side that is nearer to clear, and goes on until the stern is past.
        So it can end further on than asked, never beside the thing: whoever centres on a gate
        next moves sideways.
        """
        left = float(metres)
        while left > 0.0:
            self.look()
            at = self._in_the_way(left)
            if at is None:
                step = left if any(a < 0.0 for a, _ in self.places()) else min(left, self.STEP_M)
            else:
                ahead, right, keep = at
                past = ahead + HULL_ENDS_M + self._half() + self.GAP_M + 0.05
                if abs(right) < keep:
                    aside = -math.copysign(keep - abs(right), right)
                    self.arati.log.info(f'[CLEAR] {ahead:.1f} m ahead and {right:+.2f} m to the right of the '
                                        f'line: {aside:+.2f} m aside, and past it')
                    missed, _ = swim(self.arati, aside, speed_mps, axis='sway')
                    if abs(missed) > self.GAP_M / 2.0:
                        self.arati.log.warning('[CLEAR] could not step aside: not going on')
                        return left, False
                step = min(past, self.STEP_M)
                left = max(left, past)
            short, refused = self._step(step, speed_mps)
            left -= step - short
            if short and refused is not None:
                return left, refused
        return 0.0, False

    def _step(self, step: float, speed_mps: float) -> tuple:
        """`swim`, stopped the moment something new is seen to stand in it: `refused` is None then."""
        return self.guard(step, lambda: swim(self.arati, step, speed_mps))

    def guard(self, step: float, fly) -> tuple:
        """`fly()`, which goes `step` ahead and returns `(left_m, refused)`, stopped the same way."""
        mark, held, client = self.arati.travel(), self.arati.held_heading(), self.arati.client

        def rest(here) -> float:
            leg = here.since(mark) if here and mark else None
            return step - leg.forward_m if leg else step

        def seen() -> bool:
            here = self.arati.travel_at()
            return self._in_the_way(max(0.0, rest(here)), self._from(here, held)) is not None
        client.stop_when = seen if self._in_the_way(step) is None else None
        try:
            return fly()
        except (MoveFailed, MoveRejected) as exc:
            if client.stop_when is None or not seen():
                raise
            self.arati.log.info(f'[CLEAR] something in the way, seen on the leg: stopped ({exc})')
        finally:
            client.stop_when = None
        return max(0.01, rest(self.arati.travel())), None

    def blocked(self, metres: float) -> bool:
        """Whether something known stands in the next `metres`: do not go on without `swim`."""
        return self._in_the_way(metres) is not None

    def beside(self, right_m: float) -> bool:
        """Whether a leg this far to the side would touch something known."""
        ends, sides = HULL_ENDS_M + self._half() + self.GAP_M, HULL_ASIDE_M + self._half() + self.GAP_M
        lo, hi = min(0.0, right_m) - sides, max(0.0, right_m) + sides
        hit = any(abs(a) < ends and lo < c < hi and c * right_m > 0.0 for a, c in self.places())
        if hit:
            self.arati.log.warning(f'[CLEAR] something stands beside the hull: not going {right_m:+.2f} m that way')
        return hit

    def _half(self) -> float:
        return max(self.widths.values()) / 2.0

    def _in_the_way(self, metres: float, places: list | None = None):
        """The nearest thing a leg would touch or end beside: `(ahead, right, keep)`, or None."""
        keep, ends = HULL_ASIDE_M + self._half() + self.GAP_M, HULL_ENDS_M + self._half() + self.GAP_M
        hit = [(a, c, keep) for a, c in (self.places() if places is None else places) if a > -ends and (
            (abs(c) < keep and a < metres + ends) or (abs(c) < 2 * keep and abs(a - metres) < ends))]
        return min(hit) if hit else None
