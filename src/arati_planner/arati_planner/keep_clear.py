"""Legs that go round what must not be touched: SAUVC's orange flare ends the attempt.

    KeepClear(arati, {'orange_flare': 0.15})       # once: every search ahead and every vision pass goes round it from here on
    arati.search('final_gate', how='forward')
    arati.vision.through('final_gate')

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


class KeepClear:
    GAP_M = 0.35      # water left between the hull and the thing: a hull swings and a box errs
    STEP_M = 2.0      # past one in steps no longer than this
    LOOK_S = 1.0      # a thin pole is not in every picture

    def __init__(self, arati, widths: dict):
        self.arati, self.widths = arati, {str(k).strip().lower(): float(v) for k, v in widths.items()}
        self.others = ()                # for now alone, and never marked: flares whose turn it is not
        arati.never_touch(self.widths)
        self._told = set()
        arati.clear = self

    # ---- where they stand: the run's one map (`arati_control/around.py`)

    def look(self, seconds: float | None = None) -> None:
        """Hold still for a second of pictures. Those taken on a leg are on the map as well."""
        self.arati.never_touch([*self.widths, *self.others])     # said again: one message at the start can be lost
        end = _time.monotonic() + (self.LOOK_S if seconds is None else seconds)
        while True:
            here = self.arati.travel()                  # waits, and hands on what came meanwhile
            if here is None or not here.samples:
                self.arati.log.warning('[CLEAR] no path from the downward camera: nothing can be gone round')
                return
            if _time.monotonic() >= end:
                self._things()
                return

    def _things(self, run: int | None = None) -> list:
        """`(x, y)` of each on the path. One that is sure is marked, so that it is never forgotten."""
        got = self.arati.around_now()
        if not got or run is not None and got['run'] != run:
            return []
        out = []
        for t in got['things']:
            if t['name'] not in self.widths and t['name'] not in self.others or not (t['sure'] or t['mark'] == 'avoid'):
                continue
            out.append((t['x_m'], t['y_m']))
            if t['name'] in self.widths and t['mark'] != 'avoid' and (got['run'], t['number']) not in self._told:
                self._told.add((got['run'], t['number']))
                self.arati.mark(t['number'], 'avoid')
                self.arati.log.info(f"[CLEAR] something not to be touched, at {t['x_m']:.1f}, {t['y_m']:+.1f} m "
                                    f"on the path +/- {t['sd_m']:.1f}")
        return out

    def places(self) -> list:
        """`(forward, right)` metres to each thing from the hull, along the heading held."""
        here = self.arati.travel() if self._things() else None
        return self._from(here, self.arati.held_heading()) if here else []

    def _from(self, here, held_deg: float) -> list:
        if here is None:
            return []
        h = math.radians(held_deg)                          # a leg goes along this, not along the bow
        return [((x - here.x_m) * math.cos(h) + (y - here.y_m) * math.sin(h),
                 (y - here.y_m) * math.cos(h) - (x - here.x_m) * math.sin(h))
                for x, y in self._things(here.run)]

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
                step = left                             # `guard` watches every picture on the way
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

        stopped = []                    # asked again after the leg had braked the answer may be no, and the stop was still ours: taken for
                                        # somebody's abort it ended a mission (simulated, 2026-12-26)

        def seen() -> bool:
            here = self.arati.travel_at()
            if self._in_the_way(max(0.0, rest(here)), self._from(here, held)) is not None:
                stopped.append(True)
            return bool(stopped)
        client.stop_when = seen if self._in_the_way(step) is None else None
        try:
            return fly()
        except (MoveFailed, MoveRejected) as exc:
            if client.stop_when is None or not stopped:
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
