"""What stands around the hull: every thing a camera saw since the arm, where it is, and what became of it.

The board keeps ONE place for each name and flies to it at 500 Hz (firmware `control/target_track.h`).
This is the run's memory beside it: several things of one name, those out of sight, how sure each
is, and which are done with. The manager feeds it every picture of every camera and publishes it
(`/arati/around`); a mission reads `arati.around()`, the operator `arati around`, and `KeepClear`
goes round what it holds. One map, so no two parts of the stack think a flare stands in two places.

Axes are the downward camera's path (`flow_path.py`): origin at the last arm, x north, y east.

Three things take a place off the map, because a detector is not always right:
  - it should be in the picture and is not, again and again;
  - it moves with the hull. A gate does not: what is always 5 m ahead is a pattern on a wall;
  - the hull was armed again, and the path began anew.
"""
from __future__ import annotations

import math
from collections import deque
from typing import NamedTuple

SURE = 2.0              # evidence that makes a place one to act on: three sightings and nothing against
HIT, MISS = 0.7, -0.35  # evidence of a picture with it, and at most of one without it: even at one in three
MOST, GONE = 6.0, -1.0  # evidence kept at most, so that a thing taken away is let go; and too little
GATE = 13.8             # chi-square, two axes, 1 in 1000: further off it is another thing
VAGUE_M = 1.0           # a place no better known than this is none to act on
SAME_M = 0.6            # two of one name stand further apart: a drum is this wide, and nothing we look for less apart
APART_M = 0.3           # what a path and a lens leave between two looks at one thing
DRIFT = 0.03            # of the way swum since it was seen: the path's own error
BLIND_MPS = 0.15        # and for every second the path was blind
LEARN_M = 12.0          # sightings this much way ago count a third: the path has drifted since
# What a box says of a range. These six came from replaying the boxes of seven simulated runs against where
# the flares stood (measured-bars 167): the old map claimed 5 cm near a flare and was up to 0.8 m out.
SCALE_SD = 0.05         # a thing's range reads this share long or short, the same from everywhere
RANGE_SD = 0.05         # and this share by the view: a box may end above a pole's foot
STEP_M = 0.1            # pictures from one spot share their error: a new look is this much way on
STILL, ONE = 0.03, 0.1  # of a look: one more picture from the same spot, and any one picture at most
FOLLOWS_M = 1.0         # a sure place that has walked further than this, beyond its error, is none
INNER = 0.8             # of the half-view a thing should be in, to say that it is missing
NEAREST_M, KEPT = 1.0, 40
# A box reads a pole's range by its height, so what ends above the foot, or runs past it, is far too long or
# short for a while; its bearing is right. On the line of a thing, and this share of its range from it, a box
# is that thing (measured-bars 169).
SAME_LINE = 1.45
BESIDE = 0.05           # rad: two boxes of one name this far apart in one picture are two things


class Sight(NamedTuple):
    """One box of one picture as a place on the path, its error along the line of sight and across it."""
    name: str
    x: float
    y: float
    along_sd: float
    across_sd: float
    line: float         # rad, the direction it was seen in
    range_m: float
    score: float = 1.0


def _along_sd(s: Sight) -> float:
    return max(s.along_sd, RANGE_SD * s.range_m, 0.02)


def _inverse(a, b, c, d, e, f):
    """Of the symmetric [[a b c], [b d e], [c e f]], as its own six."""
    p, q, r = d * f - e * e, c * e - b * f, b * e - c * d
    det = a * p + b * q + c * r
    return p / det, q / det, r / det, (a * f - c * c) / det, (b * c - a * e) / det, (a * d - b * b) / det


class Thing:
    def __init__(self, number: int, name: str):
        self.number, self.name = number, name
        self.info, self.says = [0.0] * 6, [0.0] * 3     # of (x, y, long): xx xy xl yy yl ll, and what it says
        self.cov = (0.0,) * 6                           # its inverse
        self.x = self.y = 0.0
        self.long = 0.0                 # the share of a range read that is too much
        self.sd = self.far = 0.0        # of its place; the furthest it was seen from
        self.evidence, self.hits, self.misses = 0.0, 0, 0
        self.last_t, self.last_way, self.last_blind = -math.inf, 0.0, 0.0
        self.was = None                 # (x, y, sd) when it became sure
        self.looked = set()             # detector streams that have found it, so that look for it
        self.mark = ''
        self.apart = set()              # numbers of its name seen beside it in one picture

    @property
    def sure(self) -> bool:
        return self.evidence >= SURE and self.hits >= 3 and self.sd < VAGUE_M

    def sd_now(self, way: float, blind: float) -> float:
        return math.hypot(self.sd, DRIFT * (way - self.last_way) + BLIND_MPS * (blind - self.last_blind))

    def off(self, s: Sight, extra: float) -> float:
        """How far a sighting is from it, squared, in what the two are known to."""
        c, d, r = math.cos(s.line), math.sin(s.line), s.range_m
        xx, xy, xl, yy, yl, ll = self.cov
        floor = APART_M ** 2 + extra ** 2
        along = (c * c * xx + 2.0 * c * d * xy + d * d * yy + 2.0 * r * (c * xl + d * yl) + r * r * ll
                 + _along_sd(s) ** 2 + floor)
        across = d * d * xx - 2.0 * c * d * xy + c * c * yy + s.across_sd ** 2 + floor
        both = c * d * (yy - xx) + (c * c - d * d) * xy + r * (c * yl - d * xl)
        dx, dy = s.x - self.x, s.y - self.y
        u, v = c * dx + d * dy - r * self.long, c * dy - d * dx
        return (across * u * u - 2.0 * both * u * v + along * v * v) / max(along * across - both ** 2, 1e-9)

    def on_the_line(self, x: float, y: float, at, extra: float = 0.0) -> bool:
        """Whether what stands at (x, y) may be this, its range misread: from `at` both lie one way."""
        ax, ay, bx, by = self.x - at[0], self.y - at[1], x - at[0], y - at[1]
        mine, its = math.hypot(ax, ay), math.hypot(bx, by)
        near, far = min(mine, its), max(mine, its)
        return (near > 0.0 and far < SAME_LINE * near and ax * bx + ay * by > 0.0
                and abs(ax * by - ay * bx) / far < APART_M + extra)

    def doubt(self, q: float) -> None:
        """Something said of it does not fit by `q`: it was surer than it had reason to be."""
        if q > GATE:
            self.info, self.says = [GATE / q * v for v in self.info], [GATE / q * v for v in self.says]

    def join(self, other) -> None:
        """`other` is the same thing: what the two know is one knowledge."""
        dx, dy = other.x - self.x, other.y - self.y
        (a, b, _, c, _, _), (d, e, _, f, _, _) = self.cov, other.cov
        a, b, c = a + d + APART_M ** 2, b + e, c + f + APART_M ** 2
        q = (c * dx * dx - 2.0 * b * dx * dy + a * dy * dy) / max(a * c - b * b, 1e-9)
        self.doubt(q)
        other.doubt(q)
        self.info = [v + w for v, w in zip(self.info, other.info)]
        self.says = [v + w for v, w in zip(self.says, other.says)]
        self._settle()
        self.far, self.hits = max(self.far, other.far), self.hits + other.hits
        self.evidence, self.misses = max(self.evidence, other.evidence), min(self.misses, other.misses)
        if other.last_t > self.last_t:
            self.last_t, self.last_way, self.last_blind = other.last_t, other.last_way, other.last_blind
        self.looked |= other.looked
        self.apart |= other.apart
        self.mark = self.mark or other.mark
        self.was = self.sure and (self.x, self.y, self.sd) or None

    def saw(self, s: Sight, t: float, way: float, blind: float, stream) -> None:
        # What is seen is the place plus the share `long` of the range, along the line of sight: linear in
        # all three, so where it stands and how its size misleads are solved for together.
        on = max(0.0, way - self.last_way)
        keep, new = (math.exp(-on / LEARN_M), min(ONE, max(STILL, on / STEP_M))) if self.hits else (0.0, ONE)
        c, d, r = math.cos(s.line), math.sin(s.line), s.range_m
        a, b = new / _along_sd(s) ** 2, new / max(s.across_sd, 0.02) ** 2
        u, v = c * s.x + d * s.y, c * s.y - d * s.x
        told = (a * c * c + b * d * d, (a - b) * c * d, a * c * r, a * d * d + b * c * c, a * d * r, a * r * r)
        self.info = [keep * was + now for was, now in zip(self.info, told)]
        self.says = [keep * was + now for was, now in zip(self.says, (a * c * u - b * d * v, a * d * u + b * c * v,
                                                                      a * r * u))]
        self._settle()
        self.far, self.hits = max(self.far, s.range_m), self.hits + 1
        self.evidence = min(MOST, self.evidence + HIT)
        self.last_t, self.last_way, self.last_blind = t, way, blind
        self.looked.add(stream)
        if self.was is None and self.sure:
            self.was = self.x, self.y, self.sd

    def _settle(self) -> None:
        self.cov = xx, xy, xl, yy, yl, ll = _inverse(*self.info[:5], self.info[5] + SCALE_SD ** -2)
        p, q, w = self.says
        self.x, self.y = xx * p + xy * q + xl * w, xy * p + yy * q + yl * w
        self.long = xl * p + yl * q + ll * w
        self.sd = math.sqrt(0.5 * (xx + yy) + math.hypot(0.5 * (xx - yy), xy))

    def follows(self) -> bool:
        """It has walked since it became sure, by more than either place was wrong."""
        return self.was is not None and (math.hypot(self.x - self.was[0], self.y - self.was[1])
                                         > FOLLOWS_M + 3.0 * math.hypot(self.was[2], self.sd))


class Around:
    def __init__(self) -> None:
        self.run, self.things, self.track, self.before, self._next = None, [], deque(maxlen=400), {}, 1

    def begin(self, run: int) -> None:
        """Another arm or disarm: the path starts at 0, so no place on it means what it did."""
        if run != self.run:
            if self.things or len(self.track) > 1:
                self.before = self.record()
            self.run, self.things, self._next = run, [], 1
            self.track.clear()

    def swam(self, x: float, y: float) -> None:
        if not self.track or math.hypot(x - self.track[-1][0], y - self.track[-1][1]) >= 0.25:
            self.track.append((round(x, 2), round(y, 2)))

    def picture(self, t: float, sights, *, at, half_view: float, way: float, blind: float, stream,
                partly=()) -> list:
        """One picture taken at `t` from `at` = (x, y, direction the lens points in, rad). Returns the
        thing each of `sights` turned out to be.
        `partly`: names of what the picture cuts off, too near to be placed and not missing."""
        free, took = list(self.things), {}
        for fits in (lambda k, s, q: q < GATE,
                     lambda k, s, q: k.on_the_line(s.x, s.y, at, 2.0 * s.across_sd + k.sd_now(way, blind) - k.sd)):
            for s in sorted(sights, key=lambda s: s.range_m):       # two boxes of one picture are two things
                near = [] if id(s) in took else [
                    (q, k) for k in free if k.name == s.name
                    and fits(k, s, q := k.off(s, k.sd_now(way, blind) - k.sd))]
                if near:
                    q, thing = min(near, key=lambda n: n[0])
                    free.remove(thing)
                    thing.doubt(q)
                    thing.saw(s, t, way, blind, stream)
                    took[id(s)] = thing
        for s in sights:
            if id(s) not in took:
                thing = took[id(s)] = Thing(self._next, s.name)
                self._next += 1
                self.things.append(thing)
                thing.saw(s, t, way, blind, stream)
        for s in sights:
            for z in sights:
                if z is not s and z.name == s.name and abs(math.remainder(z.line - s.line, 2.0 * math.pi)) > BESIDE:
                    took[id(s)].apart.add(took[id(z)].number)
        self._join_what_is_one(took, at)
        for k in free:
            far = math.hypot(k.x - at[0], k.y - at[1])
            aside = math.remainder(math.atan2(k.y - at[1], k.x - at[0]) - at[2], 2.0 * math.pi)
            # A place not known to a few degrees may well stand outside the picture.
            room = INNER * half_view - math.atan2(k.sd_now(way, blind), max(far, 0.1))
            # From as far as it was ever seen a detector finds it now and then; from a third of that, nearly always.
            surely = min(1.0, (0.75 - far / k.far) / 0.4)
            if k.name not in partly and stream in k.looked and far > NEAREST_M and surely > 0.0 and abs(aside) < room:
                k.evidence, k.misses = k.evidence + MISS * surely, k.misses + 1
        # A thing boxed twice, or two early guesses that turned out to be one: the better known stays.
        best = sorted(self.things, key=lambda k: (not k.mark, -k.hits))
        self.things = [k for i, k in enumerate(best) if not any(
            q.name == k.name and math.hypot(q.x - k.x, q.y - k.y) < SAME_M for q in best[:i])]
        self.things = [k for k in self.things if k.mark or (k.evidence > GONE and not k.follows())]
        if len(self.things) > KEPT:
            self.things = sorted(self.things, key=lambda k: (not k.mark, -k.evidence, -k.last_t))[:KEPT]
        return [took[id(s)] for s in sights]

    def _join_what_is_one(self, took: dict, at) -> None:
        """Two places of one name on one line from here, never seen side by side, are one thing read twice."""
        for thing in list(took.values()):
            for k in [k for k in self.things if k is not thing and k.name == thing.name
                      and k.number not in thing.apart and thing.number not in k.apart
                      and not any(k is other for other in took.values()) and thing.on_the_line(k.x, k.y, at)]:
                stays, goes = (k, thing) if (bool(k.mark), k.hits) > (bool(thing.mark), thing.hits) else (thing, k)
                stays.join(goes)
                self.things = [q for q in self.things if q is not goes]
                for key, got in took.items():
                    if got is goes:
                        took[key] = stays
                thing = stays

    def mark(self, number: int, what: str) -> bool:
        for k in self.things:
            if k.number == number:
                k.mark = str(what)
                return True
        return False

    def record(self, *, t: float = math.nan, way: float = math.nan, blind: float = math.nan) -> dict:
        """As it is published: numbers a reader can check, and nothing that is not sure left unsaid."""
        return {'run': self.run, 'things': [{
            'number': k.number, 'name': k.name, 'x_m': round(k.x, 2), 'y_m': round(k.y, 2),
            'sd_m': round(k.sd if math.isnan(way) else k.sd_now(way, blind), 2), 'sure': k.sure,
            'hits': k.hits, 'misses': k.misses, 'mark': k.mark, 'from_m': round(k.far, 1),
            'ago_s': None if math.isnan(t) else round(max(0.0, t - k.last_t), 1)}
            for k in self.things], 'track': list(self.track)}
