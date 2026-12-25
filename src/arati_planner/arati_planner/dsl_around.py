"""What stands around the hull, for a mission: the manager's one map of the run (`arati_control/around.py`).

    for drum in arati.around('drum_blue'):          # nearest first; every camera, the whole run
        log(f'{drum}')                              # 3.1 m, 12 degrees to the right, +/- 0.1 m
    arati.mark(drum, 'done')                        # stays on the map, and nobody goes there again

A thing out of sight is still on it, so a mission turns to where it stood and does not search again.
"""
from __future__ import annotations

import json
import math
import time
from typing import NamedTuple

import rclpy


class Stands(NamedTuple):
    name: str
    ahead_m: float          # from the middle of the hull, along the bow now
    right_m: float
    sd_m: float             # what its place is known to, the way swum since counted in
    ago_s: float            # since a camera last saw it
    hits: int
    mark: str
    number: int
    x_m: float              # on the path: `arati.travel()`'s axes
    y_m: float

    @property
    def range_m(self) -> float:
        return math.hypot(self.ahead_m, self.right_m)

    @property
    def bearing_deg(self) -> float:
        return math.degrees(math.atan2(self.right_m, self.ahead_m))

    def __str__(self) -> str:
        return (f'{self.name} {self.range_m:.1f} m, {abs(self.bearing_deg):.0f} degrees to the '
                f'{"right" if self.right_m >= 0 else "left"}, +/- {self.sd_m:.1f} m, '
                + (f'seen {self.ago_s:.0f} s ago' if self.hits else 'as the course says, not seen yet')
                + (f', {self.mark}' if self.mark else ''))


class AroundMixin:
    """`around`, `mark`; mixed into `AratiMission`."""

    AROUND_FRESH_S = 1.0        # the manager says it five times a second

    def around(self, name: str = '', *, marked: str | None = '', timeout: float = 0.5) -> list:
        """The things that surely stand there, nearest first; [] when none, or no path to put them on.

        `name` leaves the others out. `marked=''` leaves out what was marked ('done', 'avoid'),
        `marked='avoid'` gives those alone, and None gives all.
        """
        self._follow_around()
        end = time.monotonic() + float(timeout)
        while self._around_age() > self.AROUND_FRESH_S and time.monotonic() < end:
            rclpy.spin_once(self.client.node, timeout_sec=0.05)
        here, got = self.travel(), self.around_now()
        if here is None or not here.samples or got.get('run') != here.run:
            return []
        name = str(name).strip().lower()
        return self._from_here(here, [t for t in got['things'] if t['sure'] and (not name or t['name'] == name)
                                      and (marked is None or t['mark'] == marked)])

    @staticmethod
    def _from_here(here, things) -> list:
        h, out = math.radians(here.heading_deg), []
        for t in things:
            dx, dy = t['x_m'] - here.x_m, t['y_m'] - here.y_m
            out.append(Stands(t['name'], dx * math.cos(h) + dy * math.sin(h), dy * math.cos(h) - dx * math.sin(h),
                              t['sd_m'], t.get('ago_s') or 0.0, t.get('hits', 0), t.get('mark', ''), t.get('number', 0), t['x_m'], t['y_m']))
        return sorted(out, key=lambda s: s.range_m)

    BOARD_PICTURES = 5          # fewer may be a mark on a wall

    def remembered(self, name: str) -> list:
        """Where `name` stands by the best there is, nearest first: the map of the run; else the place the board keeps, for a thing seen from
        so far that the map is not sure of it yet; else the surer of where it was glimpsed and let go of, and the pool's map, where nobody has seen it. A flare 12.1 m off was looked for
        for 90 s, and another run over on the way, while the board had it at 12.2 (simulated, 2026-12-26)."""
        known = self.around(name, marked=None)
        if known:
            return known
        name, got, here = str(name).strip().lower(), self.around_now(), self.travel()
        kept = got.get('board', {}).get(name) if got and here is not None else None
        if kept and len(kept) > 4 and kept[4] >= self.BOARD_PICTURES:
            ahead, right, sd, ago, pictures = kept[:5]
            h = math.radians(here.heading_deg)
            return [Stands(name, ahead, right, sd, ago, int(pictures), '', 0, here.x_m + ahead * math.cos(h) - right * math.sin(h),
                           here.y_m + ahead * math.sin(h) + right * math.cos(h))]
        glimpsed = [t for t in got.get('glimpsed', ()) if t['name'] == name] if got and here is not None else []
        return sorted(self._from_here(here, glimpsed) + self.told(name), key=lambda s: s.sd_m) if glimpsed else self.told(name)

    def told(self, name: str) -> list:
        """Where the course file says `name` stands, nearest first: put there from the deck, not seen. For a thing no camera has found."""
        got, here, name = self.around_now(), self.travel(), str(name).strip().lower()
        if not got or here is None:
            return []
        return self._from_here(here, [t for t in got.get('told', []) if t['name'] == name])

    def around_now(self) -> dict:
        """The map as it last came, without waiting; `{}` when it is old or never came."""
        self._follow_around()
        return self._around_msg if self._around_age() <= self.AROUND_FRESH_S else {}

    def mark(self, thing, what: str) -> None:
        """Write on the map what became of a thing: 'done', 'tried', 'avoid', or '' for nothing.
        A marked thing is never forgotten."""
        from std_msgs.msg import String
        self._follow_around()
        number = int(getattr(thing, 'number', thing))
        self._around_mark.publish(String(data=json.dumps({
            'run': (self._around_msg or {}).get('run'), 'number': number, 'mark': str(what)})))

    def never_touch(self, names) -> None:
        """Said to the manager, and by it to the board, which then curves round them on the way to anything else."""
        from std_msgs.msg import String
        self._follow_around()
        self._around_mark.publish(String(data=json.dumps({'never': list(names)})))

    def _around_age(self) -> float:
        return time.monotonic() - self._around_at

    def _follow_around(self) -> None:
        if self.__dict__.get('_around_sub') is not None:
            return
        from std_msgs.msg import String
        self._around_msg, self._around_at = None, -math.inf

        def _keep(msg):
            self._around_msg, self._around_at = json.loads(msg.data), time.monotonic()
        node = self.client.node
        self._around_mark = node.create_publisher(String, '/arati/around/mark', 10)
        self._around_sub = node.create_subscription(String, '/arati/around', _keep, 10) or True
