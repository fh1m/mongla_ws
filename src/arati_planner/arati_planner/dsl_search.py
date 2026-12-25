"""Looking for a thing that is not in the picture. Two commands, and nothing searches unless one of them is written.

    if arati.search('flare_red'):                      # left and right on the spot, 30 s at most
        arati.vision.touch('flare_red')

    with arati.until_seen('gate') as gate:             # your own moves; they stop the moment it is seen
        arati.move_left(5)
        arati.yaw_right(40)
    if gate: ...

A vision command searches only when it is told to: `arati.vision.touch('flare_red', search='look')`.

"Seen" is `PICTURES` pictures of it within a second: one box alone is as often a mark on a wall. Every search says in the log
how it looks, and how it ended.
"""
from __future__ import annotations

import contextlib
import math
import time as _time

from .client import MoveFailed, MoveRejected
from .swim import SPEED_MPS, go_on, swim

HOWS = ('look', 'forward', 'left', 'right', 'last_seen')
PICTURES, WITHIN_S = 3, 1.0
# Asked for. The hull makes 0.6 of it in the simulator and 0.7 made it in water (31 of 45, 2026-12-15), so about 20: that blurs
# no thin pole, and one stays in the picture for 3 s.
LOOK_DEG_S = 30.0
# Right, across to the left, and on that way round to where it saw first: 420 degrees, 21 s at 20 a second, and nothing is left out. The lens
# sees 29 degrees to a side in water, so the first two show the half circle ahead, where most things stand.
LOOKS_DEG = (60.0, -60.0, -300.0, 0.0)
GLIDE_S = 1.0                # a hull that still glides sees it, turns to it and is past it
EDGE, HALF_VIEW_DEG = 0.6, 27.0   # of the half picture, where a gate 3 m off is cut; and that half, through the forward port
STEADY_S = 1.0
NEAR_M = 2.0                 # a flare is found from 6 m in a clear pool, and from 2 in a bad one
GAIN = {'forward': 40.0, 'left': 30.0, 'right': 30.0}


class Watch:
    """Whether a thing has been seen since the watch began. True or false, like an answer."""

    def __init__(self, name: str):
        self.name, self.seen, self._at = name, False, []

    def __bool__(self) -> bool:
        return self.seen

    def look(self, _t, records) -> None:
        if any(r[0] == self.name for r in records):
            now = _time.monotonic()
            self._at = [t for t in self._at if now - t < WITHIN_S] + [now]
            self.seen = self.seen or len(self._at) >= PICTURES


class SearchMixin:
    """`search`, `until_seen`; mixed into `AratiMission`."""

    @contextlib.contextmanager
    def until_seen(self, name, *, camera: str | None = None):
        """The moves inside stop the moment `name` is seen, and those after them in the block are not sent."""
        key, cam, client = str(getattr(name, 'class_name', name)).strip().lower(), camera or self.camera, self.client
        watch, outer = Watch(key), (client._interrupt_check, client._interrupt_tripped)
        self._resume_default_detector(cam)
        self._ask_for(key, cam)
        self.tell_detections(cam, watch.look)
        client.begin_search_interrupt(lambda: watch.seen or bool(outer[0] and outer[0]()))
        try:
            yield watch
        finally:
            client.end_search_interrupt()
            client._interrupt_check = outer[0]          # a vision command's own watch goes on
            client._interrupt_tripped = outer[1] or bool(outer[0]) and watch.seen
            self.stop_telling(cam, watch.look)
            self.log.info(f'[LOOK ] {key!r} ' + ('seen: the moves stopped there' if watch.seen else 'not seen'))

    def _ask_for(self, key: str, cam: str) -> None:
        """A thing left out of `set_classes` would be looked for with a detector told not to say it: it is asked for as well."""
        node = self._detector_node(cam)
        asked = [c for c in self.__dict__.get('_classes_asked', {}).get(node, '').split(',') if c]
        if asked and key not in [c.strip().lower() for c in asked]:
            self.log.warning(f'[LOOK ] {key!r} was not among the classes asked for ({", ".join(asked)}): asking for it too')
            self.set_classes([*asked, key], node=node)

    def search(self, name, *, how: str = 'look', seconds: float = 30.0, camera: str | None = None) -> bool:
        """Look for `name` one way, for so long at the most. True the moment it is seen; the hull then stands still.

        `how`: 'look' turns slowly on the spot, right, left and then all the way round; 'forward', 'left', 'right' swim that way;
        'last_seen' turns to where it was last seen on this run, or else to where the pool's map says it stands, swims to 2 m short of there, and looks about.
        """
        if how not in HOWS:
            raise ValueError(f'search: how must be one of {", ".join(HOWS)}; not {how!r}')
        key, end = str(getattr(name, 'class_name', name)).strip().lower(), _time.monotonic() + float(seconds)
        self.log.info(f"[LOOK ] for {key!r}: {how}, {seconds:.0f} s at most")
        with self.until_seen(name, camera=camera) as found:
            try:
                self.pause(GLIDE_S)
                if how in GAIN:
                    clear = getattr(self, 'clear', None) if how == 'forward' else None
                    while clear is not None and not found and _time.monotonic() < end:
                        if clear.swim(max(0.5, (end - _time.monotonic()) * SPEED_MPS))[1]:               # no floor speed: nothing can be measured, nor gone round
                            clear = None
                            if self._must_not_touch_ahead():
                                return False
                    # A measured leg keeps its line; a push on a clock slid 0.7 m aside in 9, into a gate's post (simulated, 2026-12-26).
                    while how == 'forward' and clear is None and not found and _time.monotonic() < end:
                        if swim(self, max(0.5, (end - _time.monotonic()) * SPEED_MPS))[1]:
                            break
                    left = end - _time.monotonic()
                    if clear is None and not found and left > 0.0:
                        getattr(self, f'move_{how}')(left, gain=GAIN[how])
                else:
                    middle, far = self._last_seen(key) if how == 'last_seen' else (self.held_heading(), 0.0)
                    if not math.isfinite(middle):
                        self.log.warning(f'[LOOK ] {key!r}: ' + ('never seen on this run' if how == 'last_seen' else 'no heading')
                                         + ', so there is nowhere to turn to')
                        return False
                    if far > NEAR_M:                            # out of sight from here, more often than gone
                        self._turn_to(middle, rate=0.0)
                        if not found:
                            self.pause(STEADY_S)
                        if not found:
                            go_on(self, far - NEAR_M)
                    self._look_about(middle, found, end)
            except (MoveFailed, MoveRejected) as exc:
                if getattr(exc, 'code_name', '') in ('ABORTED', 'PREEMPTED') and not found:
                    raise                                       # somebody wants it over
                if not found:
                    self.log.warning(f'[LOOK ] {key!r}: the search could not go on: {exc}')
        if found:
            self.pause(STEADY_S)                    # the first pictures place it badly, and the hull was turning
            if how not in GAIN:                     # told to swim one way it does that and no other: a vision command turns to it then
                self.turn_until_whole(key, camera or self.camera)
        return bool(found)

    def turn_until_whole(self, key: str, cam: str) -> None:
        """A box the picture cuts off is no place: a drum stood on its edge for 12 s, the search had stopped as it peeked in, and the board was
        never told of it (simulated, 2026-12-26). So the bow turns on to it."""
        for _ in range(0 if cam == 'downward' else 2):
            at = self.where_offset(key, camera=cam)
            if at is None or abs(at) < EDGE:
                return
            self.log.info(f'[LOOK ] {key!r} is at the edge of the picture: turning to it')
            (self.yaw_right if at > 0.0 else self.yaw_left)(abs(at) * HALF_VIEW_DEG, yaw_rate_deg_s=LOOK_DEG_S)
            self.pause(STEADY_S)

    def _must_not_touch_ahead(self) -> bool:
        seen = [n for n in self.clear.widths if self.detected(n)]
        if seen:
            self.log.warning(f'[LOOK ] no floor speed to go round {", ".join(seen)} by: not swimming on')
        return bool(seen)

    def _look_about(self, middle: float, found: Watch, end: float) -> None:
        self._turn_to(middle)
        for deg in LOOKS_DEG:
            if found or _time.monotonic() >= end:
                return
            self._turn_to(middle + deg, way=1.0 if deg > 0.0 else -1.0 if deg < 0.0 else 0.0)

    def _turn_to(self, heading: float, way: float = 0.0, rate: float = LOOK_DEG_S) -> None:
        """Slowly to a heading: the way named, so that it sweeps across and not behind; the short way for 0."""
        now = self.held_heading()
        deg = math.remainder(heading - now, 360.0) if math.isfinite(now) else 0.0
        if way * deg < 0.0:
            deg += 360.0 * way
        if abs(deg) > 3.0:
            (self.yaw_right if deg > 0.0 else self.yaw_left)(abs(deg), **({'yaw_rate_deg_s': rate} if rate else {}))

    def _last_seen(self, key: str) -> tuple:
        """The heading to where it was last seen, and how far that is."""
        known = self.remembered(key)
        if not known:
            return math.nan, 0.0
        last = min(known, key=lambda t: t.ago_s)
        self.log.info(f'[LOOK ] remembered: {last}')
        now = self.held_heading()
        return (now + last.bearing_deg if math.isfinite(now) else math.nan), last.range_m
