"""Going a distance from a mission: `swim`, a measured leg seen to its end, and `Ahead`, a search.

    ahead = Ahead(arati, 12.0)
    passed = arati.vision.through('gate', width=1.5, fallback=ahead)
    if not passed and not passed.committed:
        ahead.finish()                 # never seen: what is left of the 12 m, blind
"""
from __future__ import annotations

import math
import time as _time

from .client import MoveFailed, MoveRejected

SPEED_MPS = 0.2       # `move_distance`'s own default
# How long a refused leg is asked for again. A refusal for stale flow clears within a second
# or two; one for a missing capability never does.
REFUSED_FOR_S = 3.0


def leg_budget_s(leg_m: float, speed_mps: float = SPEED_MPS) -> float:
    """How long a measured leg gets: twice its time at speed, and ten seconds."""
    return 10.0 + 2.0 * abs(float(leg_m)) / float(speed_mps)


def swim(arati, metres: float, speed_mps: float = SPEED_MPS, axis: str = 'surge') -> tuple:
    """`move_distance`, asked for the rest each time stale flow stops it, until its time is up.
    Negative metres go astern, or to port with `axis='sway'`.

    Returns `(left_m, refused)`: what the camera says is left, 0.0 when it arrived, and
    whether the board would not start it at all. A cancel is raised.
    """
    way = -1.0 if metres < 0 else 1.0
    left, end = float(metres), _time.monotonic() + leg_budget_s(metres, speed_mps)
    give_up, why = _time.monotonic() + REFUSED_FOR_S, 'DENIED'
    while _time.monotonic() < end:
        before = arati.travel()
        try:
            arati.move_distance(target=left, speed_mps=float(speed_mps),
                                timeout=max(5.0, end - _time.monotonic()),
                                **({} if axis == 'surge' else {'target_name': axis}))
            return 0.0, False
        except (MoveFailed, MoveRejected) as exc:
            why = getattr(exc, 'code_name', 'DENIED')
            if why in ('ABORTED', 'PREEMPTED'):
                raise
            after = arati.travel()
            went = after.since(before) if before and after else None
            left -= (went.right_m if axis == 'sway' else went.forward_m) if went else 0.0
            arati.log.warning(f'[SWIM ] {left:.2f} m left of {metres:.2f}; {exc}')
        if left * way < 0.1:
            return 0.0, False
        if why != 'DENIED':
            if went is None:                # it moved, and nobody can say how far
                break
            give_up = _time.monotonic() + REFUSED_FOR_S
        elif _time.monotonic() >= give_up:
            break
        _time.sleep(0.2)
    return left, why == 'DENIED' and (metres - left) * way < 0.05


def gone_from(arati, mark):
    """`(forward, right)` metres swum since `mark` (an `arati.travel()`), or zeros when no
    camera counts them."""
    now = arati.travel() if mark else None
    leg = now.since(mark) if now else None
    return (leg.forward_m, leg.right_m) if leg else (0.0, 0.0)


class Ahead:
    """A vision verb's `fallback`: straight on a metre at a time, `limit_m` in all from here.

    A sighting cancels the leg under way, so nothing is swum past. The metres are the downward
    camera's, along the heading held now, and include what the verb itself swam between
    searches. Where the board refuses measured legs, or no camera counts, it swims on a clock
    at `timed_mps` and counts what it asked for.

    With `look_deg` it turns that far to each side before every metre, and stands still there for
    a picture: the forward lens sees 29 degrees to a side in water, and what stands nearer than
    it is far to the side only leaves the picture by swimming on. A sighting ends the look where
    it is, and `face_on` turns back to the heading the search began on.
    """
    __name__ = 'ahead'
    STEP_M = 1.0      # the verb's `duration` can be outlived by one step
    STILL_S = 0.8     # a turning lens smears a thin pole; a search of a still picture takes 0.1 s

    def __init__(self, arati, limit_m: float, *, gain: float = 40.0, timed_mps: float = 0.35,
                 look_deg: float = 0.0):
        self.look_deg = float(look_deg)
        self._course = arati.head() if look_deg else math.nan
        self.arati, self.limit_m, self.gain, self.timed_mps = arati, float(limit_m), gain, timed_mps
        self._mark, self._asked, self._measured = arati.travel(), 0.0, True

    @property
    def gone_m(self) -> float:
        now = self.arati.travel() if self._mark else None
        leg = now.since(self._mark) if now else None
        return leg.forward_m if leg else self._asked

    def __call__(self, arati=None, should_stop=lambda: False) -> None:
        self.face_on()                      # a target found to the side and lost left it turned
        for side in (1.0, -1.0) if math.isfinite(self._course) else ():
            self.face_on(side * self.look_deg)
            if should_stop():
                return
            self.arati.pause(self.STILL_S)
            if should_stop():
                return
        self.face_on()
        self._go(min(self.STEP_M, self.limit_m - self.gone_m))

    def face_on(self, aside_deg: float = 0.0) -> None:
        """Turn to `aside_deg` right of the heading the search began on."""
        now = self.arati.head() if math.isfinite(self._course) else math.nan
        if not math.isfinite(now):
            return
        by = (self._course + aside_deg - now + 180.0) % 360.0 - 180.0
        if abs(by) > 3.0:
            (self.arati.yaw_right if by > 0 else self.arati.yaw_left)(abs(by))

    def finish(self) -> None:
        """What is left, in one go. Blind: nothing here says what was passed on the way."""
        self._go(self.limit_m - self.gone_m)

    def _go(self, metres: float) -> None:
        if metres < 0.1:
            return
        self._asked += metres
        left = metres
        if self._measured:
            left, refused = swim(self.arati, metres)
            self._measured = not refused
        if left >= 0.1:
            self.arati.move_forward(left / self.timed_mps, gain=self.gain)
