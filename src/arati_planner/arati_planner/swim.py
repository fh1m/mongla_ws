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

SPEED_MPS = 0.4       # as true as 0.2 over 2 and 5 m, and it stops within 0.32 m (measured-bars 170)
CLOCK_MPS = 0.35      # what 40 % makes: 0.37 in the simulator, not measured in water
PUSH_M = 1.0          # between two looks at how far a push on a clock went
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


def clock_mps(gain: float) -> float:
    """The speed a push of `gain` % settles at: drag goes with its square."""
    return CLOCK_MPS * math.sqrt(float(gain) / 40.0)


def on_a_clock(arati, metres: float, gain: float = 40.0, clear=None) -> float:
    """Ahead by timed pushes, where the board will not fly a measured leg. Returns the metres left.

    The bottom camera counts them if it can: one push of 6.9 m by the clock alone went 13.1 (simulated,
    2026-12-24). With `clear` it looks between pushes, and stops short of what must not be touched.
    """
    left, mps = float(metres), clock_mps(gain)
    for _ in range(3 * math.ceil(left / PUSH_M)):
        if left < 0.1:
            return 0.0
        step = min(left, PUSH_M)
        if clear is not None:
            clear.look()
            if clear.blocked(step):
                arati.log.warning(f'[SWIM ] {left:.1f} m left, and something stands in the way: stopping')
                return left
        before = arati.travel()
        arati.move_forward(step / mps, gain=gain)
        after = arati.travel() if before else None
        went = after.since(before) if after else None
        left -= max(went.forward_m, 0.0) if went else step
    return left if left >= 0.1 else 0.0


def gone_from(arati, mark):
    """`(forward, right)` metres swum since `mark` (an `arati.travel()`), or zeros when no
    camera counts them."""
    now = arati.travel() if mark else None
    leg = now.since(mark) if now else None
    return (leg.forward_m, leg.right_m) if leg else (0.0, 0.0)


def hold_place(arati) -> bool:
    """POS_HOLD from here on: every move ends in it, so between two of them the hull holds its point
    over the floor. In DEPTH_HOLD it drifted 0.6 m into a gate's post in 45 s of waiting (simulated,
    2026-12-25). False, and nothing changed, where the board has no fresh flow to hold on."""
    try:
        arati.set_mode('POS_HOLD')
        return True
    except (MoveFailed, MoveRejected) as exc:
        if getattr(exc, 'code_name', '') in ('ABORTED', 'PREEMPTED'):
            raise
        arati.log.warning(f'[SWIM ] no POS_HOLD, depth and heading only: {exc}')
        return False


def turn_by(arati, deg: float) -> None:
    """Turn `deg` to the right of where the bow points now; less than 3 degrees is left alone."""
    deg = math.remainder(float(deg), 360.0)
    if abs(deg) > 3.0:
        (arati.yaw_right if deg > 0 else arati.yaw_left)(abs(deg))


def look_round(arati, side_deg: float = 80.0, *, half_view_deg: float = 29.0, still_s: float = 1.0) -> None:
    """Look this far to each side, then ahead again: what the forward camera finds is on the map of the
    run (`arati.around()`) from then on. It stands still for every picture, since a turning lens
    smears a thin pole, and turns by less than it sees, so that nothing falls between two looks."""
    course, step = arati.held_heading(), 1.5 * half_view_deg
    stops = max(1, math.ceil(max(0.0, side_deg - half_view_deg) / step))
    # The near side first, then across to the other: each heading once.
    for k in [*range(1, stops + 1), *range(-1, -stops - 1, -1), 0]:
        now = arati.held_heading()
        if not (math.isfinite(course) and math.isfinite(now)):
            break
        turn_by(arati, course + k * step - now)
        if k:
            arati.pause(still_s)


LIKELY = 0.2          # of the pictures the most seen one is in
READ_LONG = 1.3       # a range read from afar has been this many times too long: 5.6 m for 4.3 (simulated, 2026-12-25)
APPROACHES = 6


def go_near(arati, name: str, short_m: float = 2.0, *, inside=None, clear=None):
    """Turn to the nearest `name` on the map of the run, and swim to `short_m` short of it.

    One seen far less often than another of its name is taken for a mistake: a wall's mark read as
    a flare in 6 pictures stood nearer than the flare seen in 300, and the hull turned to that.

    A place read from across the pool is not swum to in one leg: that ended beside a flare, facing
    past it. It swims as far as is safe if the range is `READ_LONG`, stands still for a look, reads
    the map again and turns anew. The detector must be asked for `name` before this is called.

    Returns its `Stands`, or None when none is known, and then nothing has moved. `inside(thing)`
    says whether a place is one to go to: a map can hold a mistake, and a pool has walls.
    """
    def read():
        known = [t for t in arati.around(name) if inside is None or inside(t)]
        most = max((t.hits for t in known), default=0)
        return next((t for t in known if t.hits >= LIKELY * most), None)

    go = clear.swim if clear else lambda m: swim(arati, m)
    now = thing = read()
    for _ in range(APPROACHES):
        if now is None:                 # what was read before the last leg is of another place
            break
        arati.log.info(f'[SWIM ] going to {now}')
        turn_by(arati, now.bearing_deg)
        arati.pause(1.0)
        now = read()
        if now is None:
            break
        thing = now
        turn_by(arati, now.bearing_deg)
        left = now.range_m - float(short_m)
        if left <= 0.3:
            break
        go(min(left, max(0.5, now.range_m / READ_LONG - float(short_m))))
        now = read()
    return thing


class Ahead:
    """A vision verb's `fallback`: straight on a metre at a time, `limit_m` in all from here.

    A sighting cancels the leg under way, so nothing is swum past. The metres are the downward
    camera's, along the heading held now, and include what the verb itself swam between
    searches. Where the board refuses measured legs it swims `on_a_clock`, and where no camera
    counts either, it counts what it asked for.

    With `look_deg` it turns that far to each side before every metre, and stands still there for
    a picture: the forward lens sees 29 degrees to a side in water, and what stands nearer than
    it is far to the side only leaves the picture by swimming on. A sighting ends the look, and
    `toward` turns the bow to it: it comes in at the edge of the picture, where the stop alone
    loses it again. A look that came to nothing is not made twice from one place, so a search
    that keeps being called back still gets on. `face_on` turns back to the heading it began on.

    With `clear`, a `keep_clear.KeepClear`, its legs go round what must not be touched.
    """
    __name__ = 'ahead'
    STEP_M = 1.0      # the verb's `duration` can be outlived by one step
    STILL_S = 0.8     # a turning lens smears a thin pole; a search of a still picture takes 0.1 s
    SIDES = (1.0, -1.0)

    def __init__(self, arati, limit_m: float, *, gain: float = 40.0,
                 look_deg: float = 0.0, clear=None):
        self.clear = clear
        self._swim = clear.swim if clear else lambda metres: swim(arati, metres)
        self.look_deg = float(look_deg)
        self._course = arati.held_heading() if look_deg else math.nan
        self.arati, self.limit_m, self.gain = arati, float(limit_m), gain
        self._mark, self._asked, self._measured = arati.travel(), 0.0, True
        self._seen, self._looks = {}, self.SIDES      # by class: the heading it was last seen on
        if look_deg:
            arati.tell_detections('forward', self._saw)

    @property
    def gone_m(self) -> float:
        now = self.arati.travel() if self._mark else None
        leg = now.since(self._mark) if now else None
        return leg.forward_m if leg else self._asked

    def __call__(self, arati=None, should_stop=lambda: False) -> None:
        while self._looks and math.isfinite(self._course):
            side, self._looks = self._looks[0], self._looks[1:]
            self.face_on(side * self.look_deg)
            if should_stop():
                return
            self.arati.pause(self.STILL_S)
            if should_stop():
                return
        self.face_on()                      # a target found to the side and lost left it turned
        self._go(min(self.STEP_M, self.limit_m - self.gone_m))
        if not should_stop():
            self._looks = self.SIDES

    def _saw(self, t: float, records) -> None:
        here = self.arati.travel_at(t) if records else None
        if here is None:
            return
        for r in sorted(records, key=lambda r: r[3]):       # of two of a kind the widest is kept
            self._seen[r[0]] = here.heading_deg + self.arati._bearing_deg('forward', r)

    def toward(self, target: str) -> None:
        """Turn to where `target` was last seen, if this search may turn at all."""
        at = self._seen.get(str(target).strip().lower())
        if at is not None and math.isfinite(self._course):
            self.face_on(at - self._course)

    def face_on(self, aside_deg: float = 0.0) -> None:
        """Turn to `aside_deg` right of the heading the search began on."""
        now = self.arati.held_heading() if math.isfinite(self._course) else math.nan
        if not math.isfinite(now):
            return
        turn_by(self.arati, self._course + aside_deg - now)

    def finish(self) -> None:
        """What is left, in one go. Blind: nothing here says what was passed on the way."""
        self._go(self.limit_m - self.gone_m)

    def _go(self, metres: float) -> None:
        if metres < 0.1:
            return
        self._asked += metres
        left = metres
        if self._measured:
            left, refused = self._swim(metres)
            self._measured = not refused
        if left >= 0.1:
            on_a_clock(self.arati, left, self.gain, self.clear)
