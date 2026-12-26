"""Going a distance from a mission: `swim`, a measured leg seen to its end, and `go_on`, which gets there by the clock
when nothing can be measured.
"""
from __future__ import annotations

import math
import time as _time

from .client import MoveFailed, MoveRejected

SPEED_MPS = 0.4       # as true as 0.2 over 2 and 5 m, and it stops within 0.32 m (measured-bars 170)
CLOCK_MPS = 0.35      # what 40 % makes: 0.37 in the simulator, not measured in water
PUSH_M = 1.0          # between two looks at how far a push on a clock went
# How long a refused move is asked for again. A missing capability never comes; the floor's speed does, a while after the
# hull stands still: moving light hid it for 10 s after a flare (simulated, 2026-12-25).
REFUSED_FOR_S = 3.0
FLOOR_FOR_S = 10.0


def refused_for_s(why) -> float:
    return FLOOR_FOR_S if 'fresh velocity' in str(why) else REFUSED_FOR_S


def leg_budget_s(leg_m: float, speed_mps: float = SPEED_MPS) -> float:
    """How long a measured leg gets: twice its time at speed, and ten seconds."""
    return 10.0 + 2.0 * abs(float(leg_m)) / float(speed_mps)


def swim(arati, metres: float, speed_mps: float = SPEED_MPS, axis: str = 'surge', wait: bool = True) -> tuple:
    """`move_distance`, asked for the rest each time stale flow stops it, until its time is up.
    Negative metres go astern, or to port with `axis='sway'`.

    Returns `(left_m, refused)`: what the camera says is left, 0.0 when it arrived, and
    whether the board would not start it at all. A cancel is raised. `wait=False`: a refused leg is not asked for again.
    """
    way = -1.0 if metres < 0 else 1.0
    left, end = float(metres), _time.monotonic() + leg_budget_s(metres, speed_mps)
    asked, why = _time.monotonic(), 'DENIED'
    while _time.monotonic() < end:
        before = arati.travel()
        try:
            arati.move_distance(target=left, speed_mps=float(speed_mps),
                                timeout=max(5.0, end - _time.monotonic()),
                                **({} if axis == 'surge' else {'target_name': axis}))
            return 0.0, False
        except (MoveFailed, MoveRejected) as exc:
            why, said = getattr(exc, 'code_name', 'DENIED'), str(exc)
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
            asked = _time.monotonic()
        elif not wait or _time.monotonic() >= asked + refused_for_s(said):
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


def nudge(arati, metres: float, speed_mps: float = SPEED_MPS, axis: str = 'surge', wait: bool = True) -> bool:
    """A step of a metre or so any way: measured, or by the clock when the board refuses it for want of a floor to see.
    Returns whether it was measured.

    Over the drums' mat in dim water the whole picture is one plain colour: no speed, every measured step refused, and the hull stood
    for 100 s over the one place it could not see from, half a metre short of the drum (simulated, 2026-12-26). By the clock it gets away.
    """
    left, refused = swim(arati, metres, speed_mps, axis, wait)
    if not refused:
        return True
    push = {('surge', True): arati.move_forward, ('surge', False): arati.move_back,
            ('sway', True): arati.move_right, ('sway', False): arati.move_left}[axis, left > 0]
    push(abs(left) / clock_mps(40.0), gain=40.0)
    return False


def go_on(arati, metres: float) -> None:
    """So many metres ahead whatever happens: measured, and what cannot be measured by the clock. Round what must not be
    touched, when the mission said what that is."""
    clear = getattr(arati, 'clear', None)
    left, _ = clear.swim(metres) if clear else swim(arati, metres)
    if left >= 0.1:
        on_a_clock(arati, left, clear=clear)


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
