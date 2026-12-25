"""SAUVC 2026 full run: Navigation, then the flares, then Target Acquisition.

One dive, so the timing bonus is reachable: "(900 - run) x 0.03", and it needs
two tasks. Each chunk is bounded by `arati.task` and rationed by
`arati.use_budget` / `worth_attempting`, so a slow task is abandoned rather
than eating the next one, and a skipped task says why on the scoreboard.

Chunks are called through `navigate()` / `acquire()`, never their `run()`:
each `run()` starts with `mission_reset()`, which re-zeroes the barometer and
must not happen at depth.

    "The first task, Navigation, is mandatory and must be completed before
     attempting any other task."  -- https://sauvc.org/rulebook/

A blind or failed gate transit cannot authorize later tasks. Unconfirmed or
abandoned navigation ends the run through its surface/disarm cleanup. A positive
vision report is an estimated crossing, not independently measured hull passage;
the scoreboard preserves that limit rather than calling it confirmed.

Task 3 (Target Reacquisition, 60) is skipped by name: it needs a gripper this
vehicle does not carry. Task 4, the flares, can be left out (`SAUVC_FLARES_ENABLED`): they are
seen from 4 m in drawn pictures (measured-bars 159), and from how far in water is not known.

Run it:
    ros2 run arati_planner mission sauvc_full

Not flown in water. Rehearsed whole against the stand-in board (measured-bars 152).

`move_*`, `set_depth`, `pause`, `stop` and the turns are SROT_MOVE primitives: they run in
AUTO and hold depth, and the board refuses them all without a healthy barometer
(test_sauvc_srot_port.py). The vision verbs enter POS_HOLD, or DEPTH_HOLD without fresh
flow, and hold depth too.
"""

import math
import time

from arati_planner.client import TaskAbandoned
from arati_planner.missions import sauvc_navigation, sauvc_target_acquisition
from arati_planner.missions.competition_config import (
    SAUVC_DRUM_CLASS,
    SAUVC_DRUM_HOVER_DEPTH_M,
    SAUVC_DRUM_WORST_S,
    SAUVC_FLARE_AGAIN_S,
    SAUVC_FLARE_ASIDE_M,
    SAUVC_FLARE_BAND_M,
    SAUVC_FLARE_DEFAULT_ORDER,
    SAUVC_FLARE_DEPTH_M,
    SAUVC_FLARE_GAIN,
    SAUVC_FLARE_LEGS_S,
    SAUVC_FLARE_LISTEN_S,
    SAUVC_FLARE_LOOK_DEG,
    SAUVC_FLARE_PAST_M,
    SAUVC_FLARE_ROUND_DEG,
    SAUVC_FLARE_SEARCH_M,
    SAUVC_FLARE_SHORT_M,
    SAUVC_FLARE_TOUCH_S,
    SAUVC_FLARE_WIDTH_M,
    SAUVC_FLARES_ENABLED,
    SAUVC_FLARES_WORST_S,
    SAUVC_GATE_PASS_DEPTH_M,
    SAUVC_MODEL,
    SAUVC_NAV_BUDGET_S,
    SAUVC_RESERVE_S,
    SAUVC_RUN_BUDGET_S,
    SAUVC_SEARCH_DEPTH_M,
    SAUVC_TETHER_PAUSE_S,
)
from arati_planner.swim import Ahead, go_near, gone_from, hold_place, look_round, turn_by

DIVES_TO_M = -min(SAUVC_SEARCH_DEPTH_M, SAUVC_GATE_PASS_DEPTH_M, SAUVC_DRUM_HOVER_DEPTH_M,
                  SAUVC_FLARE_DEPTH_M if SAUVC_FLARES_ENABLED else 0.0)

_FWD = '/arati_detector_forward'
# flare_order() speaks colours; the model speaks class names. Unmapped, a colour
# becomes an empty allowlist and a silent [] every frame.
_FLARE_CLASS = {'red': 'flare_red', 'yellow': 'flare_yellow', 'blue': 'flare_blue'}
_LOOKED_FOR = [*_FLARE_CLASS.values(), SAUVC_DRUM_CLASS]

# Each task once: its points (the rulebook's, quoted in each task's module) and
# its worst case. The run budget's verdicts and the opening plan both read it.
_TASKS = {
    'navigation': (15, SAUVC_NAV_BUDGET_S),
    'flares': (120, SAUVC_FLARES_WORST_S),
    'target_acquisition': (30, SAUVC_DRUM_WORST_S),
}


def _worth(arati, name):
    points, worst_s = _TASKS[name]
    return arati.worth_attempting(name, points=points, worst_case_s=worst_s)


def _note_the_plan(arati, budget):
    """Put the budget's dry run on the scoreboard before the clock starts.

    Every task at its worst case, in running order: what the clock allows
    before anything has gone wrong. A run that later skips a task can then be
    read against what was expected of it."""
    from arati_planner.run_budget import Task
    names = [n for n in _TASKS if n != 'flares' or SAUVC_FLARES_ENABLED]
    for name, mode, points in budget.plan(
            [Task(n, _TASKS[n][0], _TASKS[n][1]) for n in names]):
        arati.note(f'plan:{name}', f'{mode} at worst case, {points} points')


def run(arati, log=None):
    arati.mission_reset()
    _note_the_plan(arati, arati.use_budget(SAUVC_RUN_BUDGET_S, reserve_s=SAUVC_RESERVE_S))
    try:
        arati.countdown(SAUVC_TETHER_PAUSE_S)
        arati.arm()
        arati.set_depth(SAUVC_SEARCH_DEPTH_M, timeout=30)
        hold_place(arati)

        if not _navigation(arati, log):
            arati.note('remaining_tasks',
                        'skipped: navigation prerequisite unconfirmed', success=False)
            return
        gate = arati.travel()
        arati.note('target_reacquisition', 'skipped: no gripper fitted', success=False)
        # The flares stand between the gate and the drums, and a wall 1.6 m behind the
        # drums: looking ahead for a flare from the drums would end on it.
        if SAUVC_FLARES_ENABLED:
            _flares(arati, log, gate)
        else:
            arati.note('flares', 'skipped: SAUVC_FLARES_ENABLED is off '
                        '(competition_config.py)', success=False)
        _target_acquisition(arati, log, gate)
    finally:
        # Disarm even if surface raises: a hull left armed after a
        # failed surface is the worse outcome (bead 2s8).
        try:
            arati.surface()
        finally:
            arati.disarm()


def _navigation(arati, log):
    tier = 'ABANDONED'
    try:
        with arati.task('navigation', deadline_s=SAUVC_NAV_BUDGET_S):
            tier = sauvc_navigation.navigate(arati, log).tier
    except TaskAbandoned:
        # A task may abandon while exiting after navigate returned. Its earlier
        # result must not survive the failed task boundary.
        tier = 'ABANDONED'
    passed = tier == 'ESTIMATED_CROSSING'
    if passed:
        msg = f'{tier}: vision report, not independently verified'
    else:
        msg = f'unconfirmed ({tier}): no vision crossing, later tasks not admitted'
    arati.note('navigation', msg, success=passed)
    return passed


def _target_acquisition(arati, log, gate=None):
    v = _worth(arati, 'target_acquisition')
    if not v.attempt:
        return
    try:
        with arati.task('target_acquisition'):
            sauvc_target_acquisition.acquire(arati, log, gate)
    except TaskAbandoned:
        pass


def _flares(arati, log, gate=None):
    v = _worth(arati, 'flares')
    if not v.attempt:
        return
    try:
        with arati.task('flares'):
            arati.use_camera('forward')
            arati.set_model(SAUVC_MODEL, node=_FWD)
            arati.set_depth(SAUVC_FLARE_DEPTH_M, timeout=20)
            # All of them once, from the gate, and the drum: each is then gone to, not searched for.
            arati.set_classes(_LOOKED_FOR, node=_FWD)
            course = arati.held_heading()
            began = time.monotonic()
            look_round(arati, SAUVC_FLARE_ROUND_DEG)
            # The order may come while it looks: what is left of the wait is waited out here.
            order = arati.flare_order(timeout=max(1.0, SAUVC_FLARE_LISTEN_S - (time.monotonic() - began)))
            if order is None:
                arati.note('flares', 'no LoRa order: bumping all, no order bonus',
                            success=False)
                order = SAUVC_FLARE_DEFAULT_ORDER
            for k, colour in enumerate(order):
                cls = _FLARE_CLASS.get(str(colour).lower())
                if cls is None:
                    arati.note('flares', f'unknown colour {colour!r} skipped',
                                success=False)
                    continue
                if not bump(arati, cls, gate) and _worth_again(arati, cls, len(order) - 1 - k):
                    # Now, not after the others: the bonus is for the order.
                    arati.set_classes(_LOOKED_FOR, node=_FWD)
                    look_round(arati, SAUVC_FLARE_ROUND_DEG)
                    bump(arati, cls, gate)
                turn_by(arati, course - arati.held_heading())
    except TaskAbandoned:
        pass


def _worth_again(arati, cls, to_come):
    """A second try at a flare that was missed: 20 points at the least, where 100 s cost 3. It gets only the
    time that the `to_come` flares after it do not need, nor the drum where it can be done."""
    one = SAUVC_FLARE_TOUCH_S + SAUVC_FLARE_LEGS_S
    drum = SAUVC_DRUM_WORST_S if sauvc_target_acquisition.possible(arati) else 0.0
    return arati.worth_attempting(f'{cls} again', points=20, worst_case_s=SAUVC_FLARE_AGAIN_S + one,
                                  keep_s=to_come * one + drum).attempt


def in_the_band(gate):
    """Whether a place on the map can be a flare: past the gate, short of the mat, and not on a wall.
    `gate` is where the hull stood when it was through. A gate's own post, near, has a flare's box."""
    def inside(thing):
        if gate is None:
            return True
        h = math.radians(gate.heading_deg)
        dx, dy = thing.x_m - gate.x_m, thing.y_m - gate.y_m
        ahead, right = dx * math.cos(h) + dy * math.sin(h), dy * math.cos(h) - dx * math.sin(h)
        return SAUVC_FLARE_PAST_M < ahead < SAUVC_FLARE_BAND_M + SAUVC_FLARE_SEARCH_M and abs(right) < SAUVC_FLARE_ASIDE_M
    return inside


def bump(arati, cls, gate=None):
    """Go to one flare on the map, or look for it to the end of the band; run the bow into it by a measured leg, back off.
    True when it was pushed at. A place where it was not is not gone to again."""
    arati.set_classes(cls, node=_FWD)          # before it swims: its place is read again on the way
    known = go_near(arati, cls, SAUVC_FLARE_SHORT_M, inside=in_the_band(gate))
    band_m = SAUVC_FLARE_BAND_M - gone_from(arati, gate)[0]
    search = Ahead(arati, min(SAUVC_FLARE_SEARCH_M, band_m), look_deg=SAUVC_FLARE_LOOK_DEG)
    hit = arati.vision.touch(cls, camera='forward', width=SAUVC_FLARE_WIDTH_M,
                             gain=SAUVC_FLARE_GAIN, duration=SAUVC_FLARE_TOUCH_S,
                             fallback=search)
    search.face_on()
    # Nothing watches the ball fall, so a push is an attempt, not a score.
    if hit.committed:
        arati.note(cls, 'contact attempted; knock-off not confirmed')
    else:
        arati.note(cls, f'{hit.reason}: not pushed', success=False)
    if known:
        arati.mark(known, 'done' if hit.committed else 'tried')
    return bool(hit.committed)
