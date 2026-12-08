"""SAUVC 2026 full run: Navigation, Target Acquisition, then (opt-in) the flares.

One dive, so the timing bonus is reachable: "(900 - run) x 0.03", and it needs
two tasks. Each chunk is bounded by `mongla.task` and rationed by
`mongla.use_budget` / `worth_attempting`, so a slow task is abandoned rather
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
vehicle does not carry. Task 4 is OFF (`SAUVC_FLARES_ENABLED`) until the flare
detection range is measured in water.

Run it:
    ros2 run mongla_planner mission sauvc_full

Not flown. Tests execute the sequencing against a recorder.

`move_*`, `set_depth`, `pause` and `stop` are SROT_MOVE primitives: they
enter AUTO, which closes the never-closed depth loop, so the board denies them until
the two bench checks pass. That includes the search creep fallback. The vision
verbs themselves run in STABILIZE and are not gated (test_sauvc_srot_port.py).
"""

from mongla_planner.client import TaskAbandoned
from mongla_planner.missions import sauvc_navigation, sauvc_target_acquisition
from mongla_planner.missions.competition_config import (
    SAUVC_DRUM_WORST_S,
    SAUVC_FLARE_ALIGN_S,
    SAUVC_FLARE_BACKOFF_S,
    SAUVC_FLARE_DEFAULT_ORDER,
    SAUVC_FLARE_GAIN,
    SAUVC_FLARE_LISTEN_S,
    SAUVC_FLARE_MOVE_S,
    SAUVC_FLARE_PUSH_S,
    SAUVC_FLARE_STOP_FILL,
    SAUVC_FLARES_ENABLED,
    SAUVC_FLARES_WORST_S,
    SAUVC_NAV_BUDGET_S,
    SAUVC_RESERVE_S,
    SAUVC_RUN_BUDGET_S,
    SAUVC_SEARCH_DEPTH_M,
    SAUVC_TETHER_PAUSE_S,
    SEARCH_CREEP_S,
    SEARCH_FORWARD_GAIN,
)

_FWD = '/mongla_detector_forward'
_MODEL = 'sauvc_sim'
# flare_order() speaks colours; the model speaks class names. Unmapped, a colour
# becomes an empty allowlist and a silent [] every frame.
_FLARE_CLASS = {'red': 'flare_red', 'yellow': 'flare_yellow', 'blue': 'flare_blue'}

# Each task once: its points (the rulebook's, quoted in each task's module) and
# its worst case. The run budget's verdicts and the opening plan both read it.
_TASKS = {
    'navigation': (15, SAUVC_NAV_BUDGET_S),
    'target_acquisition': (30, SAUVC_DRUM_WORST_S),
    'flares': (120, SAUVC_FLARES_WORST_S),
}


def _worth(mongla, name):
    points, worst_s = _TASKS[name]
    return mongla.worth_attempting(name, points=points, worst_case_s=worst_s)


def _note_the_plan(mongla, budget):
    """Put the budget's dry run on the scoreboard before the clock starts.

    Every task at its worst case, in running order: what the clock allows
    before anything has gone wrong. A run that later skips a task can then be
    read against what was expected of it."""
    from mongla_planner.run_budget import Task
    names = [n for n in _TASKS if n != 'flares' or SAUVC_FLARES_ENABLED]
    for name, mode, points in budget.plan(
            [Task(n, _TASKS[n][0], _TASKS[n][1]) for n in names]):
        mongla.note(f'plan:{name}', f'{mode} at worst case, {points} points')


def run(mongla, log=None):
    mongla.mission_reset()
    _note_the_plan(mongla, mongla.use_budget(SAUVC_RUN_BUDGET_S, reserve_s=SAUVC_RESERVE_S))
    try:
        mongla.countdown(SAUVC_TETHER_PAUSE_S)
        mongla.arm()
        mongla.set_depth(SAUVC_SEARCH_DEPTH_M, timeout=30)

        if not _navigation(mongla, log):
            mongla.note('remaining_tasks',
                        'skipped: navigation prerequisite unconfirmed', success=False)
            return
        mongla.note('target_reacquisition', 'skipped: no gripper fitted', success=False)
        _target_acquisition(mongla, log)
        if SAUVC_FLARES_ENABLED:
            _flares(mongla, log)
        else:
            mongla.note('flares', 'skipped: SAUVC_FLARES_ENABLED is off '
                        '(flare detection range unmeasured)', success=False)
    finally:
        # Disarm even if surface raises: a hull left armed after a
        # failed surface is the worse outcome (bead 2s8).
        try:
            mongla.surface()
        finally:
            mongla.disarm()


def _navigation(mongla, log):
    tier = 'ABANDONED'
    try:
        with mongla.task('navigation', deadline_s=SAUVC_NAV_BUDGET_S):
            tier = sauvc_navigation.navigate(mongla, log).tier
    except TaskAbandoned:
        # A task may abandon while exiting after navigate returned. Its earlier
        # result must not survive the failed task boundary.
        tier = 'ABANDONED'
    passed = tier == 'ESTIMATED_CROSSING'
    if passed:
        msg = f'{tier}: vision report, not independently verified'
    else:
        msg = f'unconfirmed ({tier}): no vision crossing, later tasks not admitted'
    mongla.note('navigation', msg, success=passed)
    return passed


def _target_acquisition(mongla, log):
    v = _worth(mongla, 'target_acquisition')
    if not v.attempt:
        return
    try:
        with mongla.task('target_acquisition'):
            sauvc_target_acquisition.acquire(mongla, log)
    except TaskAbandoned:
        pass


def _flares(mongla, log):
    v = _worth(mongla, 'flares')
    if not v.attempt:
        return
    try:
        with mongla.task('flares'):
            order = mongla.flare_order(timeout=SAUVC_FLARE_LISTEN_S)
            if order is None:
                mongla.note('flares', 'no LoRa order: bumping all, no order bonus',
                            success=False)
                order = SAUVC_FLARE_DEFAULT_ORDER
            mongla.use_camera('forward')
            mongla.set_model(_MODEL, node=_FWD)
            for colour in order:
                cls = _FLARE_CLASS.get(str(colour).lower())
                if cls is None:
                    mongla.note('flares', f'unknown colour {colour!r} skipped',
                                success=False)
                    continue
                bump(mongla, cls)
    except TaskAbandoned:
        pass


def bump(mongla, cls):
    """Centre on one flare, close to contact range, push, back off."""
    mongla.set_classes(cls, node=_FWD)
    locked = mongla.vision.align(cls, camera='forward', yaw=0, lat=0,
                                 gain=SAUVC_FLARE_GAIN, duration=SAUVC_FLARE_ALIGN_S,
                                 fallback=creep_forward)
    if not locked:
        mongla.note(cls, 'never centred: not bumped', success=False)
        return
    approach = mongla.vision.move(cls, camera='forward', fwd=SAUVC_FLARE_STOP_FILL,
                                  mode='height', gain=SAUVC_FLARE_GAIN,
                                  duration=SAUVC_FLARE_MOVE_S)
    reason = getattr(approach, 'reason', 'FAILED')
    if not approach:
        # The push is timed and blind: only an approach that reached contact
        # range may start it (#607). An operator abort moves no further.
        mongla.note(cls, f'approach {reason}: not pushed', success=False)
        if reason != 'ABORTED':
            mongla.move_back(SAUVC_FLARE_BACKOFF_S, gain=SAUVC_FLARE_GAIN)
        return
    mongla.move_forward(SAUVC_FLARE_PUSH_S, gain=SAUVC_FLARE_GAIN)
    mongla.move_back(SAUVC_FLARE_BACKOFF_S, gain=SAUVC_FLARE_GAIN)
    # Nothing watches the ball fall, so a push is an attempt, not a score.
    mongla.note(cls, 'contact attempted; knock-off not confirmed')


def creep_forward(mongla):
    mongla.move_forward(SEARCH_CREEP_S, gain=SEARCH_FORWARD_GAIN)
