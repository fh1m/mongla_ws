"""SAUVC finals: the gate, the three flares in order, the drum when there is a dropper, the Surfacing Square when it is on the map, up.

    ros2 run arati_planner mission sauvc_full

Points: gate 15, a flare 20 each, all three in the order given 60 more, the blue drum 30, surfacing 5 and 20 more inside the square, and 0.03 for every second left of 900.
Only the best attempt counts, and a new one starts from the starting zone (https://sauvc.org/rulebook/).
Flown in the simulator, never in water.
"""
from arati_planner.client import TaskAbandoned
from arati_planner.missions import sauvc_target_acquisition
from arati_planner.missions.competition_config import (
    SAUVC_FLARE_DEPTH_M,
    SAUVC_FLARE_ORDER,
    SAUVC_FLARES_S,
    SAUVC_GATE_PASS_DEPTH_M,
    SAUVC_MAX_DEPTH_M,
    SAUVC_RESERVE_S,
    SAUVC_RUN_BUDGET_S,
)
from arati_planner.missions.sauvc_navigation import gate, start
from arati_planner.swim import go_on, turn_by

MAX_DEPTH_M = -SAUVC_MAX_DEPTH_M
SQUARE = 'surfacing_square'
DIVES_TO_M = -min(SAUVC_FLARE_DEPTH_M, SAUVC_GATE_PASS_DEPTH_M)


def run(arati, log=None):
    arati.mission_reset()
    arati.use_budget(SAUVC_RUN_BUDGET_S, reserve_s=SAUVC_RESERVE_S)
    try:
        course = start(arati)
        gate(arati, course)                  # blind or not, it goes on: a gate passed unseen counts as well
        after = arati.travel()
        try:
            with arati.task('flares', deadline_s=SAUVC_FLARES_S):
                flares(arati, course)
        except TaskAbandoned:
            pass
        if sauvc_target_acquisition.possible(arati):
            sauvc_target_acquisition.acquire(arati, log, after)
        to_the_square(arati)
    finally:
        try:
            arati.surface()
        finally:                             # disarm even if surfacing raises
            arati.disarm()


def to_the_square(arati) -> None:
    """20 more for coming up inside the floating frame. No model knows it, so it is gone to only when it was MEASURED on the pool's map."""
    at = arati.where(SQUARE)
    if at.told and at.sure_m < 1.0:
        res = arati.vision.over(SQUARE, duration=120)
        if not res:
            # The board gives a place up when its doubt has grown, for a camera ought to see it by then. None knows the square: it was
            # given up 3.8 m short of it after 20 (simulated, 2026-12-26), where coming up is worth nothing.
            at = arati.where(SQUARE)
            turn_by(arati, at.bearing_deg)
            go_on(arati, at.range_m)
        arati.note(SQUARE, 'under it, by the map' if res else f'{res.reason}: the rest of the way measured, by the map')


def flares(arati, course) -> int:
    """First where all three stand, then into them one after the other. Returns how many were gone into."""
    arati.set_depth(SAUVC_FLARE_DEPTH_M, timeout=20)
    arati.set_classes(SAUVC_FLARE_ORDER)
    if arati.clear:
        arati.clear.others = SAUVC_FLARE_ORDER                  # looked for, and not run over on the way
    for metres in (0, 3, 3):
        turn_by(arati, course - arati.held_heading())
        if metres:
            go_on(arati, metres)
        for flare in SAUVC_FLARE_ORDER:
            at = arati.where(flare)
            if not at.known:
                arati.search(flare, how='last_seen' if at.told else 'look')
        if all(arati.where(flare).known for flare in SAUVC_FLARE_ORDER):
            break

    told = arati.flare_order(timeout=1.0)    # over the radio, once that works
    order = [f'flare_{colour}' for colour in told] if told else SAUVC_FLARE_ORDER
    hit = []
    for turn, flare in enumerate(order):        # the order is worth 60, another look costs one or two: so it is looked for before the next
        if touch(arati, flare, 'last_seen') or len(hit) == turn and touch(arati, flare, 'look'):
            hit.append(flare)
    hit += [flare for flare in order if flare not in hit and touch(arati, flare, 'look')]     # 20 each, in any order
    return len(hit)


def touch(arati, flare, search) -> bool:
    res = arati.vision.touch(flare, search=search)
    arati.note(flare, ('gone into' + (', and it was felt' if res.touched else ', nothing felt')) if res else f'{res.reason}: not touched',
               success=bool(res))
    return bool(res)
