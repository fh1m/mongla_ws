"""SAUVC qualification: out through the hanging gate 10 m ahead, a clockwise U-turn, back through it.

    ros2 run arati_planner mission sauvc_qualification

It starts touching the wall. The gate is 1.5 m wide, 1 m deep and hangs from the surface; touching any of its three sides,
the floor, a wall or the surface fails the run. One point for the way out, two for both; time breaks ties, and the best
15 teams go on (https://sauvc.org/rulebook/).
"""
from arati_planner.missions.competition_config import (
    SAUVC_MODEL,
    SAUVC_QUAL_MAX_DEPTH_M,
    SAUVC_QUAL_PASS_DEPTH_M,
    SAUVC_TETHER_PAUSE_S,
)
from arati_planner.swim import go_on, hold_place, turn_by

MAX_DEPTH_M = -SAUVC_QUAL_MAX_DEPTH_M
DIVES_TO_M = -SAUVC_QUAL_PASS_DEPTH_M
GATE = 'qual_gate'
OUT_M, BEYOND_M = 12.5, 2.5      # from the wall to clear of the gate; and past it, where the whole gate is in the picture again


def run(arati, log=None):
    arati.mission_reset()
    try:
        arati.use_camera('forward')
        arati.set_model(SAUVC_MODEL)
        arati.set_classes(GATE)
        arati.countdown(SAUVC_TETHER_PAUSE_S)
        arati.arm()
        arati.set_depth(SAUVC_QUAL_PASS_DEPTH_M, timeout=20)
        hold_place(arati)
        out = arati.held_heading()
        passed = through(arati, out, OUT_M)
        arati.yaw_right(180)                                      # clockwise, as in the video
        passed += through(arati, out + 180.0, 2 * BEYOND_M)
        return passed
    finally:
        try:
            arati.surface()
        finally:                                                  # disarm even if surfacing raises
            arati.disarm()


def through(arati, heading, reach_m) -> int:
    """1 when it went through by what it saw; else it swims the way blind, and may have."""
    turn_by(arati, heading - arati.held_heading())
    if arati.search(GATE, how='forward', seconds=reach_m / 0.5) and arati.vision.through(GATE, beyond=BEYOND_M):
        arati.note('gate', 'passed')
        return 1
    arati.note('gate', 'not passed by sight: on, blind', success=False)
    go_on(arati, BEYOND_M)
    return 0
