"""SAUVC Navigation: through the gate 12 m ahead, never touching the orange flare that stands before it.

    ros2 run arati_planner mission sauvc_navigation

"The first task, Navigation, is mandatory and must be completed before attempting any other task."
The gate stands on a line about 12 m from the start, 1.5 m wide and tall, square to the way the hull starts. The orange
flare is 4 to 8 m out; touching it ends the attempt (https://sauvc.org/rulebook/).
"""
from arati_planner.keep_clear import KeepClear
from arati_planner.missions.competition_config import (
    SAUVC_GATE_PASS_DEPTH_M,
    SAUVC_GATE_SIDE,
    SAUVC_KEEP_CLEAR,
    SAUVC_MAX_DEPTH_M,
    SAUVC_MODEL,
    SAUVC_TETHER_PAUSE_S,
)
from arati_planner.swim import go_on, hold_place, turn_by

MAX_DEPTH_M = -SAUVC_MAX_DEPTH_M
DIVES_TO_M = -SAUVC_GATE_PASS_DEPTH_M
GATE = 'final_gate'
REACH_M = 14.0                   # from the start to well past the gate's line


def run(arati, log=None):
    arati.mission_reset()
    try:
        course = start(arati)
        gate(arati, course)
    finally:
        try:
            arati.surface()
        finally:                 # disarm even if surfacing raises
            arati.disarm()


def start(arati) -> float:
    """Tether off, armed, down to the depth the gate is passed at, and still. Returns the heading: the gate is that way."""
    arati.use_camera('forward')
    arati.set_model(SAUVC_MODEL)
    arati.set_classes([GATE, *SAUVC_KEEP_CLEAR])
    arati.countdown(SAUVC_TETHER_PAUSE_S)
    arati.arm()
    arati.set_depth(SAUVC_GATE_PASS_DEPTH_M, timeout=30)
    hold_place(arati)
    arati.pause(3)
    KeepClear(arati, SAUVC_KEEP_CLEAR)
    return arati.held_heading()


def gate(arati, course) -> bool:
    """True when the hull went through by what it saw and measured. False: it swam the distance blind, and may have."""
    began = arati.travel()
    for how, seconds in [(SAUVC_GATE_SIDE, 10), ('forward', 25), ('look', 40), ('forward', 10)]:
        if how and arati.search(GATE, how=how, seconds=seconds):
            turn_by(arati, course - arati.held_heading())         # the gate is met square
            if arati.vision.through(GATE, beyond=1.5):
                arati.note('gate', 'passed')
                return True
    turn_by(arati, course - arati.held_heading())
    now = arati.travel()
    gone = now.since(began).forward_m if began and now and now.since(began) else 0.0
    arati.note('gate', f'never passed by sight: {REACH_M - gone:.1f} m on, blind', success=False)
    go_on(arati, max(0.0, REACH_M - gone))
    return False
