"""SAUVC Navigation: through the gate 12 m ahead, never touching the orange flare that stands before it.

    ros2 run arati_planner mission sauvc_navigation

"The first task, Navigation, is mandatory and must be completed before attempting any other task."
The gate stands on a line about 12 m from the start, 1.5 m wide and tall, square to the way the hull starts. The orange
flare is 4 to 8 m out; touching it ends the attempt (https://sauvc.org/rulebook/).
"""
import math

from arati_planner.keep_clear import KeepClear
from arati_planner.missions.competition_config import (
    SAUVC_GATE_PASS_DEPTH_M,
    SAUVC_GATE_SIDE,
    SAUVC_KEEP_CLEAR,
    SAUVC_MAX_DEPTH_M,
    SAUVC_MODEL,
    SAUVC_TETHER_PAUSE_S,
)
from arati_planner.swim import go_on, hold_place, swim, turn_by

MAX_DEPTH_M = -SAUVC_MAX_DEPTH_M
DIVES_TO_M = -SAUVC_GATE_PASS_DEPTH_M
GATE = 'final_gate'
REACH_M = 14.0                   # from the start to well past the gate's line
MAP_M = 0.6                      # a gate leaves the hull 0.59 m to either side: a place on the map no surer than that is searched for
FRONT_M = 3.0                    # all of a gate is in the picture from here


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


def in_front(arati, course) -> None:
    """Before the gate and in line with it, when it was found from the side. In green water it came into sight as the hull was all but
    beside it: edge on, 97 px wide, it was placed 3 m short, and swum past in front of it (simulated, 2026-12-26)."""
    for _ in range(2):
        at = arati.where(GATE)
        if not at.known:
            return
        ahead, right = (at.range_m * f(math.radians(at.bearing_deg)) for f in (math.cos, math.sin))
        if not abs(right) > ahead or arati.clear and arati.clear.beside(right):         # and nothing when nobody measured how far it is
            return
        arati.note('gate', f'{ahead:.1f} m ahead and {right:+.1f} m to the right: getting in front of it first')
        swim(arati, ahead - FRONT_M)
        swim(arati, right, axis='sway')
        arati.search(GATE, how='look', seconds=20)
        turn_by(arati, course - arati.held_heading())


def gate(arati, course) -> bool:
    """True when the hull went through by what it saw and measured. False: it swam the distance blind, and may have."""
    began = arati.travel()
    at = arati.where(GATE)
    if at.told and at.sure_m < MAP_M and arati.vision.through(GATE, beyond=1.5):
        # Surveyed, and not in sight from the start: swum to by the pool's map, and put right by the cameras as it comes into view.
        seen = arati.where(GATE).known
        arati.note('gate', 'passed' if seen else 'swum through where the map has it, and never seen', success=seen)
        return True
    for how, seconds in [(SAUVC_GATE_SIDE, 10), ('forward', 25), ('look', 40), ('forward', 10)]:
        if how and arati.search(GATE, how=how, seconds=seconds):
            turn_by(arati, course - arati.held_heading())         # the gate is met square
            in_front(arati, course)
            if arati.vision.through(GATE, beyond=1.5):
                arati.note('gate', 'passed')
                return True
    turn_by(arati, course - arati.held_heading())
    now = arati.travel()
    gone = now.since(began).forward_m if began and now and now.since(began) else 0.0
    arati.note('gate', f'never passed by sight: {REACH_M - gone:.1f} m on, blind', success=False)
    go_on(arati, max(0.0, REACH_M - gone))
    return False
