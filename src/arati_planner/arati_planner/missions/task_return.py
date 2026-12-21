"""Return task — find gate again, pass back through, style roll.

Two-verb vision: align() re-centres on the gate (creeping to find it),
move() drives back through on bbox-height fill, then a style roll.

Standalone test (gate_sharks.pt present):
    ros2 run arati_planner mission task_return

Called by full_mission_2026 combinator after torpedo_task.
"""

from arati_planner.missions.competition_config import (
    RETURN_HEADING_DEG,
    GATE_PASS_DEPTH_M,
    GATE_SEARCH_DEPTH_M,
    GATE_PASS_FWD_FILL,
    ALIGN_ERR_PX,
    ALIGN_GAIN,
    APPROACH_GAIN,
    SEARCH_FORWARD_GAIN,
    SEARCH_CREEP_S,
)

_FWD = '/arati_detector_forward'


def run(arati, log=None):
    arati.mission_reset()
    if RETURN_HEADING_DEG is not None:
        arati.turn(RETURN_HEADING_DEG)

    arati.resume_detector('forward')
    arati.set_model('gate_sharks', node=_FWD)
    arati.set_classes('gate', node=_FWD)

    # ── Centre on the return gate, descend, drive through ─────────────────────
    arati.vision.align(
        'gate', camera='forward', yaw=0, lat=0,
        err=ALIGN_ERR_PX, gain=ALIGN_GAIN, duration=15,
        fallback=creep_forward)
    arati.set_depth(GATE_PASS_DEPTH_M, timeout=20)
    arati.vision.move(
        'gate', camera='forward',
        fwd=GATE_PASS_FWD_FILL, mode='height',
        gain=APPROACH_GAIN, duration=25,
        fallback=creep_forward)

    arati.pause_detector('forward')
    arati.pause(1.0)

    # ── Surface, then style roll ───────────────────────────────────────────────
    arati.set_depth(GATE_SEARCH_DEPTH_M, timeout=20)
    arati.style_roll(flips=1)


# ── Mission-authored fallback search patterns (pure control) ────────────────────
def creep_forward(arati):
    """One short forward creep, then return so the vision loop retries."""
    arati.move_forward(SEARCH_CREEP_S, gain=SEARCH_FORWARD_GAIN)
