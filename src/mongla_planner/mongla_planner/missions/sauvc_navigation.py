"""SAUVC 2026 Navigation — swim through the red/green gate. THE mandatory task.

The rulebook is unambiguous about why this mission exists and every other SAUVC
mission does not yet: *"The first task, Navigation, is mandatory and must be
completed before attempting any other task."* Fail this and the maximum
achievable score for the whole run is zero, so nothing else is worth building
until this is solid.

    "The aim of this task is to swim through a gate placed at the bottom of the
     pool." -- 15 Points. The gate is "150cm wide and 100cm tall" with "striped
     red and green markings", "approximately 16m away from the starting zone".

Shape follows task_gate.py: two-verb vision (align to centre, then move to
transit), a mission-authored creep as the search fallback, and no verb that
aborts the run. The one addition is the terminal branch -- if the gate is never
locked we dead-reckon the leg anyway, because a perception miss must not zero a
task that gates all scoring.

Run it:
    ros2 launch mongla_manager bringup.launch.py vision:=true
    ros2 run mongla_planner mission sauvc_navigation

`run()` is self-contained (arm, dive, navigate, surface, disarm). The full SAUVC
combinator calls `navigate()` instead and owns arming and cleanup itself.

Not flown. Verified only that it imports, that its class names match the
shipped sauvc_sim model, that its depths respect the sloping floor and that its
durations fit the run budget. The detector is sim-trained and unvalidated on
real water; SAUVC_BLIND_TRANSIT_S is an unmeasured guess.

ON SROT, `move_*`, `set_depth`, `pause` and `stop` are SROT_MOVE primitives: they
enter AUTO, which closes the never-closed depth loop, so the board denies them until
the two bench checks pass. That includes the search creep fallback. The vision
verbs themselves run in STABILIZE and are not gated (test_sauvc_srot_port.py).
"""

from dataclasses import dataclass

from mongla_control.motion_vision import _CODE_NAME
from mongla_planner.client import TaskAbandoned
from mongla_planner.missions.competition_config import (
    SAUVC_NAV_BUDGET_S,
    SAUVC_ALIGN_ERR_PX,
    SAUVC_ALIGN_GAIN,
    SAUVC_APPROACH_GAIN,
    SAUVC_BLIND_GAIN,
    SAUVC_BLIND_TRANSIT_ENABLED,
    SAUVC_BLIND_TRANSIT_S,
    SAUVC_GATE_ALIGN_S,
    SAUVC_GATE_COMMIT_S,
    SAUVC_GATE_MOVE_S,
    SAUVC_GATE_PASS_DEPTH_M,
    SAUVC_SEARCH_DEPTH_M,
    SAUVC_TETHER_PAUSE_S,
    SEARCH_CREEP_S,
    SEARCH_FORWARD_GAIN,
)

_FWD = '/mongla_detector_forward'

# The stem of the shipped SAUVC model. `sauvc_sim.hef` is on the vehicle at
# ~/hailo_models; `sim_sauvc_v1` is NOT, so naming that stem would silently drop
# the detector onto the 3-4 Hz PyTorch path. Class names come from its own
# sauvc_sim.yaml sidecar -- 'final_gate' is the Navigation gate, 'qual_gate' is
# the separate full-height qualifying gate and is a different task.
_MODEL = 'sauvc_sim'
_GATE  = 'final_gate'


def run(mongla, log=None):
    """Full standalone SAUVC Navigation run: arm, navigate, surface, disarm."""
    mongla.mission_reset()
    try:
        mongla.countdown(SAUVC_TETHER_PAUSE_S)
        mongla.arm()
        mongla.set_depth(SAUVC_SEARCH_DEPTH_M, timeout=30)
        # The board holds heading itself at 500 Hz (DEPTH_HOLD for vision, AUTO
        # for moves), which is what keeps the blind-transit line straight.
        # Alone, the run has no other deadline: a stuck search would run until
        # the operator stopped it (bead bx8). The task cancels at the budget.
        try:
            with mongla.task('navigation', deadline_s=SAUVC_NAV_BUDGET_S):
                navigate(mongla, log)
        except TaskAbandoned:
            if log:
                log(f'[NAV  ] abandoned at the {SAUVC_NAV_BUDGET_S:.0f} s budget')
    finally:
        # Surfacing at the end of the run is worth +5 in the rulebook and costs
        # nothing, so it is part of the mission rather than left to buoyancy.
        # Disarm even if surface raises: a hull left armed after a
        # failed surface is the worse outcome (bead 2s8).
        try:
            mongla.surface()
        finally:
            mongla.disarm()


# What the gate leg can claim, strongest first. Only an estimated crossing
# admits later tasks; none of these is measured whole-hull passage (#79, #518).
NAV_TIERS = (
    'ESTIMATED_CROSSING',  # the gate ran off the frame around the camera axis
    'COMMIT_UNVERIFIED',   # the commit leg ran; nothing says the hull crossed
    'BLIND_TRANSIT',       # a timed leg on heading alone
    'NOT_LOCKED',          # the gate was never centred; nothing was driven
)
# A pass-through that ended without a commit, under the vision verb's own name
# (the server's outcome names, plus the DSL's 'FAILED'), when no blind leg
# follows it. Read from the one table, so a new outcome cannot be refused here.
VISION_MISSES = tuple(sorted(
    {n for n in _CODE_NAME.values() if n not in ('ALIGNED',) + NAV_TIERS} | {'FAILED'}))


@dataclass(frozen=True)
class NavOutcome:
    """The gate leg's result, by the evidence it was earned on.

    True only for ESTIMATED_CROSSING, so `if navigate(...)` keeps meaning what
    it meant; the tier name is what reaches the scoreboard. A vision verdict
    that is not a crossing (LOST, TIMEOUT, ...) passes through under its own
    name when no blind leg follows it.
    """
    tier: str

    def __post_init__(self):
        if self.tier not in NAV_TIERS + VISION_MISSES:
            raise ValueError(f'not a navigation outcome: {self.tier!r}')

    def __bool__(self):
        return self.tier == 'ESTIMATED_CROSSING'


def navigate(mongla, log=None):
    """The task itself. Assumes armed and at search depth.

    Returns a `NavOutcome`, true only when the vision transit reported an
    estimated pass; this is not independently measured whole-hull crossing
    evidence. Every other tier blocks later tasks in the full run.
    """
    mongla.resume_detector('forward')
    mongla.set_model(_MODEL, node=_FWD)
    mongla.set_classes(_GATE, node=_FWD)

    # Drop to the pass depth BEFORE centring, so the align and the transit see
    # the gate from the same height and the hull is not changing depth while
    # driving at a 1.0 m tall opening.
    mongla.set_depth(SAUVC_GATE_PASS_DEPTH_M, timeout=20)

    # ── Centre the gate (yaw+lat); creep forward to find it if not yet seen ───
    locked = mongla.vision.align(
        _GATE, camera='forward', yaw=0, lat=0,
        err=SAUVC_ALIGN_ERR_PX, gain=SAUVC_ALIGN_GAIN,
        duration=SAUVC_GATE_ALIGN_S, fallback=creep_forward)

    # ── Drive THROUGH: fwd unset = pass-through, so the verb keeps driving
    #    until the gate leaves the frame and then commits for a further window
    #    to physically clear the posts. A fill stop would park us in front.
    passed = None
    if locked:
        passed = mongla.vision.move(
            _GATE, camera='forward',
            fwd=None, hold=SAUVC_GATE_COMMIT_S,
            gain=SAUVC_APPROACH_GAIN, duration=SAUVC_GATE_MOVE_S,
            fallback=creep_forward)

    # ── Selector[precise, always_act] ────────────────────────────────────────
    # Navigation gates every other point in the run, so a perception miss must
    # degrade to an attempt, never to a stop. The rulebook gives the distance
    # ("approximately 16m away from the starting zone"), which is exactly enough
    # to dead-reckon the leg. This is a PARAMETER, not a branch to comment out.
    #
    # PRECONDITION, and it is not a comfortable one. This reaches the gate only
    # if the hull started inside the starting zone pointing at it and the heading
    # lock held the line. Perception failure and heading error are CORRELATED --
    # murky water or a bad start pose causes both -- so this branch fires exactly
    # when it is least likely to work, and a wall touch is -5. It is still the
    # right trade (zero is worse), but do not read it as a reliable fallback.
    # Not after a commit leg (#79): an unverified pass-through already drove
    # past where the gate was last seen, and a second, blind leg on top of
    # it is the one way to reach the far wall.
    if passed:
        outcome = NavOutcome('ESTIMATED_CROSSING')
    elif getattr(passed, 'committed', False):
        outcome = NavOutcome('COMMIT_UNVERIFIED')
    elif SAUVC_BLIND_TRANSIT_ENABLED:
        if log:
            log('[SAUVC] gate never locked -- blind transit, '
                f'{SAUVC_BLIND_TRANSIT_S:.0f}s at gain {SAUVC_BLIND_GAIN}')
        mongla.move_forward(SAUVC_BLIND_TRANSIT_S, gain=SAUVC_BLIND_GAIN)
        outcome = NavOutcome('BLIND_TRANSIT')
    elif passed is None:
        outcome = NavOutcome('NOT_LOCKED')
    else:
        name = getattr(passed, 'reason', None)
        if name not in VISION_MISSES:
            if log:
                log(f'[SAUVC] gate leg ended {name!r}, recorded as FAILED')
            name = 'FAILED'
        outcome = NavOutcome(name)

    mongla.pause_detector('forward')
    return outcome


# ── Mission-authored fallback search pattern (pure control) ────────────────────
def creep_forward(mongla):
    """One short forward creep, then return so the vision loop retries."""
    mongla.move_forward(SEARCH_CREEP_S, gain=SEARCH_FORWARD_GAIN)
