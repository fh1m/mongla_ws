"""SAUVC 2026 Target Acquisition — drop the ball into the BLUE drum. 30 points.

    "There are 4 colored drums in the arena. One of the drums, chosen at random,
     will be blue in color, while the rest are red in color."  -- 60 cm diameter,
     30 cm deep. Blue 30 points, the red drum carrying the pinger 50, any other
     red 10.  https://sauvc.org/rulebook/

We do not chase the 50-POINT drum. It is identified acoustically -- "RJE
International Pinger Model No. ULB-362B/45 kHz" -- and the rulebook gives it NO
visual marking. The `drum_red_pinger` class in sauvc_sim.yaml is separable only
because the simulator paints a yellow band on that model that no real drum has,
so a detector trained on sim imagery would confidently tag an arbitrary red drum
as the 50-pointer and drop into a 10-point one. No hydrophone is fitted. Blue is
the only drum a camera can actually tell apart, so blue is the target, and
test_sauvc_target_acquisition.py fails if any mission ever steers on the pinger.

Navigation must be completed first: "The first task, Navigation, is mandatory
and must be completed before attempting any other task." This chunk assumes the
gate is behind us -- run `sauvc_navigation` first, or a combinator that does.

Downward-camera axes (full table: .claude/context/perception/downward-camera.md):
    image-X   -> LATERAL strafe   -- align `lat`
    image-Y   -> SURGE fore/aft   -- align `fwd`
The board holds SAUVC_DRUM_HOVER_DEPTH_M throughout; no vision axis moves depth.

Before an armed run, VERIFY the surge sign DISARMED:
    ros2 run mongla_vision vision_thrust_check --camera downward

Run it:
    ros2 run mongla_planner mission sauvc_target_acquisition

Not flown. Guards check names, depths and budgets only.

ON SROT, `move_*`, `set_depth`, `pause` and `stop` are SROT_MOVE primitives: they
enter AUTO, which closes the never-closed depth loop, so the board denies them until
the two bench checks pass. That includes the search creep fallback. The vision
verbs enter DEPTH_HOLD themselves and hold the hover depth while they align.
"""

from mongla_planner.missions.competition_config import (
    SAUVC_ALIGN_GAIN,
    SAUVC_DROPPER_CHANNEL,
    SAUVC_DRUM_ALIGN_S,
    SAUVC_DRUM_CENTRE_ERR_PX,
    SAUVC_DRUM_CLASS,
    SAUVC_DRUM_HOVER_DEPTH_M,
    SAUVC_DRUM_RECHECK_S,
    SAUVC_DRUM_SETTLE_S,
    SEARCH_CREEP_S,
    SEARCH_FORWARD_GAIN,
)

_TASK = 'target_acquisition'
_DWN = '/mongla_detector_downward'
_MODEL = 'sauvc_sim'


def run(mongla, log=None):
    mongla.mission_reset()
    acquire(mongla, log)


def acquire(mongla, log=None):
    """Hover over the blue drum and release. Assumes armed and past the gate."""
    # Asked BEFORE the dive to hover depth: no motion spent on a task that
    # cannot see. The skip-or-abort answer is configured (CAMERA_REQUIRED).
    if not mongla.camera_usable('downward', task='SAUVC drum drop'):
        return
    # No dropper, no dive: the shipped channel is 0 until the deck assigns one.
    if not (isinstance(SAUVC_DROPPER_CHANNEL, int) and 1 <= SAUVC_DROPPER_CHANNEL <= 16):
        mongla.note(_TASK, f'no dropper channel assigned ({SAUVC_DROPPER_CHANNEL!r}): '
                    'skipped before diving', success=False)
        return
    mongla.set_depth(SAUVC_DRUM_HOVER_DEPTH_M, timeout=30)
    mongla.use_camera('downward')
    try:
        mongla.set_model(_MODEL, node=_DWN)
        mongla.set_classes(SAUVC_DRUM_CLASS, node=_DWN)
        aligned = mongla.vision.align(
            SAUVC_DRUM_CLASS, camera='downward', lat=0, fwd=0,
            err=SAUVC_DRUM_CENTRE_ERR_PX, gain=SAUVC_ALIGN_GAIN,
            duration=SAUVC_DRUM_ALIGN_S, fallback=creep_forward)

        # No blind drop here, and that is deliberate -- unlike the gate, an
        # off-target release scores NOTHING rather than something, and the ball
        # is spent. Holding it costs nothing.
        if not aligned:
            mongla.note(_TASK, f'never centred over {SAUVC_DRUM_CLASS}: ball held',
                        success=False)
            if log:
                log(f'[SAUVC] never centred over {SAUVC_DRUM_CLASS} -- ball HELD. '
                    'Check the downward detector resumed and vision.surge_sign.')
            return
        mongla.pause(SAUVC_DRUM_SETTLE_S)
        # The settle can drift the hull off the mouth: release only over a drum
        # seen and centred now, never on the first alignment (#604). No fallback.
        still_over = mongla.vision.align(
            SAUVC_DRUM_CLASS, camera='downward', lat=0, fwd=0,
            err=SAUVC_DRUM_CENTRE_ERR_PX, gain=SAUVC_ALIGN_GAIN,
            duration=SAUVC_DRUM_RECHECK_S)
        if not still_over:
            mongla.note(_TASK, 'drum not centred after the settle: ball held',
                        success=False)
        else:
            out = mongla.fire(SAUVC_DROPPER_CHANNEL)
            mongla.pause(2.0)
            # One attempt, whatever it said: an uncertain release may have
            # dropped the ball, and nothing on the vehicle senses it leave.
            if out:
                mongla.note(_TASK, 'released electrically; the drop is not observed '
                            'on the vehicle: score it from outside video')
            elif getattr(out, 'uncertain', False):
                mongla.note(_TASK, f'release UNCERTAIN ({out.reason}): not retried, '
                            'inspect the dropper', success=False)
            else:
                mongla.note(_TASK, f'release refused: {getattr(out, "reason", "")}',
                            success=False)
    finally:
        mongla.use_camera('forward')


# ── Mission-authored fallback search pattern (pure control) ────────────────────
def creep_forward(mongla):
    """One short forward creep, then return so the vision loop retries."""
    mongla.move_forward(SEARCH_CREEP_S, gain=SEARCH_FORWARD_GAIN)
