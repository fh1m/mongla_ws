"""SAUVC 2026 Target Acquisition — drop the ball into the BLUE drum. 30 points.

    "There are 4 colored drums in the arena. One of the drums, chosen at random,
     will be blue in color, while the rest are red in color."  -- 60 cm diameter,
     30 cm deep. Blue 30 points, the red drum carrying the pinger 50, any other
     red 10.  https://sauvc.org/rulebook/

We do not chase the 50-POINT drum. It is identified acoustically -- "RJE
International Pinger Model No. ULB-362B/45 kHz" -- and the rulebook gives it NO
visual marking. An early detector had a `drum_red_pinger` class, separable only
because the drawings it learnt from had a yellow band on that drum that no real one
has: it would have tagged an arbitrary red drum as the 50-pointer. No hydrophone is fitted. Blue is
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
    ros2 run arati_vision vision_thrust_check --camera downward

Run it:
    ros2 run arati_planner mission sauvc_target_acquisition

Not flown in water. Rehearsed against the stand-in board, search to release (measured-bars 152).

`move_*`, `set_depth`, `pause`, `stop` and the turns are SROT_MOVE primitives: they run in
AUTO and hold depth, and the board refuses them all without a healthy barometer
(test_sauvc_srot_port.py). The vision verbs enter POS_HOLD, or DEPTH_HOLD without fresh
flow, and hold depth too.
"""

from arati_planner.client import MoveFailed, MoveRejected
from arati_planner.missions.competition_config import (
    SAUVC_MODEL,
    SAUVC_ALIGN_GAIN,
    SAUVC_DROPPER_CHANNEL,
    SAUVC_DRUM_AHEAD_M,
    SAUVC_DRUM_ALIGN_S,
    SAUVC_DRUM_CENTRE_ERR_PX,
    SAUVC_DRUM_CLASS,
    SAUVC_DRUM_HOVER_DEPTH_M,
    SAUVC_DRUM_RIGHT_M,
    SAUVC_SET_MODEL,
)
from arati_planner.swim import go_on, gone_from, nudge, swim, turn_by

DIVES_TO_M = -SAUVC_DRUM_HOVER_DEPTH_M
NEAR_M = 2.0
OTHER_DRUMS = 'drum_red'
THE_SET = 'drum_set'
BEFORE_M = 3.5       # from here a drum's colour is read right, and the whole row of four fits the picture but for its ends
ASIDE_M = 0.7        # and the camera below sees 0.4 m more to each side
BACK_M = 4.0         # from there a drum is in the forward picture: it leaves it 3.7 m short, at this depth

_TASK = 'target_acquisition'
_DWN = '/arati_detector_downward'
_FWD = '/arati_detector_forward'


def run(arati, log=None):
    arati.mission_reset()
    acquire(arati, log)


def possible(arati) -> bool:
    """Whether this hull can do it at all: a dropper on a channel, and a camera that looks down. Where
    it cannot, no time is to be kept for it."""
    return _dropper() and bool(arati.camera_available('downward'))


def _dropper() -> bool:
    return isinstance(SAUVC_DROPPER_CHANNEL, int) and 1 <= SAUVC_DROPPER_CHANNEL <= 16


def acquire(arati, log=None, gate=None):
    """Hover over the blue drum and release. Assumes armed and past the gate: `gate` is the
    `arati.travel()` taken there, else this is the place."""
    # Asked BEFORE the dive to hover depth: no motion spent on a task that
    # cannot see. The skip-or-abort answer is configured (CAMERA_REQUIRED).
    if not arati.camera_usable('downward', task='SAUVC drum drop'):
        return
    # No dropper, no dive: the shipped channel is 0 until the deck assigns one.
    if not _dropper():
        arati.note(_TASK, f'no dropper channel assigned ({SAUVC_DROPPER_CHANNEL!r}): '
                    'skipped before diving', success=False)
        return
    arati.set_depth(SAUVC_DRUM_HOVER_DEPTH_M, timeout=30)
    try:
        for back_m in (BACK_M, 0.0):
            _go_above(arati, gate)
            arati.use_camera('downward')
            arati.set_model(SAUVC_MODEL, node=_DWN)
            arati.set_classes(SAUVC_DRUM_CLASS, node=_DWN)
            _look_below(arati)
            aligned = arati.vision.align(
                SAUVC_DRUM_CLASS, camera='downward', lat=0, fwd=0,
                err=SAUVC_DRUM_CENTRE_ERR_PX, gain=SAUVC_ALIGN_GAIN,
                duration=SAUVC_DRUM_ALIGN_S)
            if aligned or not back_m:
                break
            # Not below: back to where the camera ahead sees the drums again, and once more. Never on ahead: the wall is there.
            arati.use_camera('forward')
            swim(arati, -back_m)

        # No blind drop here, and that is deliberate -- unlike the gate, an
        # off-target release scores NOTHING rather than something, and the ball
        # is spent. Holding it costs nothing.
        if not aligned:
            arati.note(_TASK, f'never centred over {SAUVC_DRUM_CLASS}: ball held',
                        success=False)
            if log:
                log(f'[SAUVC] never centred over {SAUVC_DRUM_CLASS} -- ball HELD. '
                    'Check the downward detector resumed and vision.surge_sign.')
        else:
            # Centred is when it stands there: `align` ends only once the hull is slow, over the drum's place and has just seen it. To wait
            # 3 s and ask the camera again held the ball twice at 4 and 5 cm off the middle: from half a metre a drum fills the picture, and
            # the detector loses it for seconds (simulated, 2026-12-26).
            out = arati.fire(SAUVC_DROPPER_CHANNEL)
            arati.pause(2.0)
            # One attempt, whatever it said: an uncertain release may have
            # dropped the ball, and nothing on the vehicle senses it leave.
            if out:
                arati.note(_TASK, 'released electrically; the drop is not observed '
                            'on the vehicle: score it from outside video')
            elif getattr(out, 'uncertain', False):
                arati.note(_TASK, f'release UNCERTAIN ({out.reason}): not retried, '
                            'inspect the dropper', success=False)
            else:
                arati.note(_TASK, f'release refused: {getattr(out, "reason", "")}',
                            success=False)
    finally:
        arati.use_camera('forward')


def _look_below(arati) -> None:
    """The drum's place was read from metres away: half a metre off is usual, and the camera below sees no further. A cross
    of `ASIDE_M` each way over the floor, which stops the moment the drum is under it. Over a plain mat nothing can be measured,
    and the steps go by the clock."""
    if arati.wait_for(SAUVC_DRUM_CLASS, camera='downward', timeout=2.0):
        return
    with arati.until_seen(SAUVC_DRUM_CLASS, camera='downward') as seen:
        measured = True
        for metres, axis in ((ASIDE_M, 'surge'), (-2 * ASIDE_M, 'surge'), (ASIDE_M, 'surge'),
                             (ASIDE_M, 'sway'), (-2 * ASIDE_M, 'sway'), (ASIDE_M, 'sway')):
            if not seen:
                try:
                    measured = nudge(arati, metres, 0.2, axis, wait=measured)
                except (MoveFailed, MoveRejected):      # stopped by the sighting; anything else raises at the next move
                    if not seen:
                        raise


def _the_whole_set(arati):
    """Where the drums stand with their mat, as one thing (`arati.where`), or None: not found, or this launch has no model of it.
    Gone to as far as `BEFORE_M` and no further: from over its middle the camera ahead sees none of the drums."""
    try:
        arati.set_model(SAUVC_SET_MODEL)
    except RuntimeError as exc:
        arati.log.warning(f'[SAUVC] no model of the whole drum set: {exc}')
        return None
    try:
        arati.set_classes(THE_SET)
        arati.search(THE_SET, how='look', seconds=40)
        at = arati.where(THE_SET)
        return at if at.known else None
    finally:
        arati.set_model(SAUVC_MODEL)
        arati.set_classes([SAUVC_DRUM_CLASS, OTHER_DRUMS])


def _go_above(arati, gate=None) -> None:
    """Find the drum with the forward camera and swim over it. Never seen at all, the hull goes the way to the mat, and the
    downward camera looks from there. Seen and lost again it is looked for again, and nothing is swum blind: the wall is
    2.6 m behind the mat. The red ones stand beside it on the mat: known, they are gone to first, and it is looked for from there."""
    arati.use_camera('forward')
    arati.set_model(SAUVC_MODEL)
    arati.set_classes([SAUVC_DRUM_CLASS, OTHER_DRUMS])

    def along_the_course():
        """The bow as it went through the gate: the mat lies that way, and metres are counted so."""
        if gate is not None:
            turn_by(arati, gate.heading_deg - arati.held_heading())
    if not arati.where(SAUVC_DRUM_CLASS).known:
        along_the_course()
    for how, seconds in (('last_seen', 20), ('look', 40), ('last_seen', 40)):
        if arati.search(SAUVC_DRUM_CLASS, how=how, seconds=seconds):
            if arati.vision.over(SAUVC_DRUM_CLASS):
                return
        at = arati.where(SAUVC_DRUM_CLASS)
        if at.known and at.range_m < NEAR_M:
            return                                  # it left the forward picture metres ago: the camera below looks from here
    if at.known:
        return
    red = arati.where(OTHER_DRUMS)
    if not red.known:
        red = _the_whole_set(arati)
    if red is not None:
        arati.note(_TASK, 'the blue one not found from here, others are: going nearer to them', success=False)
        turn_by(arati, red.bearing_deg)
        go_on(arati, max(0.0, red.range_m - BEFORE_M))
        if arati.search(SAUVC_DRUM_CLASS, how='look', seconds=40):
            arati.vision.over(SAUVC_DRUM_CLASS)
        return                                      # nearer than the mat's place could be told: no blind way after this
    forward, right = gone_from(arati, gate)
    arati.note(_TASK, 'not found ahead: looking down from where the mat should be', success=False)
    along_the_course()                              # 38 degrees off it, 9 m to the right were 5.5 m ahead, into the wall (simulated, 2026-12-26)
    if abs(SAUVC_DRUM_RIGHT_M - right) > 0.3:
        swim(arati, SAUVC_DRUM_RIGHT_M - right, axis='sway')
    go_on(arati, max(0.0, SAUVC_DRUM_AHEAD_M - forward))
