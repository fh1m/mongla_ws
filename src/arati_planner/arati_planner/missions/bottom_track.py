"""bottom_track -- the downward camera measures every leg; score it against the tape.

    0.4 m down -> a box on a held heading: forward 1 m, right 0.5 m, back 1 m, left 0.5 m
               -> a square of forward 1 m legs with four 90 degree turns right
               -> out 2 m and back 2 m
               -> a measured curve: 2 m through 90 degrees right, held on the camera
               -> an arc: forward at 6 deg/s for 15 s (90 degrees right)
               -> a fast arc: forward at 20 deg/s for 4.5 s (90 degrees left) -> surface

Every leg is a move_distance, closed on the board's distance estimator from the
downward camera's flow (it refuses without the measured-distance profile and fresh
flow). After the dive the board is put in POS_HOLD, so between verbs it holds its
point on flow instead of drifting in DEPTH_HOLD; each leg ends settled on the board,
and the pause after it holds the hull still on the same flow while a diver reads the
tape. Without fresh flow POS_HOLD is refused and the mission stops there, before
any leg. Each loop returns to its start, so its closure is a
second measurement.

After the run, put the taped legs, body frame at each leg's start, signed, in order
(turns are not legs), into a truth file and score the bag:

    {"closures": [{"name": "box", "legs": [1, 4]}, {"name": "square", "legs": [5, 8]},
                  {"name": "out and back", "legs": [9, 10]}],
     "legs": [
      {"forward_m": 1.0, "right_m": 0.0}, {"forward_m": 0.0, "right_m": 0.5},
      {"forward_m": -1.0, "right_m": 0.0}, {"forward_m": 0.0, "right_m": -0.5},
      {"forward_m": 1.0, "right_m": 0.0}, {"forward_m": 1.0, "right_m": 0.0},
      {"forward_m": 1.0, "right_m": 0.0}, {"forward_m": 1.0, "right_m": 0.0},
      {"forward_m": 2.0, "right_m": 0.0}, {"forward_m": -2.0, "right_m": 0.0},
      {"forward_m": 1.27, "right_m": 1.27, "curve": {"metres": 2.0, "turn_deg": 90}},
      {"forward_m": 0.9, "right_m": 0.4}, {"forward_m": 0.6, "right_m": -0.25}]}

The last three entries turn on their way. Each is the chord, taped from where it started to
where it stopped, in the body frame at its start; none returns, so they are in no closure.
The curve is a move_distance: it should end where it was asked in any current, which the two
arcs, run on a clock, do not promise. The slow arc stays under the turn the median control flow trusts; the fast
one turns past it, so only the rotation fit (control_flow_turns, measured-bars §135)
measures it, and the two chords score that on the same day. Each
loop closes on its own, so a bad box cannot hide behind a good square.

    tools/pool/bottom_track_score.py RUN/bag truth.json

The numbers above are what was asked; the truth file holds what the tape says.
For the run's verdict (the scorer's measurement, arrival, hold and route), give
each leg what it planned beside what was taped, and the drift of each pause
measured off the tape, not by flow; without them the run is INCONCLUSIVE:

    {"forward_m": 0.97, "right_m": 0.01, "planned": {"forward_m": 1.0, "right_m": 0.0}}
    "holds": [{"after_leg": 1, "drift_m": 0.02}, ...]

BUILT, NEVER FLOWN. The bars are in measured-bars section 131.
"""

METRIC       = True     # preflight: camera flow must be reaching the board before any leg
TETHER_S     = 15       # countdown before arming; `--countdown 0` skips it
MAX_DEPTH_M  = 1.5      # refuse if the pool's depth floor is set deeper than this
DEPTH_M      = -0.4
DIVE_TIMEOUT = 30.0
SPEED_MPS    = 0.2      # the board's speed cap on each leg
LEG_TIMEOUT  = 30.0
TURN_DEG     = 90.0
TURN_TIMEOUT = 20.0
SETTLE_S     = 3.0      # at rest between legs: the tape is read on a still hull

BOX = ((1.0, 'surge'), (0.5, 'sway'), (-1.0, 'surge'), (-0.5, 'sway'))
SQUARE_SIDE_M = 1.0
OUT_M = 2.0
CURVE_M, CURVE_DEG = 2.0, 90.0
ARC_S = 15.0
# Right, 90 degrees over ARC_S. Slow on purpose: the control flow the board
# steers on is refused past 0.03 rad per baseline (flow_frame,
# CONTROL_FLOW_MAX_ROTATION_RAD), 7.16 deg/s at the 0.24 s baseline; at 15 deg/s
# even a 120 ms baseline is refused. test_bottom_track_arc_keeps_control_flow.
ARC_RATE_DEG_S = 6.0
ARC_GAIN = 25.0
# Left, 90 degrees over FAST_ARC_S: past CONTROL_FLOW_MAX_ROTATION_RAD at every
# baseline, so the board hears camera flow through it only with control_flow_turns.
FAST_ARC_S = 4.5
FAST_ARC_RATE_DEG_S = -20.0


def legs():
    """Every leg in order, (metres, axis, turn after it in degrees right)."""
    out = [(target, axis, 0.0) for target, axis in BOX]
    out += [(SQUARE_SIDE_M, 'surge', TURN_DEG)] * 4
    out += [(OUT_M, 'surge', 0.0), (-OUT_M, 'surge', 0.0)]
    return out


def run(arati, log=None):
    arati.mission_reset()
    try:
        arati.countdown(TETHER_S)
        arati.arm()
        arati.set_depth(DEPTH_M, timeout=DIVE_TIMEOUT, settle=SETTLE_S)
        arati.set_mode('POS_HOLD')
        for target, axis, turn in legs():
            if log:
                log(f'[TRACK] {axis} {target:+.2f} m')
            arati.move_distance(target=target, target_name=axis, speed_mps=SPEED_MPS,
                                 timeout=LEG_TIMEOUT)
            arati.pause(SETTLE_S)
            if turn:
                arati.yaw_right(turn, timeout=TURN_TIMEOUT, settle=SETTLE_S)
        if log:
            log(f'[TRACK] curve {CURVE_M:.1f} m through {CURVE_DEG:+.0f} degrees')
        arati.move_distance(target=CURVE_M, speed_mps=SPEED_MPS, turn_deg=CURVE_DEG,
                             timeout=LEG_TIMEOUT)
        arati.pause(SETTLE_S)
        if log:
            log(f'[TRACK] arc {ARC_RATE_DEG_S:+.0f} deg/s for {ARC_S:.0f} s')
        arati.move_arc(ARC_S, ARC_RATE_DEG_S, gain=ARC_GAIN, timeout=LEG_TIMEOUT)
        arati.pause(SETTLE_S)
        if log:
            log(f'[TRACK] fast arc {FAST_ARC_RATE_DEG_S:+.0f} deg/s for {FAST_ARC_S:.1f} s')
        arati.move_arc(FAST_ARC_S, FAST_ARC_RATE_DEG_S, gain=ARC_GAIN, timeout=LEG_TIMEOUT)
        arati.pause(SETTLE_S)
    finally:
        try:
            arati.surface()
        finally:
            arati.disarm()
