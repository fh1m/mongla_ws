"""wet_verbs -- stage 2 of the control-only water test: every motion verb once.

Run it inside tmux after wet_depth passes, with a human on the kill switch;
like out_and_back it counts down TETHER_S before arming, so it runs untethered. At one
shallow depth, each board verb runs once at a low gain with a hold between, then
`drive` (the MANUAL_CONTROL path the vision verbs use, in DEPTH_HOLD) runs once:

    arm -> 0.5 m -> forward, back, left, right (2 s each) -> yaw right 45,
    yaw left 45 -> drive surge 3 s -> surface -> disarm

What it proves, verb by verb, on video and in Batighor: the axis moves the hull
the way the verb says (frame 4, FRAME_REVERSE), and the board brakes and holds
depth after each one. A refused verb ends the run.

BUILT, NEVER FLOWN. The gains are a first guess, low on purpose.
"""

TETHER_S    = 15       # countdown before arming, on the host
MAX_DEPTH_M = 1.5
DEPTH_M     = 0.5
LEG_S       = 2.0
GAIN        = 30.0     # percent, every translation
TURN_DEG    = 45.0
HOLD_S      = 3.0      # between verbs, so each one shows alone in the record
DRIVE_S     = 3.0
DRIVE_SURGE = 0.5      # of drive's gain cap


def _must(result, what):
    if not getattr(result, 'success', False):
        raise RuntimeError(f'{what} refused: {getattr(result, "message", "no result")}')


def run(mongla, log=None):
    mongla.mission_reset()
    try:
        mongla.countdown(TETHER_S)
        mongla.arm()
        _must(mongla.set_depth(-DEPTH_M, timeout=40.0, settle=3.0), f'set_depth {DEPTH_M} m')
        steps = (
            ('move_forward', lambda: mongla.move_forward(LEG_S, gain=GAIN)),
            ('move_back',    lambda: mongla.move_back(LEG_S, gain=GAIN)),
            ('move_left',    lambda: mongla.move_left(LEG_S, gain=GAIN)),
            ('move_right',   lambda: mongla.move_right(LEG_S, gain=GAIN)),
            ('yaw_right',    lambda: mongla.yaw_right(TURN_DEG, settle=1.0)),
            ('yaw_left',     lambda: mongla.yaw_left(TURN_DEG, settle=1.0)),
            ('drive surge',  lambda: mongla.drive(surge=DRIVE_SURGE, duration=DRIVE_S)),
        )
        for name, verb in steps:
            if log:
                log(f'[VERB ] {name}')
            _must(verb(), name)
            _must(mongla.pause(HOLD_S), f'hold after {name}')
    finally:
        try:
            mongla.surface()
        finally:
            mongla.disarm()
