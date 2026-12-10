"""wet_depth -- the first wet run: the board's depth loop, closed in AUTO, shallow.

Stage 1 of the control-only water test (first-pool-verification.md section 1).
Run it inside tmux on the vehicle, with a human on the kill switch. It counts
down TETHER_S on the host before arming, so the tether can be pulled; tethered,
the countdown is just a wait.

    arm -> 0.3 m, hold -> 0.5 m, hold -> surface -> disarm

Each hold is a `pause`: one SROT_MOVE in which the board holds depth and heading
and moves nothing else, so the record shows the depth loop alone. Rev 17 changed
what the depth gains mean and 3c44008 restored the old integral ceiling
(srot-control-board#154): this run is the first water check of that.

A refused verb ends the run: the board said no, and the next step would act on a
depth it never reached. Watch `depth`, `DEPTH_OUT` and the mode in Batighor.

BUILT, NEVER FLOWN.
"""

TETHER_S    = 15       # countdown before arming, on the host
MAX_DEPTH_M = 1.5        # the deepest floor this run accepts (shield_max_depth_m)
STEPS_M     = (0.3, 0.5) # positive metres down, shallow first
SETTLE_S    = 3.0        # the board must hold the target this long to finish set_depth
TIMEOUT_S   = 40.0
HOLD_S      = 20.0       # depth hold to record, per step


def _must(result, what):
    if not getattr(result, 'success', False):
        raise RuntimeError(f'{what} refused: {getattr(result, "message", "no result")}')


def run(mongla, log=None):
    mongla.mission_reset()
    try:
        mongla.countdown(TETHER_S)
        mongla.arm()
        for down in STEPS_M:
            _must(mongla.set_depth(-down, timeout=TIMEOUT_S, settle=SETTLE_S),
                  f'set_depth {down} m')
            if log:
                log(f'[DEPTH] at {down} m: holding {HOLD_S:.0f} s')
            _must(mongla.pause(HOLD_S), f'hold at {down} m')
    finally:
        # surface() is the last motion; disarm even if it raises.
        try:
            mongla.surface()
        finally:
            mongla.disarm()
