"""pool_route -- dive, hold, forward, turn round clockwise, forward, hold, surface.

    0.4 m down -> hold 3 s -> forward 3 s -> right 90 -> right 90
               -> forward 3 s (the same line home) -> hold 5 s -> surface -> disarm

No camera and no position: every step is one board verb, with the board holding
depth and heading. The second forward leg is as long as the first, so the vehicle
ends near where it started; how near is drift nobody has measured.

The last hold is the window for the kill switch. A diver who turns it cuts thruster
power; the manager sees it, ends the mission and disarms.

To change it, copy it to the deck and edit the copy (no build needed):

    ros2 run mongla_planner mission --new my_route --from pool_route
    nano ~/mongla/deck/missions/my_route.py
    ros2 run mongla_planner mission my_route --dry-run

BUILT, NEVER FLOWN. The gain and every duration are unmeasured in water.
"""

# Edit these. Times are seconds, depth is metres and negative is down.
TETHER_S     = 15       # countdown before arming; `--countdown 0` skips it
MAX_DEPTH_M  = 1.5      # refuse if the pool's depth floor is set deeper than this
DEPTH_M      = -0.4
DIVE_TIMEOUT = 30.0     # give up, surface and disarm if the depth is not reached
HOLD_START_S = 3.0
OUT_S        = 3.0
BACK_S       = OUT_S    # equal, so it comes back to the start
GAIN         = 40.0     # percent forward thrust
TURN_DEG     = 90.0     # sent twice, clockwise
TURN_TIMEOUT = 20.0
SETTLE_S     = 1.0      # be still this long before the next step
HOLD_END_S   = 5.0      # the kill-switch window


def run(mongla, log=None):
    mongla.mission_reset()
    try:
        mongla.countdown(TETHER_S)
        mongla.arm()
        mongla.set_depth(DEPTH_M, timeout=DIVE_TIMEOUT, settle=SETTLE_S)
        mongla.pause(HOLD_START_S)
        mongla.move_forward(OUT_S, gain=GAIN)
        mongla.yaw_right(TURN_DEG, timeout=TURN_TIMEOUT, settle=SETTLE_S)
        mongla.yaw_right(TURN_DEG, timeout=TURN_TIMEOUT, settle=SETTLE_S)
        mongla.move_forward(BACK_S, gain=GAIN)
        if log:
            log(f'[ROUTE] back at the start: holding {HOLD_END_S:.0f} s for the kill switch')
        mongla.pause(HOLD_END_S)
    finally:
        # Always: any failure above still comes up and disarms. Nothing goes
        # after surface(), because any move would take the vehicle down again.
        try:
            mongla.surface()
        finally:
            mongla.disarm()
