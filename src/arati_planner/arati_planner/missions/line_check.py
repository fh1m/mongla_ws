"""line_check -- how true a line is swum: a loop back to the start by points, then a way drawn on the pool map.

    0.8 m down -> hold 3 s -> a loop of 9.6 m that ends where it began -> a way of the map, when one is drawn -> surface -> disarm

What it is for: the hull ends the loop where it began, so a tape on the pool's edge and a weight on the floor under the start say how
far off it is, with no camera to be believed. Bumblebee accept their vehicle this way (RoboSub 2026 report, App H). The bar is 5 cm for
each 8 m, and the camera's metre does not show in it: a loop swum 2 % too large still closes. Swim it once with the bow along the line
and once with it held (BOW), then a straight line along a taped 5 m for the metre itself.

To change it, copy it to the deck: ros2 run arati_planner mission --new my_line --from line_check

BUILT, NEVER FLOWN in water. Needs firmware 32 and the bottom camera.
"""

# Edit these. Metres ahead and to the right of the start; depth is negative down.
TETHER_S     = 15
MAX_DEPTH_M  = 1.6
DEPTH_M      = -0.8
DIVE_TIMEOUT = 30.0
HOLD_S       = 3.0
LOOP         = [(2.0, 0.0), (3.0, 1.0), (2.0, 2.0), (0.0, 2.0), (-1.0, 1.0), (0.0, 0.0)]
SPEED        = 0.3
BOW          = 'along'
WAY          = 'drawn'      # a way of the pool map; '' for none


def run(arati, log=None):
    log = log or print
    arati.mission_reset()
    try:
        arati.countdown(TETHER_S)
        arati.arm()
        arati.set_depth(DEPTH_M, timeout=DIVE_TIMEOUT)
        arati.set_mode('POS_HOLD')
        arati.pause(HOLD_S)
        began = arati.travel()
        swum = arati.follow(LOOP, speed=SPEED, seconds=90, bow=BOW)
        arati.pause(HOLD_S)
        now = arati.travel()
        if began and now:
            off = now.since(began)
            log(f"[LINE ] the loop {'was swum' if swum else 'was not finished'}; by its own count it ends {off.distance_m:.2f} m from where it began: measure it")
        if WAY and not arati.follow(WAY, speed=SPEED, seconds=120):
            log(f'[LINE ] {WAY!r} was not swum: nothing drawn, or see above')
        arati.pause(HOLD_S)
    finally:
        try:
            arati.surface()
        finally:
            arati.disarm()
