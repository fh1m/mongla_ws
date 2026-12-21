#!/usr/bin/env python3
"""demo_pursue -- torpedo-style approach using align() then move().

Demonstrates the competition close-and-fire pattern with the two verbs:
  1. align -- yaw-centre the target (sweep fallback finds it).
  2. move  -- drive forward-only until the target fills APPROACH_FILL % of
              the frame, then back off.

Bench/sim test:
  ros2 run arati_planner mission demo_pursue
  Watch the [VIS] log: bbox fill should grow toward APPROACH_FILL.

Tune: lower APPROACH_FILL (e.g. 55) for a safer standoff;
      lower APPROACH_GAIN for a slower approach.

WARNING: pursues until bbox fills APPROACH_FILL OR the time budget expires.
         On real hardware the vehicle will keep moving forward.
         Have a kill switch ready.
"""

CAMERA       = 'laptop'
TARGET_CLASS = 'person'
DIVE_DEPTH_M = -0.5

ALIGN_ERR_PX     = 50
ALIGN_GAIN       = 30
APPROACH_GAIN    = 35
APPROACH_FILL    = 80     # bbox height % to stop at (80% = contact range)
ALIGN_DURATION_S = 12.0
APPROACH_S       = 20.0


def run(arati, log):
    arati.mission_reset()
    arati.camera = CAMERA
    arati.target = TARGET_CLASS

    arati.arm()
    arati.set_depth(DIVE_DEPTH_M, settle=1.0)

    arati.vision.align(
        TARGET_CLASS, camera=CAMERA, yaw=0,
        err=ALIGN_ERR_PX, gain=ALIGN_GAIN, duration=ALIGN_DURATION_S,
        fallback=sweep_yaw)

    # move: forward-only, exits when APPROACH_FILL reached. Never re-centres.
    arati.vision.move(
        TARGET_CLASS, camera=CAMERA, fwd=APPROACH_FILL, mode='height',
        gain=APPROACH_GAIN, duration=APPROACH_S, fallback=creep_forward)

    arati.move_back(2.0, gain=50.0)
    arati.stop()
    arati.set_depth(0.0)
    arati.disarm()


# ── Mission-authored fallback search patterns (pure control) ────────────────────
def creep_forward(arati):
    arati.move_forward(0.6, gain=30)


def sweep_yaw(arati, should_stop):
    for _ in range(6):
        arati.yaw_right(30.0)
        if should_stop():
            return
