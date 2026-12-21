#!/usr/bin/env python3
"""demo_find_person -- canonical vision-driven mission for desk/thruster testing.

Uses the pretrained yolov11n model (COCO 80-class, auto-downloads ~5 MB on first
run) to detect 'person'. No custom weights needed -- ideal for desk testing before
pool day. Exercises both vision verbs (align + move) and the fallback search.

To run:
    ros2 launch arati_vision vision.launch.py camera:=laptop model:=yolov11n classes:=person
    ros2 run arati_planner mission demo_find_person

Swap model:
    arati.models(person='yolov11s')   # ~10 MB, more accurate
    arati.models(person='yolov11m')   # ~40 MB, highest accuracy

The two verbs
-------------
arati.vision.align(target, *, lat=, yaw=, err=, duration=, gain=, fallback=)
    Hold the target at a signed pixel offset on each active axis (a number
    activates the axis; 0 = centre). Returns a truthy VisionResult when
    centred; never raises on a miss.

arati.vision.move(target, *, fwd=, mode=, maintain=, hold=, ..., fallback=)
    Drive forward until the bbox fills `fwd` % of the frame (mode =
    area/width/height). `maintain` holds a lateral pixel offset while
    driving. Never re-centres.

Live tuning (no rebuild):
  ros2 param set /arati_manager vision.kp_yaw 80.0
  ros2 param set /arati_manager vision.lost_grace_s 1.5

WARNING: this mission arms the vehicle.
"""

CAMERA       = 'laptop'
DIVE_DEPTH_M = -0.5

ALIGN_ERR_PX     = 50     # webcam is noisy — a loose tolerance settles reliably
ALIGN_GAIN       = 30
APPROACH_GAIN    = 35
PERSON_FWD_FILL  = 55     # drive in until the person fills 55% of frame height
ALIGN_DURATION_S = 12.0
MOVE_DURATION_S  = 15.0


def run(arati, log):
    arati.mission_reset()
    # Pretrained COCO weights — auto-downloads yolov11n.pt (~5 MB) on first run.
    arati.models(person='yolov11n')
    arati.camera = CAMERA

    arati.arm()
    arati.set_depth(DIVE_DEPTH_M, settle=1.0)

    target = arati.models.person.person   # ClassRef — sets model + class automatically

    # align: yaw-centre the person; sweep to find them if not in frame.
    arati.vision.align(
        target, camera=CAMERA, yaw=0,
        err=ALIGN_ERR_PX, gain=ALIGN_GAIN, duration=ALIGN_DURATION_S,
        fallback=sweep_yaw)

    # move: drive in to standoff distance by bbox height fill.
    arati.vision.move(
        target, camera=CAMERA, fwd=PERSON_FWD_FILL, mode='height',
        gain=APPROACH_GAIN, duration=MOVE_DURATION_S, fallback=creep_forward)

    # Deliberate de-target then re-acquire: tests the full search → lock cycle.
    arati.yaw_left(90.0)
    arati.vision.align(
        target, camera=CAMERA, yaw=0,
        err=ALIGN_ERR_PX, gain=ALIGN_GAIN, duration=ALIGN_DURATION_S,
        fallback=sweep_yaw)

    arati.stop()
    arati.set_depth(0.0)
    arati.disarm()


# ── Mission-authored fallback search patterns (pure control) ────────────────────
def creep_forward(arati):
    arati.move_forward(0.6, gain=30)


def sweep_yaw(arati, should_stop):
    """Rotate right in steps looking for the target; bail when it reappears."""
    for _ in range(6):
        arati.yaw_right(30.0)
        if should_stop():
            return
