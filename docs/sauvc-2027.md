---
layout: default
title: Mongla has submitted for SAUVC 2027
description: "The pre-qualification video, the night it was flown, and what the water taught a control stack that had only ever been right on the bench."
---

# Mongla has submitted for SAUVC 2027

**Team Compasless has submitted Mongla's pre-qualification video to the Singapore AUV
Challenge 2027. It is official, and we are waiting for the judges.**

[Watch it on the site](index.html#sauvc-video) · [the file exactly as submitted, 1080p60](https://github.com/fh1m/mongla_ws/releases/tag/sauvc-2027-prequal)
· [the night, minute by minute](https://github.com/fh1m/mongla_ws/blob/main/.claude/context/platform/srot-integration.md)

The rulebook asks for 40 to 45 seconds showing at least 20 s of untethered swimming: dive,
swim straight, turn 180 degrees clockwise, swim back, and a person operating the kill switch
underwater with every thruster stopping. The video is 44 s, with 31.9 s untethered and the
kill switch turned by a diver. Nobody steers it. A mission file on the Pi sends the commands,
the SROT board flies them at 500 Hz, and the diver ends it.

## The control stack is matured and tested in water

On 2026-12-18 the Mongla and SROT control stack ran end to end in water, untethered: the mission
runner and the manager on Kutum (the Raspberry Pi 5), MAVLink over one USB-C cable, Hengla's
depth, attitude and heading loops on the board, the frame 4 mixer, the Bluejay ESCs and seven
thrusters. Every move the board runs has now flown in water on this hull: forward, back, left,
right, the relative and absolute turns, the arc, the held depth and the open-loop `drive` leg.
Every firmware fix below is now merged into firmware main, and its defaults are the values that
flew.

| what | measured that night |
|---|---|
| untethered runs of the video route | 5 of 5 completed |
| dive arrival | within 1.5 cm, every dive |
| depth in a 0.3 m hold | 1.1 cm standard deviation |
| roll, pitch in that hold | ±0.9, ±0.7 degrees |
| each 90 degree turn | 88.4 to 90.0 degrees |
| absolute turns to 90 and 270 | 90.3 and 270.0 degrees |
| kill switch to disarm | 0.5 s |

**What has not run in water yet**, and we say so: vision, the velocity estimate from the downward
camera, the position filter, moves by distance and the style roll. The video steers on depth,
heading and a clock.

## What the water taught us

The bench had passed everything. The pool disagreed with seven things in one evening, and each
one was fixed in the pool or the same night. In the order we met them:

**1. Radio does not swim.** The kill state comes from the power board over ESP-NOW, a 2.4 GHz
radio. Water absorbs 2.4 GHz well, which is why your microwave works, and the link died about
15 cm down. The board read the switch as unknown and inhibited its outputs: a perfectly healthy
vehicle that refused to push. The fix is a second witness: the ESCs only report telemetry
while they have power, so while the vehicle is armed after a fresh CLEAR, live ESC telemetry
stands in for the switch (`KILL_ESC_WIT`, srot #214). Cut the power and the ESCs go silent, so
the kill still wins. It cut power at once in the video and the board disarmed 0.5 s later.

**2. A dive that never arrived.** The arrival rule asked for the hull to be within 5 cm of the
target and still. "Still" was measured on the differentiated pressure, and a derivative of a
noisy barometer is never still. So every dive timed out instead of completing. It now uses the
vertical rate fused from the barometer and the accelerometer (srot #217). Every dive that
night arrived.

**3. The wobble was not where it looked.** Roll and pitch shook in bursts, like a seizure:
it ran for a while, stopped and came back. The obvious suspects were the attitude gains, and
raising them did not help. The control trace showed the real cause. The depth loop's velocity
gain made the heave output buzz at 1.7 Hz, 59 % of its power between 1 and 3 Hz. Heave is
pushed by four thrusters that sit away from the centre, and their commands followed that buzz
with correlation 0.75 to 0.97. That is a roll and pitch torque, so the depth loop was shaking
the attitude. Halving `DEPTH_VEL_P` and slewing the output (`DEPTH_SLEW` 0.3) took that band
from 59 % to 6 %. Only then did higher attitude gains help (roll 0.13, pitch 0.12). Lesson:
when one axis misbehaves, look at what else pushes on it.

**4. Thrusters flicking through zero.** Near the hold, small opposite demands made thrusters
reverse three or four times a second. That is noise, heat and a torque kick each time. A
reversal gate now holds a thruster at zero until the opposite demand is worth it
(`MOT_REV_HYST` 0.04, srot #216). Reversals in a hold went from 3 to 4 a second to none.

**5. The pusher rolls the hull.** The axial pusher at the stern spins one way, so the hull
rolls the other: every 7 s leg leaned 2 to 4 degrees. A roll integrator three times stronger
(0.015 to 0.05) holds the legs at 0.7 to 1.5 degrees.

**6. Holding still is not a move.** An early version of the hold sent a 10 s pause again and
again. Each one re-entered the board's automatic mode and kicked the depth. Now the hold sends
nothing at all. The finished move hands the board to `DEPTH_HOLD` with its target and integrator,
and the board holds depth continuously at 500 Hz.

**7. A heavy hull does not float up.** `surface()` counted the hull as surfaced 20 cm below the
water line, so the mission disarmed underwater. Mongla is a little heavier than water, so it
sank instead of floating up. The float line is now measured, not assumed: 6 cm
(`SURFACED_M`, mongla_ws #788).

And two that are not bugs, only honest numbers:

- **The barometer drifts.** By evening the floating hull read +0.16 m, so the depths in the
  video are the board's readings and the real depth was nearer 0.35 m. The missions now zero
  the barometer at the float line before every run.
- **Heading is not position.** Each leg held its heading within 0.8 degrees and still crabbed
  sideways, because nothing measures sideways drift yet. Dead reckoning on the IMU alone
  wandered to 934 m. Both wait for the downward camera's flow, which is the next thing to put
  in water.

We also tried two changes and took them back the same night, because the numbers said no:
attitude trim learning (`TRIM_EN`) steadied roll but loosened depth to 1.4 cm, and removing
the yaw feed-forward left turns 0.6 to 1.5 degrees short.

The least reliable component of the night was not on the vehicle. Take 2 swam as cleanly as
the others, but the camera did not record it.

## How we got here

Mongla's software began as **Duburi** at BRAC University. It placed 8th of 58 at RoboSub
2025 and again at RoboSub 2026 on a Pixhawk vehicle, which is kept whole at the tag
`last-with-pixhawk-and-sim`. Then we built our own vehicle: the SROT board and its firmware
Hengla, the Mongla hull with seven thrusters, and Kutum, the Pi 5 with a Hailo-8. It first got
wet on 2026-12-14 and ran its own missions the next day. Three nights later it flew the video.
A water status belongs to the platform that earned it, so everything above was earned in
December by this one.

Every number on this page comes from the board's own 20 Hz control trace or a mission log;
the measurements and their methods are in
[measured-bars.md](https://github.com/fh1m/mongla_ws/blob/main/.claude/context/measured-bars.md)
(section 129). Underwater robotics is hard, and it is fun.
