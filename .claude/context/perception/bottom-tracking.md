# Bottom tracking: the downward camera as Arati's distance and path sensor

The owner's brief (2026-12-20): at the next water test the mono downward camera,
with height from the barometer, must measure leg distances (0.5, 1, 2 m) in all
four directions, and track long missions of straight legs, yaw turns and arcs,
with a velocity that is robust, fast, and used by both Kutum and the board.
The work is the bead epic `arati-4ch`; this page is its design and critique.

State: **BUILT, NEVER FLOWN.** No downward flow has run in water on this
hull: on 2026-12-09 the camera was covered, and on 2026-12-18 the localization
ran inertial-only and reached 934 m.

## 1. The chain as it is

```
mono camera (Sonix, 210 fps, auto exposure)
  -> flow_node: Shi-Tomasi corners, bucketed; pyramidal LK (31 px, 3 levels);
     forward-backward check; RANSAC similarity (solve_planar_motion);
     gyro de-rotation on the board's clock; refraction-corrected focal length
     (741 px in water); height = floor depth + depth (baro), where the floor is
     typed, surveyed or measured by the dive (section 7), or the tile grating
  -> /arati/vision/downward/velocity      (gated, quality, body FRD)
       -> localization InEKF: update_body_velocity_xy with omega x r
       -> manager: flow path (dead reckoning with the board heading)   [new]
  -> /arati/vision/downward/control_velocity  (short baseline, when the board asks)
       -> manager: omega x r removed [new] -> VISION_SPEED_ESTIMATE (FLOW_CAP)
       -> board velocity_estimator -> estimated_leg: move_distance, cross-track held
```

## 2. What the field does, and what we take from it

Research for this pass: 11 searches here and about 28 by a Haiku researcher
(report kept in the session scratchpad, findings below with their sources).

| approach | evidence | verdict here |
|---|---|---|
| Sparse KLT + RANSAC (ours) | UW-VO (arXiv 1806.05842): KLT beats descriptor tracking underwater; measured-bars 94: XFeat in our own solver is 4x worse at small steps and 13x the CPU | **keep as the primary** |
| Learned dense flow (NeuFlow v2, SEA-RAFT, RAFT-small) | NeuFlow v2: over 20 FPS at 512x384 on an embedded GPU module, by its authors (arXiv 2408.10161); none in the Hailo model zoo; the DFC rejects GridSample (Hailo forum) | **rejected for the water test**: no Hailo path, CPU too slow at our rate |
| Learned sparse (XFeat, LightGlue, SuperPoint) | XFeat measured worse than LK here (section 94); LightGlue 20 FPS on a desktop i7 | rejected; XFeat stays for place recognition (po7.15.4) |
| Dense direct homography over a plane (RaD-VIO, arXiv 1810.08704; ICIA on drones, Martinez et al.) | uses every pixel, so it does not need corners; outperforms feature methods on low texture by its authors' account | tried in its cheap form, phase correlation: on real floors it answered 1 to 77 % of windows where LK answered all (measured-bars §138), so it is not the primary. **Built since as the check on LK under moving light** (§154) |
| PX4 / ArduPilot flow fusion | a flow sensor fused as velocity with the sensor's position offset (`EKF2_OF_POS_X/Y/Z`), quality mostly a health bit | matches ours; the offset was the missing piece (section 3) |
| Caustics removal (Agrafiotis et al., arXiv 2212.10167; RecGS) | caustics carry a coherent flow field and their bright edges dominate corner detection | a real failure mode; their removal needs many frames or a survey, so ours reads the floor's fine texture from the whole picture instead (measured-bars §154) |

The 2026-12-20 survey (21 searches, 14 primary pages read, claims to verify, not
measurements here): [downward-velocity-survey-2026-12-20.md](../sota/downward-velocity-survey-2026-12-20.md).
It keeps gyro-compensated sparse flow as the primary estimator, adds a non-camera
fallback estimate as the second source, keeps learned dense flow (SEA-RAFT,
NeuFlow-V2) offline as a reference, and makes XFeat conditional on a Pi 5 latency
we have not measured.

## 3. Critique: what would have failed in water, and what this pass changed

1. **The lever arm and the baro offset were never set** (`frames.yaml` all null).
   From the hull CAD with the electronics (measured-bars 130): the lens hangs
   119 mm below the IMU and 10 mm ahead of it, and the Bar30 is at the lens's
   height. The surprise is the axis: yaw in place moves the lens only 0.5 cm/s,
   but pitch and roll swing it 3.6 cm/s at 0.3 rad/s, the rate of the heave
   buzz seen on 2026-12-18. **Filled**; a tape of the IMU chip closes 4ch.1.
2. **The board was sent the lens's velocity, not the hull's.** Localization
   removed omega x r; the FLOW_CAP uplink did not, and the board's estimator
   does not either, so every pitch oscillation and every arc was integrated
   as travel. **Fixed** (`srot_uplink.remove_lever_arm`): with an arm and no
   fresh rates it refuses rather than send a velocity it knows is wrong.
3. **One path, through the filter only.** The filter depends on many switches.
   **Added** the flow path: gated flow at the IMU, rotated by the board's
   heading, restarted on arm and disarm, gaps counted as blind and never
   bridged (`arati_control/flow_path.py`, `/arati/flow_path`, Batighor's
   Track instrument in the Flow view). It reads a leg's length and drift and a
   square's closure directly.
4. **Exposure is the camera's to choose and nobody reads it.** Auto exposure with dynamic frame
   rate, no cap: 7.4 px of blur at 0.5 m/s, 20 ms, 1 m. **Measured, and it is not a problem**
   (§146): 40 px of blur gave no wrong answer. So there is no cap and no refusal: in the SAUVC
   2027 pool, deeper and darker than our test pools, a long exposure is light the tracker needs.
5. **One estimator.** Corners vanish on plain tiles, in blur and turbidity;
   then LK refuses and the leg goes blind. **Measured** (§138): on four real
   clips it never did, even at 6 % contrast, and phase correlation answered less.
   What did fail was the median used when no motion fits the tracks: wrong in
   89 of 91 windows on a dim floor. **Fixed**: that is now no flow.
   Dim, noisy floors then gave no speed because the sun check took the noise for sunlight.
   **Fixed** (§145): real shaded clips darkened to 0.3 of the light answer in every run, was 15 %.
6. **Caustics** win the RANSAC vote with the light field's motion: a hull at rest read 0.4 m/s
   in the rehearsal, and no measured leg could be flown. **Fixed in rehearsal** (§154,
   `flow/whole_picture.py`): a second reading takes the shift from the whole picture, every
   detail size counted the same, because sunlight has no detail finer than the sun's own
   blurred disc and the floor has. It overrules the tracker when the two disagree, through
   turns too, and answers nothing rather than guess. Where it has no answer, the tracker is believed
   only when the earlier pictures, carried along by what it says, match the new one (§158,
   `flow/light_witness.py`). On real sunlit clips the gain is small
   and few windows have a truth. Open: outdoor footage with a still hull (4ch.6), and water.
   **Objects on the floor** are nearer, so they move faster in the picture, and the fit followed them
   when they held most of the points. **Fixed** (§143): when the view is two flat planes the
   farther one is measured, about 10 times fewer wrong windows on rendered props.
   `floor_under_objects:=false` turns it off. A prop that hides the floor completely still
   gives the prop's speed.
   **Big plain tiles** have few corners, and close to the floor there was no speed at all. **Fixed in simulation** (§160,
   `flow/joints.py`): all the joints in the picture are fitted at once. The same section takes out the extra shift a turn
   gives the picture's edges, which the gyro gains used to stand in for; they are -1.0 now, in air and in water.
7. **A floor that repeats** (mosaic, bricks) gave speeds a whole tile off. **Fixed in simulation** (§162, `flow/same_tile.py`):
   a sudden change of speed is checked on two pictures taken so close together that no tile can have passed. It needs the
   camera's own rate; at 30 pictures a second it is silent instead.
8. **A dark sheet laid on the floor** has nothing to track. In shade its creases give the speed (§163, `Joints(light=True)`).
   In sun nothing does, and the board carries the leg on its own model for up to 3 s.
9. **The height** multiplies all of it. In order of trust, whichever is tightest: the tiles' joints (§161, `flow/tile_pitch.py`,
   needs `tile_m`: tape the distance between the joints that run **unbroken**), a dive (§140, needs nothing typed), the course's
   surveyed floor at a known position (`start_at`), the typed pool depth. A tile height outside the pool's own depths is refused.

## 4. When the camera drops: dead reckoning on the board (4ch.9 to 4ch.17)

Owner decisions, 2026-12-20: dead reckoning lives **on the board** and Kutum reads
it, so there is one model; RPM drives it and the demand stands in when RPM is
missing; every number is **learnt from the camera**, with no physics prior; the
board runs a grey-box model and a residual network on Kutum is trained later, once
water runs with healthy flow exist (DeepVL, arXiv 2502.07726, is the starting
point, not the ceiling).

**Why a model and not the accelerometer.** In a gap the accelerometer integrates
its bias: 0.05 m/s^2 is 15 cm/s and 22 cm after 3 s, and it never stops growing
(the 934 m filter divergence of 2026-12-18 is this with no aid at all). A thrust
model's velocity is pulled by drag toward the speed the thrust holds, so its error
is bounded however long the gap.

**The board model** (srot-control-board#220, rev 21, `control/velocity_model.h`).
Per body axis `v' = a+ u+ + a- u- - d1 v - d2 v|v|` plus the yaw-rate term, with
`u` the axis input from each thruster's signed RPM through frame 4 (`rpm|rpm|`)
and, side by side, from the mixer demand. It is learnt by recursive least squares
over camera intervals and counts as known only when it has predicted the camera
before seeing it, with both thrust numbers positive (a reversed motor refuses).
Its velocity is blended with each camera sample by variance and carried by drag
between samples; its sigma adapts to its own innovations. An axis nothing pushes and no model has
learnt is carried as `coast` (rev 22): the velocity is held, because drag can only
slow the hull, with a sigma from that axis's measured disturbance and a drag doubt
capped at its speed. Without it, sway on forward legs (never pushed) was never
carried, and neither was any gap on the missions flown so far. It runs every tick and
streams `VM_V` (10 Hz, board time) and `VM_STAT`. A fused `move_distance` leg is
carried by it through a gap of up to 3 s.

**Kutum** reads `VM_V` (`SrotFC.board_velocity`), publishes
`/arati/board_velocity` stamped through the board clock map and
`/arati/board_velocity/status`, and the filter fuses it in a flow gap before its
own demand model (`localization_inputs._board_aid`, variance doubled because the
board re-anchored on the camera samples the filter already took). The host's
`CommandVelocityModel` stays only for boards below rev 21.

**Tracked through frames, not in one jump.** The control flow's anchor points are
tracked through every processed frame to the end of the 0.12 s baseline
(`ChainedTracks`). One jump of 33-55 px at 0.3-0.5 m/s gave coherent wrong matches
that every gate accepted, up to 95 % of pairs on a fine floor; chained, none, on a
rendered floor with exact velocity (`tools/studies/synthetic_floor.py`,
measured-bars §133). Not yet checked on real footage or timed on Kutum.

**A sliding window, so the board hears 30 Hz.** Once the tracks span the 0.12 s
baseline, every 30 Hz step sends the displacement over the last baseline,
rather than one sample per window and a fresh anchor (7.4 Hz). Each sample is
as quiet as before; consecutive ones overlap, so they are not independent
evidence (measured-bars §134).

**Through turns and arcs.** A window turning more than 0.03 rad used to be
refused, so the board coasted on its model through every turn and arc (a third of
a mission with a turn and an arc). It is now kept when the node's rotation fit
succeeded: the translation of the principal point with the turn removed, turned
back to the window's middle heading. `control_flow_turns:=false` restores the
refusal for an A/B on the water day (measured-bars §135, bead dygp).

**Does the board take the flow?** Sent is not accepted, and accepted is not
delivered. The board's receiver counts `VEL_OK` and `VEL_REJ` (accepted, refused),
`VEL_DLV` and `VEL_RPL` (given to control, replaced before control took it; srot
#230), and its `VEL_REC` record (srot #234, 1 Hz) splits the refusals by cause:
wrong source, not newer, future, expired (400 ms or older on arrival), invalid. Kutum
reads all of it (`SrotFC.board_velocity_verdict`, `board_velocity_record`):

- `/arati/velocity_uplink/status` ends `the board is accepting`, `... NOT DELIVERING
  to control`, or `REJECTING (N rejected since boot: expired 9, ...)`. The metric
  preflight refuses a mission unless it says `the board is accepting`.
- `/arati/board_velocity/status` carries the record as `receiver`; it is absent,
  never zero, on a board before #234.
- A `move_distance` that fails appends what the receiver saw to its result, so the
  mission log says why a leg did not close.

On the bench board (2026-12-21, srot main `e72436e`, props off): 150 fresh samples all
accepted and delivered; 75 stamped 0.6 s old all refused; 46 of 46 delivered while
three parameter downloads ran back to back; one of each refusal cause counted under
its own cause.

**Reading it.** `arati travel --phase mark`, then `arati travel`, gives metres forward and
right of the mark, the blind time, and both speeds (the camera's and the board model's). A
mission does the same with `arati.travel()` and `.since(earlier)`. Every move's result also
ends with what the camera measured while it ran, so a 1 m command that drove 0.8 m says so.
All of it is the flow path's number: right only as far as the floor height is right.

**Measured so far** (native truth test against a plant that is not the model:
thruster lag, inflow and cross-flow thrust loss, pack sag, a current; camera 10 Hz,
80 or 150 ms late): eight 3 s gaps worst 1.8 cm/s, mean NEES 1.04; a 10 s gap
1.2 cm/s and 3.6 cm; RPM lost mid-gap carried by the demand model within 1.5 cm/s;
half the thrust lost is noticed and relearnt, trusted while wrong for 18 s on average (measured-bars §144). Through the filter, a
30 s outage drifts at least five times less than the free inertial run
(`test_the_board_velocity_bounds_the_drift_of_a_flow_outage`). None of it has run
in water.

**Which way is starboard, checked end to end.** `tools/bench/control_bench/test_picture_to_thrusters.py`
draws a floor, drifts a hull over it four ways under both camera mounts, and runs what ships: the flow
node, the manager's uplink, MAVLink bytes, the board's hold and its allocator. The thrusters must push
back. It does not check the frame's own table (the firmware checks that against the CAD) or
`MOT_n_DIRECTION`, which was set in water by hand.

**Open, each a bead:** persist the learnt numbers across a power cycle; the SD
training log at loop rate (4ch.13); the Pico's closed-loop RPM mode (4ch.14); two
laser dots for an image-borne height (4ch.15); a board-triggered camera (4ch.16);
the residual network (4ch.12); the audit of board data no estimator reads yet
(4ch.17: ESC voltage and current, mixer saturation, depth rate).

## 5. The water test, written before the run (4ch.7)

The run is the `bottom_track` mission; the scorer is
`tools/pool/bottom_track_score.py`, and its bars are measured-bars section 131.

**Rehearse it first, dry.** `tools/bench/rehearse_run.sh` flies the same mission over a drawn floor:
the real manager, flow node, mission runner, recorder and scorer, against a stand-in board that
steers only on the camera speed it is sent. `--drift 0.05 0.0` adds a current. It writes where the
hull truly went as if a diver had taped it, so the last lines are the pool day's own verdict. A wrong
sign, unit, frame or lost message anywhere from the picture to the board fails it. It says nothing
about the tuning: its hull is a first-order lag (measured-bars section 147).

- move_distance 0.5, 1, 2 m on surge + and -, sway + and -; truth from taped
  marks or the lane stripes.
- A square of 1 m legs with four 90 degree turns; a 2 m measured curve through 90 degrees
  (`move_distance` with `turn_deg`); two arcs on a clock (move_arc).
- **Bar:** each leg REACHED within 5 % of truth; the square closes within 10 %
  of its perimeter on the flow path and on `/arati/odom`; refused time under
  10 % of each leg.
- **Falsified by** a leg whose flow-path length and taped length differ by more
  than 5 % with the lever arm, the height source and the exposure all logged.

## 6. Holding a point: POS_HOLD and the flow-held pause (rev 23)

What a DVL gives a vehicle besides distance is position hold. Rev 23
(srot-control-board#222) gives it from the camera:

- **`POS_HOLD`** (custom_mode 16, the number ground stations show as position hold) is DEPTH_HOLD plus the
  point over the floor (`control/pos_hold.h`). Sticks, or a vision verb's demand,
  drive the hull; centred, it brakes and holds where it stopped. A yaw stick turns
  the hull about the point, which is held through the turn (the leg's frame is
  fixed to the earth). A demand between 1 % and the 5 % stick deadband moves the
  point at up to 5 cm/s, flown by the hold's own loop, so a vision verb's last
  centimetres are closed against the current. The integrals that cancel a current
  are an earth-frame pair kept for 60 s across nudges, heading changes, flow gaps,
  re-entries and pauses, and a reached `move_distance` hands over its own; the
  usual autopilot design re-initialises them. A camera gap is carried by the
  velocity model up to 3 s; past that the sticks are the pilot's, as in
  DEPTH_HOLD, until flow returns. A leg that ends with flow still fresh (a long
  hold's distance budget, an attitude reset) is re-taken at once. DO_SET_MODE is
  denied without fresh flow.
- **Runs of verbs hold between them.** A move admitted from POS_HOLD hands back to
  POS_HOLD, so a mission that enters it once after the dive (as `bottom_track` does)
  never drifts between legs. `move_distance` is admitted from it.
- **`pause` holds its point on flow** in any mode, with the same hold. It holds
  the point the path arrived at, not where braking ends (srot #225: 0.1 cm against
  0.8 cm entered at 5 cm/s); the pilot's release in POS_HOLD still brakes. Its
  result says whether one point lasted the whole pause (`xy held` / `xy NOT
  held`), and `require_xy=true` fails it otherwise, because the board's timed
  hold can lose the point, keep depth and heading and still end on time.
- **Which point is held is on the wire** (srot #225). Every origin increments an
  anchor ID, a re-take after a loss is counted, and the leg names why it ended
  (pose, heading, camera gap, uncertainty, controller). The board sends `PH_REC`,
  the whole report in one message (srot #227), at 10 Hz while a flow hold runs and once when
  it stops (`PH_V` and `PH_STAT`, its older halves, still go out); the manager publishes them as JSON on
  `/arati/pos_hold`. A re-taken point is a new origin: anything that steers on
  the old one must start again.
- **A dive holds its point too, and a turn can** (`MOVE_HOLD_XY`, srot #254). Both asked for no
  translation, so a current carried the hull for as long as they ran: 22 cm in a 0.4 m dive and 13 cm
  in a 90 degree turn at 5 cm/s, now 0.3 and 0.6 cm on the firmware's host plant. 1, the default,
  holds dives. Set 2 to hold turns once the camera's offset is taped into `frames.yaml`
  (`imu_to.downward_cam`): an offset nobody removed reads a turn as travel, and moves the hull 1.65
  times itself.
- **A turn measures that offset** (`camera_arm.py`, measured-bars 148). Every `yaw_left`, `yaw_right` and
  `turn` ends with `camera offset: ...` beside the one in use, and the turns since the manager started add
  up. It says `not measured yet` until it is good to 1 cm: one full circle in one go does
  it at 2 cm/s of camera noise. Turn both ways, `arati yaw_right --target 360` and `arati yaw_left --target 360`:
  what a sudden start and stop pull one way, the other pulls back. Then write it as
  `imu_to.downward_cam` in `frames.yaml`, keeping the height. The floor's height must be right first, and a turn
  the board holds on the camera (`MOVE_HOLD_XY` 2) is left out, because it would only repeat the number in use.
- **Stick verbs keep it.** `vision_align`, `vision_move`, `drive` and `go_to` stay in
  POS_HOLD instead of switching to DEPTH_HOLD, so an alignment ends held still for a
  shot.

Simulated (`test_pos_hold.cpp`, 0.1 m/s^2 current, camera 50 Hz and 20 ms late),
srot #222 then #223: 0.5 cm over 20 s; spring back after a push 1.4 then 0.9 cm;
drift through a 90 degree yaw 3.4 cm then under 1 mm; re-entry 1.9 cm then under
1 mm; a 400 s hold 0.5 cm with no dropout; a 0.03 demand for 5 s moves the point
0.150 m. Built, never flown.

**These numbers are for a camera that is fast and quiet.** With the owner's wet
timing (an observation every 120 ms at 80 ms age, hull at rest, 120 s, only the
reported velocity sd varied) the 5 cm displacement budget is spent and the point
re-taken: sd 0.005 m/s never; 0.010 first at 80.8 s, once; 0.020 at 24.2 s, 4
times; 0.030 at 11.1 s, 10 times; 0.050 at 4.1 s, 29 times. That is a
sensitivity test, not a forecast of water. The uncertainty guard stays. Holding
one point for longer needs a second reference that bounds accumulated drift: a
verified bottom keyframe or a landmark, with a repeated tile pattern rejected
as ambiguous (bead 4ch.24). The wet sd and timing are measured on the day
(4ch.22, 4ch.23).

## 7. The floor, measured on the way down

Every speed and distance is multiplied by the height above the floor, and the floor's depth was
a number somebody typed. A dive measures it: the floor grows in the picture as 1/height while
the barometer counts the metres, and only one floor depth fits both (`flow/dive_floor.py`, fed
by `flow/flow_dive.py`; the numbers are measured-bars section 140).

- It runs by itself whenever the depth is changing (over 0.04 m/s). `dive_floor: false` under
  `nodes: arati_flow_velocity:` turns it off.
- It is used only when it is surer than what was typed: `/arati/flow/height_source` then says
  `dive`, and the log says the depth, the sigma and how large the dive was. A pool depth typed
  with no range counts as exact and stays in use.
- When the two disagree by more than 3 sigma the log says `FLOOR DEPTH DISAGREES`, once.
- **The dive has to be large enough.** The sigma is about 3 cm over the size of the dive, so
  0.3 m is the least that is accepted (10 % of the height) and 0.6 m gives 5 %. Go down once,
  as deep as the pool allows, before the first measured leg.
- The sigma widens by 2 % of the ground covered since, the slope a pool floor can have.

**Built, never flown.** The barometer's slow error between the two ends of a dive is what limits
it, and ours has not been measured against a tape.
