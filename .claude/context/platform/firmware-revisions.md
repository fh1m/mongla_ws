# Firmware revisions — what each Hengla behaviour revision changed for this host

The board reports `SROT_FW_BEHAVIOUR_REV` and bumps it whenever it changes
behaviour this host has written a workaround for. The host reads it at connect
and inside `arm()` (`SrotFC.check_behaviour_rev()`), and refuses a board below
`FW_BEHAVIOUR_REV_REQUIRED` in `src/arati_control/arati_control/fc/srot_protocol.py`,
which is where the current values live. This page is the history behind them,
moved out of that file so the code says what is true now and this says how it
got there.

**Why the host checks a number and not the firmware's code.** `test_stop_still_does_not_apply_reverse_thrust`
detected the MOVE_STOP fix by grepping their `Type::STOP` case for `abort()`.
They fixed it a different way -- restoring the outgoing leg's axis and speed,
which `start()` had zeroed before the switch -- so our tripwire stayed GREEN
while the behaviour changed underneath it. Had we trusted it we would have kept
the host brake and kicked the hull twice.

## The revisions

```text
  1  MOVE_STOP coasts. A move can be stranded on IN_PROGRESS for ever when a
     failsafe or mode change displaces AUTO. No SET_MESSAGE_INTERVAL. ESC_STATUS
     only (undecodable). DIVE target not clamped. TURN/DIVE progress constant.
  2  fw 2026-08-01 (AUDIT.md R35-R44): MOVE_STOP brakes -- HOST BRAKE REMOVED.
     Every move reaches exactly one terminal ACK, sent once. 511/510 implemented.
     ESC_TELEMETRY_1_TO_4 / _5_TO_8 emitted. DIVE clamped >= 0. Real TURN/DIVE
     progress. SURFACE zeroes pilot translation/yaw; MANUAL_CONTROL ages out.
  3  fw 2026-08-02 (AUDIT.md R46-R50): the Bar30's calibration PROM is validated (CRC-4)
     and no longer read in a race, so DEPTH and TEMPERATURE can now be ABSENT rather than
     silently wrong. WTEMP and SCALED_PRESSURE2 are SUPPRESSED when the baro is unhealthy
     or stale; SCALED_IMU2.temperature sends 0 (MAVLink's "not provided"); a board whose
     PROM fails CRC REFUSES DEPTH_HOLD/AUTO/PATTERN. SYS_STATUS gains the extended health
     bitfield with LEAK on MAV_SYS_STATUS_SENSOR_LEAK. FS_GCS_SYSID/COMPID (255/191) scope
     the GCS failsafe to a named companion. ESPNOW_EN is tri-state, so Battery 2 populates.
  4  fw 2026-08-02 (AUDIT.md R51-R54): YAW IS NOW ABSOLUTE. MAG_YAW_REF defaults on and
     is migrated on for boards storing the old 0, so ATTITUDE.yaw / VFR_HUD.heading are a
     magnetic compass heading instead of relative to wherever the BNO booted. A heading
     compared across a vehicle RESET will differ from rev <= 3 -- that is the fix, not a
     regression, and absolute MOVE_TURN (p4=1) finally turns to the heading it is given.
     The BNO's own calibration is persisted to sensor flash (mag accuracy survives a power
     cycle), and the mag report stops once the one-shot reference locks.
  5  fw 2026-08-03: BARO JITTER GATE -- the barometer is judged on the VARIANCE of the
     stream, not only per-sample plausibility. This is the fix for the bench finding we
     reported: a failing Bar30 produced 317-874 mbar sample-to-sample while EVERY reading
     sat inside the wide plausibility band, so depth stayed "healthy" and its phantom value
     saturated the depth PID into full vertical thrust on arming. Peak-to-peak > 15 mbar
     over an 8-sample window now marks the baro unhealthy (suppressing WTEMP /
     SCALED_PRESSURE2 and refusing DEPTH_HOLD/AUTO), and the measure itself is published
     as NAMED_VALUE_FLOAT "BARO_P2P" -- ungated, deliberately, so it can explain WHY depth
     withdrew. Observed live at 5.90 mbar, matching our own independently-computed spread.
  6  fw 2026-08-06: MOTOR_DETECT converges, and can no longer wipe a good calibration.
     Its pulse is driven THROUGH the direction flag, so it measures an AGREEMENT rather
     than an absolute direction; storing that as the new absolute cal made the routine
     converge only when CAL_MDIRn was already +1, so an inverted thruster stayed inverted
     through any number of runs. It now composes. Separately, an inconclusive detect used
     to default to +1 and store it, so a run in air silently reset all eight thrusters and
     reported SUCCESS; it now leaves the value alone and finishes FAIL (which also keeps
     it out of flash). Nothing for this host to adapt to -- arati_ws never runs
     MOTOR_DETECT -- but it changes what an operator should expect from Bondor.
  7  fw 2026-08-07 (PR #5): PREFLIGHT_STORAGE reports SUCCESS, not only failure. The
     command has always been ACKed ACCEPTED the instant it parses, but the NVS write is
     deferred to the Core-0 update() -- so the ACK has never meant "written", only
     "request received", and the only signal was a CRITICAL statustext on FAILURE with
     silence on success. Silence is indistinguishable from a dropped request or a wedged
     board. Rev 7 emits STATUSTEXT "Params saved to flash" (MAV_SEVERITY_INFO) on the
     success path: if you ever automate a save, wait for the statustext, NOT the ACK.

     The rev number under-counts this release. Five other commits shipped inside rev 7
     without a bump of their own, and two change behaviour we care about:
       * 83ef62e FRAME_REVERSE -- a new param that negates all six axis demands after the
         controllers and before the mixer. DEFAULT 0, so a stock board is unchanged and
         the gate is honest; but it is SET TO 1 on our hull, where it inverts the meaning
         of every MANUAL_CONTROL axis and every SROT_MOVE primitive relative to rev <= 6.
       * 502eb23 MOT_1/MOT_8_DIRECTION now DEFAULT to -1 (as-flown), the rest +1. Our
         documented restore was a uniform [-1] x 8, which is no longer the intended
         configuration and interacts with FRAME_REVERSE. See srot-integration.md.
     The other three are not ours: 4aaa755 adds a COMP_SEEN NAMED_VALUE_FLOAT (a Bondor
     signal -- inert here, our reader table is per-name), b447fe5 unswaps the PM1
     volt/curr pins (a battery reading we only display), 2213c9a is their AGENTS.md.
     Neither of the two that ARE ours is a host-code change -- the wire is identical, and the drift suite is green
     against d6f1da5 -- but do not read "rev 7" as "one small additive change".
  rev 10 (2026-08-07) YAW SENSE IS CORRECTED, AND THIS ONE IS NOT ADDITIVE.
     BNO_SWAP_ROLL_PITCH was an improper transform (swap x/y, keep z -- determinant -1),
     leaving the frame left-handed and SILENTLY INVERTING YAW while roll and pitch read
     correctly. Measured in water 2026-08-07: turning right made yaw DECREASE. MANUAL was
     fine (open loop); STABILIZE and DEPTH_HOLD span the hull.
     *** any heading recorded against rev <= 9 has the opposite sense ***, absolute
     MOVE_TURN targets included. Every heading constant, pool-day note and recorded
     competition_config heading taken before this is negated. The mag alignment must be
     re-run after flashing. This is why the constant below is not merely "bumped".
     Also: MOTOR_DETECT now decides on the gyro projection onto the expected angular
     direction (the old "dominant axis" was degenerate for M5-M8 and gave a wrong vertical
     result) and ends DISARMED in MANUAL rather than armed in STABILIZE.
  rev 11 autotune limit-cycle validity is median + consensus, not min-vs-max.
  rev 12 autotune holds depth through the rate/angle phases.
  rev 13 SROT_MOVE REQUIRES ARMED. The movement state machine never consulted the arm
     state, so a move sent while disarmed ran its whole profile with the thrusters silent
     and finished ACCEPTED at 100 %. Measured: a 3 m FORWARD "completed" in 3.5 s having
     moved nothing -- and the doc names US as the consumer that would advance an entire
     mission on a dead hull. It is now TEMPORARILY_REJECTED + "SROT_MOVE refused: arm
     first". See ACK_TEMPORARILY_REJECTED below: our retry-on-that-code path must not
     spin forever on a disarmed board.
     Also adds per-axis ATC_RAT_*_FLTD and the previously absent ATC_RAT_*_FLTT.
  rev 14 the depth refusal names WHY instead of one identical "No depth sensor" for three
     faults, publishes BARO_HEALTH, and makes the jitter threshold the BARO_JIT_MAX param.
```

Related: [`srot-integration.md`](srot-integration.md) ·
[`cross-repo-contract.md`](cross-repo-contract.md) ·
[`upstream/`](../upstream/README.md)

## Local audit repair: revision 15

The paired host and firmware patch require behavior revision15 at arm. This is
not a parameter-default reset; defaults schema stays4. Revision15 carries truthful
DIVE completion/timeout/interruption, correlated MOTOR_DETECT run/valid-mask results,
output disable/cold-stop and encoder-fault corrections. Older firmware is readable
for diagnosis but does not satisfy the arm gate without the existing explicit
override. No live target build, flash or water qualification has been performed.

## Revision 16 (firmware 37a2da1, 2026-12-08)

Signed ARC selector, full signed relative TURN, AUTOTUNE rollback on abort, flash saves
deferred to disarm, a retry for a camera sample that met a busy control lock, and arming
refused on a fresh Hall power cut. Paired with `move_arc` here, which is denied below 16
(`ARC_MIN_BEHAVIOUR_REV`). The required floor stays 15: a rev-15 board takes a relative
turn past 180 degrees the short way, to the same heading, and nothing else this host sends
changes meaning. Not flashed on our board at the time of writing.

## Revisions 17 to 20 (firmware 4ec820c, 2026-12-09 and 10)

Pushed to the firmware's `main` without pull requests; the drift test found them
(srot-control-board#153 asks for PRs on companion-facing changes).

- **17**: the PID integral is stored in output units and a zero IMAX is honoured. The
  firmware's own note: existing tuning needs requalifying in water. The depth hold is
  the first check of the next water session.
- **18**: the propulsion pack is identified in `SYS_STATUS` and the battery functions;
  both Bar30 profiles advance conversions across sensor ticks.
- **19**: the Pico path is qualified at arm, and a Pico fault recovers through an
  acknowledged SURFACE demand and neutral output (paired Pico protocol 2). Companion
  loss applies to AUTO and companion-owned sticks; Bondor's manual control is independent.
- **20**: `FRAME_CLASS 4` (`arati`, named torpedo7 before srot #172): the owner's output numbering, the axial unit a
  pusher at the stern, the bow at the other end; and active-output masks (paired Pico
  protocol 3), so a motor test on an inactive output (M8) is denied.

## Revision 21 (srot-control-board `model-aided-velocity`, 2026-12-20)

- **21**: a velocity model on the board (`control/velocity_model.h`,
  `control/dead_reckoning.h`). Per body axis, thrust from each thruster's measured RPM
  through the frame (and, beside it, the mixer demand) against linear and quadratic
  drag, learnt from the downward camera alone and known only when it predicts the
  camera before seeing it. It is streamed as `VM_V` (DEBUG_VECT, 10 Hz: body vx, vy,
  the larger sigma, board time) and `VM_STAT` (which source carries each axis, what is
  known, a reversed input). A fused `move_distance` leg is carried by it through a
  camera gap of up to 3 s, where it used to end `VELOCITY_LOST` 400 ms after the last
  capture.

The host reads `VM_V` (`SrotFC.board_velocity`), publishes `/arati/board_velocity`,
and the filter fuses it in a flow gap before its own demand model. A board below 21
sends no `VM_V`; the host then reads silence and keeps its demand model, so the floor
stays 20.

## Revision 22 (srot-control-board#221, 2026-12-20)

- **22**: an axis nothing pushes, with no learnt thrust model, is carried as `coast`
  (source 4): drag can only slow the hull, so the board holds the velocity, and its
  sigma grows by the disturbance level that axis measured while the camera saw it,
  plus a drag doubt capped at its speed. On forward legs and turns, the shape of every
  mission so far, sway is never pushed, so rev 21 carried no camera gap there.
  `VM_STAT` packs `source_x + 8 * source_y + 64 * flags` (rev 21: 4 and 16).

The host decodes rev 22's packing (`BOARD_VELOCITY_SOURCE_BASE`). A rev 21 board's
`VM_STAT` would decode wrongly, so flash 22, which nothing earlier than 2026-12-20
carried; the floor stays 20, and a board below 21 sends no `VM_V`.

## Revision 23 (srot-control-board#222, 2026-12-20)

- **23**: `POS_HOLD`, custom_mode 16 (the number ground stations show as position hold): DEPTH_HOLD plus the
  point over the floor, held on the downward camera (`control/pos_hold.h`). Sticks
  drive the hull; released, it brakes and holds where it stopped; the integrals that
  cancel a current survive stick nudges, heading changes and flow gaps. DO_SET_MODE is
  DENIED without fresh flow. A camera gap is carried by the velocity model up to 3 s,
  then the sticks are the pilot's until flow returns. A measured-distance move is
  admitted from POS_HOLD, and a move admitted there hands back to POS_HOLD.
- **23**: the `HOLD` move (`pause`) holds its point on flow; it held depth and heading
  only, and drifted.

The host names the mode, refuses `set_mode POS_HOLD` before sending on a board below
23 (`POS_HOLD_MIN_BEHAVIOUR_REV`), keeps a vision, `drive` or `go_to` verb in POS_HOLD
instead of switching to DEPTH_HOLD, and `bottom_track` enters it after the dive. The
floor stays 20: a board below 23 denies the mode and its `pause` drifts, as before.

**The floor is 20 here.** This host models frame 4 and its mask, which exist from 20;
gains tuned before 17 do not carry; 18 names the battery roles. The vehicle flies frame
4 (owner, 2026-12-10), and `hull_geometry.yaml` `frame` records its bow (-z). The ICM-42605
diagnostics (`ICM_*`, the `esp32-icm-bench` build only) are not a control input yet.
`connect` shows them, the Pico identity and the ESC masks in its `thrusters` and
`icm-42605` groups; `bringup_check` fails a Pico on any protocol but 3, as the board does.

## Revision 24 (srot-control-board#246, 2026-12-23)

- **24**: the live pilot gain scales a human pilot's `MANUAL_CONTROL` only. Frames from 255/191 are
  taken as sent; every other sender is scaled as before.

This host asks `companion_gain()` and not `GAIN`: 1.0 from rev 24, the live gain below it. It
stops writing `JS_GAIN_DEFAULT` from rev 24, because that write doubled the pilot's sticks at the
next power-up. A board it has already written to keeps the stored 1.0. The floor stays 20.
Checked in host tests on both sides; not run on a board.

## Revision 25 (srot-control-board#248, 2026-12-23)

- **25**: every vector of `SCALED_IMU2` is in the hull's axes (X forward, Y starboard, Z down).
  Before, gravity and the magnetic field were in the BNO's own axes, and the linear acceleration
  added to gravity was already turned.
- **25**: the magnetic yaw reference is taken in the hull's axes. Before, an alignment was right only
  at the heading where it was taken, and wrong elsewhere by twice the turn. Align again after flashing.

This host works out which of the two a board does from the gravity it sees at rest
(`_accel_in_vehicle_frame`), so nothing has to be set. For a board below 25 it takes gravity from
the attitude and leaves the motion unturned (BUGS B-172, measured-bars 141). The floor stays 20.
Checked in host tests on both sides; not run on a board.

## Revision 26 (srot-control-board#256, 2026-12-23)

- **26**: `SROT_MOVE` DIST on surge takes the degrees turned over the leg in p7: a measured curve, held on
  the camera. Before, p7 was ignored and the leg was straight.
- **26**: the timed legs (FWD, BACK, LEFT, RIGHT, ARC) add the effort learnt against the current in the last
  60 s, while the camera's velocity is fresh. Before, they rode the current.

`move_distance(turn_deg=...)` is refused below 26 (`CURVE_MIN_BEHAVIOUR_REV`). The floor stays 20.
Checked in host tests on both sides (measured-bars 157); not run on a board.

## Revision 27 (srot-control-board, 2026-12-25)

- **27**: `LANDING_TARGET` is read. Before, this host sent it and the board dropped it. Each sighting (which thing, bearing, down angle, and a
  range with its error when the camera has one) is put into the hull's path, and the board keeps a place for each thing with its error.
- **27**: `SROT_MOVE` type 11 flies to such a place: turn to it, swim aside until it is dead ahead, or stop short of it. It runs on the
  place, so a late or missing picture does not move the hull. Refused without fresh downward flow, except to turn.
- **27**: a sideways leg opens gently, from the speed the hull already has: the old start kicked the bow.
- **27**: `HDG_HOLD` says which heading the board holds, so a mission that turns by so much turns from what is held and not from where the
  bow happens to point.

`go_to_seen` is refused below 27. The floor stays 20. Flown in the simulator, on Hengla itself compiled for this PC; not run on a board.

## Revision 28 (srot-control-board, 2026-12-25)

- **28**: a measured leg gathers speed ahead at 0.25 m/s2, as it already did sideways, so the floor reader keeps up with it. Before, the hull
  set off at full push and some legs ended in their first second, "distance unsure".
- **28**: once the hull has been at its goal, what is asked of the stop eases by the second, so a leg ends in moving water. Before, it could stand
  there until its time ran out.

**Warning: a board that says 27 may fly either kind of leg.** The change was merged first without a new number (srot #270). Only 28 or later says it for certain, and
`bringup_check` warns below it, because missions swim these legs at 0.4 m/s, a speed chosen with the new ones (measured-bars 170). Nothing is refused. The floor stays 20.
The wire did not change. Flown in the simulator; not run on a board.

## Revision 29 (srot-control-board, 2026-12-25)

- **29**: `SROT_MOVE` type 11 with a stop below zero goes PAST the thing: through a gate, or the bow into a pole. The line is kept from 0.9 m on, where the
  camera no longer sees it whole. It ends past it, or when the hull has been stopped by it for 0.8 s.
- **29**: to a seen thing the hull goes one straight way, bow first, each gain along its own axis. Before, a thing far off the heading it started on was left for at 45 degrees and slid past.
- **29**: `TOUCHED` (detail 6): the hull lost 0.1 m/s within 0.2 s while it was at the thing. A stiff pole is felt, one on a light foot is not, so silence proves nothing.
- **29**: a thing told under `target_num` 200 or higher is never touched: a flight ahead curves round it, 0.65 m from middle to middle.
- **29**: a thing seen once from far away is flown to on what is remembered of it, and the hull can stop over a drum the camera ahead can no longer see.
- **29**: `MOT_KEEP_TURN` (0.04 on this vehicle, 0 elsewhere): the lateral and vertical motors do not stop and start again round zero.

Below 29 the host refuses such a move, and `through`, `touch` and `over` steer on the picture. `bringup_check` warns below it. The floor stays 20.
Flown in the simulator; not run on a board.

## Revision 30 (srot-control-board, 2026-12-25)

- **30**: `SROT_MOVE` type 11 with a standoff under 1 m stops above the thing and ends there REACHED, on what is remembered of its place: right above it no direction
  to it is asked for, and it gives up on the way only past 1 m of doubt. The camera below goes on from there. On 29 such a move with the bow on the thing ended "lost".

`vision.over` needs it. `bringup_check` warns below it. The floor stays 20. Flown in the simulator; not run on a board.

## Revision 31 (srot-control-board, 2026-12-26)

- **31**: the board uses the velocity model it learns (`control/velocity_model.h`, since 21): thrust from the motors' speeds, drag and the current. It was trusted in none of 18 simulated runs at the moment the camera went,
  because a motor let go for a moment, standing still or on its way round counted as unknown, and because its doubt followed what the camera claims. After two minutes of swimming, 10 s without the camera are 0.20 m off in the
  median where they were 2.70, and 0.39 m in 95 of 100 (arati_sim `tools/fly_blind.py`, current 3 cm/s; the bar is 0.10). A leg still ends after 3 s without the camera.

**Flash the ESP32 and the Pico together: one of the three causes is in the Pico.** Nothing on the wire changed and no mission leans on it yet, so nothing is refused below it. The floor stays 20. Simulated; not run on a board.

## Revision 32 (srot-control-board, 2026-12-26)

- **32**: `SROT_MOVE` type 12 swims a line of up to 32 points uploaded over the mission protocol, as one smooth curve, in the plane or in depth (firmware `docs/TRAJECTORY.md`). `follow` is the verb. The bow is held, follows the line or
  turns as each point says; each point may carry a speed; it goes round what must not be touched only when asked.
- **32**: a leg leans on the board's own hull model only when two camera samples are missing. Before, on a board that had learnt its hull, the model was mixed in once for every camera sample: the last sample is up to 270 ms old in normal
  running, and 250 counted as a gap. Holds, measured legs and flights to a thing were up to 15 cm out in their own place with a perfect camera (BUGS B-222).
- **32**: a leg whose bow is thrown more than 20 degrees off stops pushing and waits 2 s for the heading to come back, where it ended at once.

Below 32 `follow` is refused. The floor stays 20. Flown in the simulator; not run on a board.
