# SROT board integration — how the host drives Hengla

> **Warning: PRE-DIVE: read [`BUGS.md`](../BUGS.md) FIRST.** The axis
> configuration is currently **UNKNOWN** — `CAL_MDIR` is not `[+1]×8` as §8.2 assumed, and it
> multiplies with `MOT_n_DIRECTION`. §8.2's "config is correct" conclusion is superseded.
>
> **Firmware baseline (at the time of the original integration — SUPERSEDED,
> not current): `srot-control-board` @ `3bd247b`, `SROT_FW_BEHAVIOUR_REV 9`.**
> **FLASHED to the vehicle 2026-08-07**, all 232 params re-read afterwards with **zero
> drift** and `CAL_*` intact. The board now reports **rev 14** (root `CLAUDE.md` §2); the
> required floor is `FW_BEHAVIOUR_REV_REQUIRED` in
> `src/arati_control/arati_control/fc/srot_protocol.py` — read it there, not the number
> above, which is a historical baseline only.
>
> **Caution: "Rev 7 is additive — nothing that worked on rev 6 changes" is true of the FIRMWARE
> DEFAULTS and false of THIS HULL** (corrected on merge of PR #5, 2026-08-07). Five other
> commits shipped inside the single 6→7 bump, and two of them change how this vehicle
> moves: **`FRAME_REVERSE`** (new param, default 0, 1 on the old hull, **0 on the Arati hull**) negates all six axis
> demands, and **`MOT_1`/`MOT_8_DIRECTION` now default to −1**. Do not arm on the strength
> of "additive" — read
> [the motor-direction section](#rev-7-frame_reverse-changes-what-mot_n_direction-should-be)
> first. The rev number itself is honest (a stock rev-7 board really is a rev-6 board plus
> one statustext); what it does not carry is that a param on our board is now load-bearing.
>
> **What rev 7 adds:** `PREFLIGHT_STORAGE` now reports success as well as failure. The
> command has always been ACKed `ACCEPTED` the instant it is parsed, but the NVS write is
> **deferred to the Core-0 `update()`** — so the ACK has never meant "written", only
> "request received". Until rev 7 the *only* signal was a `CRITICAL` statustext on failure,
> with **silence on success**, which is indistinguishable from a dropped request or a wedged
> board. Rev 7 emits `"Params saved to flash"` (`MAV_SEVERITY_INFO`) on the success path.
>
> If you automate a save, wait for that statustext — not the ACK. Confirmed on hardware:
> ```
> COMMAND_ACK result = 0 (ACCEPTED)
> STATUSTEXT[6]: Calibration saved + verified on flash
> STATUSTEXT[6]: Params saved to flash        <- new in rev 7
> ```
>
> Rev 6 baseline was `ae1bc2f`, flashed 2026-08-06. MOTOR_DETECT still converges in one
> pass — see the motor-direction section below; nobody should hand-set `MOT_n_DIRECTION` again.
> Read [`srot-architecture.md`](srot-architecture.md) first if you have not.
>
> **YAW IS ABSOLUTE FROM REV 4.** `ATTITUDE.yaw` and `VFR_HUD.heading` are a magnetic compass
> heading, not a value relative to wherever the board booted. A heading recorded against rev <= 3,
> or compared across a vehicle reset, is **not the same number**. Absolute `MOVE_TURN` (p4=1) now
> actually turns to the heading it is given — it needs `MAG_YAW_REF=1`, which is the new default.
>
> **Named values arrive packed.** The manager asks the board for them inside `TUNNEL` messages, 5
> bytes each instead of 30 (measured-bars §142). The board has one link, so every other tool on
> the router gets that form too: open the link through `packed_names.follow(...)` and they
> read as `NAMED_VALUE_FLOAT` again. A .tlog reads the same way. A board without it sends them plain.
>
> **DEPTH AND TEMPERATURE CAN NOW BE ABSENT.** `NAMED_VALUE_FLOAT("WTEMP")` and
> `SCALED_PRESSURE2` are **suppressed** when the barometer is unhealthy or stale, and
> `SCALED_IMU2.temperature` sends MAVLink's `0` "not provided" sentinel. Treat absence as "no
> data", never as zero. This is deliberate: before rev 3 a Bar30 whose calibration PROM was read
> during a reset race published fabricated pressure, depth AND temperature — `-51 C` and `+2.87 m`
> in air were both observed — and nothing marked them as wrong. A board whose PROM fails CRC now
> also **refuses `DEPTH_HOLD` / `AUTO` / `PATTERN`** rather than flying on invented depth.

> How `arati_ws` drives the **SROT** board (firmware "Hengla": ESP32 flight core + RP2350
> Pico RPM co-processor). The board owns the primitives; the Pi sends intent.
> Board-side source of truth: `Arati_others/srot-control-board/{DUBURI_WS_INTEGRATION,
> JETSON_COMMS,ALGORITHMS,AUDIT,PARAMETERS}.md`.

The separate ESP32-C3 Hall-switch power board is documented in
[SROT power subsystem — Hall switch and battery telemetry](power-subsystem.md).
It joins the existing battery-instance-1 and kill path; the companion still
connects only to Hengla's USB port.

## Bench history, 2026-08 — what the board taught us

The vehicle is **one USB-C cable** from the Pi to the board. In August the board was reached
through a serial→UDP bridge on a second computer while the hull was rewired; the bridge's own
quirks (a stale serial fd after every flash, ~8–9 % framing loss, port contention with Bondor)
belong to that rig and went with it. What stays here is what the rig taught us about the
**board** — `FRAME_REVERSE`, the double-inversion hazard, `FS_GCS_COMPID`, the Bar30 fix and
payload identity all still apply.

**Warning: Telemetry is not evidence of an uplink.** Probe a command path before trusting a
session — a link can stream perfectly in one direction and carry nothing in the other:

```python
import os; os.environ['MAVLINK20'] = '1'      # BEFORE importing pymavlink
from pymavlink import mavutil
m  = mavutil.mavlink_connection('/dev/ttyUSB0', baud=115200)
hb = m.wait_heartbeat(timeout=15)
m.mav.param_request_read_send(m.target_system, hb.get_srcComponent() or 1,
                              b'FRAME_REVERSE', -1)
print(m.recv_match(type='PARAM_VALUE', blocking=True, timeout=5))   # None => uplink dead
```

### IN-WATER 2026-08-06: every axis reversed + flips in STABILIZE

> **Warning: This is a record, not a procedure to follow today.** It happened on the old
> eight-thruster hull (Dubomini), on firmware rev 6. Rev 7 added `FRAME_REVERSE`, which fixes
> the same symptom at the axis layer and is set to 1 on our hull. Setting all eight
> `MOT_n_DIRECTION = -1` on top of it **cancels** that fix and inverts every axis again.
> Read the parameters with `connect --watch` before changing any of them, and see
> [srot-control-board#34](https://github.com/RakibulIslam1/srot-control-board/issues/34)
> for why MOTOR_DETECT and `FRAME_REVERSE` cannot both be right.

Symptoms: in MANUAL on the joystick, forward/back, yaw and depth all drove the **opposite**
way; in STABILIZE the vehicle **flipped** after arming. Thruster directions had been
verified against the documentation, and level calibration had been done.

**One cause explains all five symptoms: the effective motor direction is globally
inverted.** Every axis reverses because every thruster pushes the wrong way, and the
attitude loop's corrective torque becomes *anti*-corrective — positive feedback — which is
a flip, not a drift. That is why STABILIZE flips while MANUAL "merely" reverses: MANUAL is
**direct passthrough with no attitude feedback at all** (`task_control_loop.cpp`:
`case FlightMode::MANUAL: roll = in.sp_roll; ...`), so the manual reversal *cannot* be an
IMU/orientation problem and there is no point calibrating level again.

**Why "we verified the thruster directions" did not catch it.** `DO_MOTOR_TEST` writes a
**direct per-motor override** (`thrusters.test_override` / `test_motor` / `test_throttle`)
that bypasses the **mixer matrix**. It does *not* bypass the direction flag —
`task_control_loop.cpp:789` is
`dshot[test_motor] = mixer::oneToDshot(test_throttle, in.dir[test_motor])`, so motor test
**does** apply `dir[]`. (An earlier version of this note said it "bypasses `mix()`
entirely" and proves nothing about sign; that was wrong in a way that matters, because it
talks you out of the single most useful test you have — see the vertical-group check below.)

What motor test genuinely cannot see is the **matrix**: which axes a thruster contributes
to and with what sign. So it validates each thruster in isolation and says nothing about
whether the eight agree with each other.

**The mixer matrix is NOT at fault, and the board says so itself.** It publishes a disarmed
self-check: `mix(throttle=+1)` and then counts how many verticals got the correct negative
sign. Read live on this vehicle:

| | read | expected | meaning |
|---|---|---|---|
| `MIX_VERT` | **−1.00** | −1 | thruster 5 correct for full ASCEND |
| `MIX_VSGN` | **4** | 4 | all four verticals correct |

The firmware's own comment: *"Anything less is a mixer matrix error, not a wiring one."*
It is 4 — so **not** a matrix error, which leaves the wiring/direction side.

**The fix is a PARAMETER, not a reflash.** Effective direction is
`CAL_MDIR<n>` (what MOTOR_DETECT found) **×** `MOT_<n>_DIRECTION` (the operator toggle),
combined in `task_control_loop.cpp`. As found on the vehicle:

```
MOT_n_DIRECTION = +1 for all 8
CAL_MDIRn       = [-1, +1, +1, +1, +1, +1, +1, -1]
```

**Caution:** That `CAL_MDIR` pattern is itself suspect — MOTOR_DETECT run on a vehicle whose
thrust is globally inverted will mis-detect. Do not trust it as a baseline.

**Procedure — OUT OF THE WATER, props clear, one step at a time:**

1. Set **all eight** `MOT_n_DIRECTION = -1` in Bondor (Setup → Motors → Thruster direction).
   This flips the global sense without touching firmware.
2. Re-verify in **MANUAL only**, at low `JS_GAIN`, one axis at a time. MANUAL has no
   attitude feedback, so it cannot flip — it is the safe mode to establish sign in.
3. Only once every MANUAL axis is correct, re-run **MOTOR_DETECT** so `CAL_MDIR` is
   re-derived against correct thrust, then Save.
4. **STABILIZE last**, and briefly — it is the mode that flips if any sign is still wrong.

Do not skip to STABILIZE to "see if it is fixed": with an inverted sign it is a
divergent loop, and the vehicle reaches full deflection before an operator can react.

### Right: FLASHED rev 6 — 2026-08-06, and what state the vehicle is in

Board moved to the dev box on USB (`1a86:7523` → `/dev/ttyUSB0`), erased, flashed, restored.
**Flashing needs the board on a USB host**, structurally: an ESP32 enters its bootloader only
when `esptool` toggles **DTR→EN** and **RTS→GPIO0**, and no serial-over-network bridge
conveys line control.

Measured on the way past: **0.0 % `BAD_DATA` on direct serial** (436 msgs/5 s), against
~8–9 % over the August UDP bridge.

| step | result |
|---|---|
| backup before erase | **231/231** params (3 needed index gap-fill — the bridge drops ~8-9 %) |
| erase | chip erase ok, NVS confirmed wiped (`CAL_LVL_R` 0.0, `JS_GAIN_DEFAULT` 0.5) |
| flash | 938 464 B, **hash verified**, boots MANUAL/disarmed, reports **rev 6** |
| restore | **228/228 confirmed**, 0 unconfirmed, saved to flash |
| power cycle ×2 | every spot-checked value persisted |

**Two corrections were made to the backup before restoring it, deliberately:**

- **`FS_GCS_COMPID` 0 → 191.** The backup captured **bench mode, saved to flash**. Restoring
  that verbatim would have put a bench escape hatch into a flight vehicle, where a dead
  companion can no longer be told from a live GCS and the hull station-keeps instead of
  surfacing. **Check this value before every water session** — Bondor's bench mode is
  runtime-only *until someone presses Save*, and someone did.
  **AND IT REGRESSED. Measured 2026-08-07: `FS_GCS_ENABLE=1`, `FS_GCS_COMPID=0` — bench
  mode is back in flash**, one day after being corrected to 191. This is not a one-off; it
  is what this param does when Bondor is used on the bench and someone saves. Prose in a doc
  did not hold it, so it is now a **graded preflight line** (`_gcs_failsafe_verdict`,
  section D) that FAILs — `bringup_check` had been reporting **0 FAIL on a vehicle in
  bench mode**. Fix and persist:
  ```bash
  # Bondor -> Parameters -> FS_GCS_COMPID = 191 -> Save
  # on fw rev >= 7 wait for STATUSTEXT "Params saved to flash", NOT the COMMAND_ACK --
  # the ACK means "request received"; the NVS write is deferred to the Core-0 update()
  ```
  **FIXED + VERIFIED over direct USB 2026-08-07** — written, re-read, `PREFLIGHT_STORAGE`,
  and confirmed by the rev-7 statustext:
  ```
  COMMAND_ACK = 0 (ACCEPTED -- request received, NOT written)
  STATUSTEXT: Calibration saved + verified on flash
  STATUSTEXT: Params saved to flash          <- the one that means the NVS write happened
  ```
  **Caution: Match `"Params saved"`, not just `"saved"`.** The board emits **two** lines and the
  *calibration* one comes first — our first attempt matched it, returned early, and reported
  a params write it had not seen. That recreates rev 7's own silence-means-success bug on the
  client side. `bringup_check` now grades this param (`_gcs_failsafe_verdict`) and
  reads `FS_GCS_COMPID=191 (scoped to us)`.
- **`MOT_n_DIRECTION` → −1 (all eight).** The factory default is +1, which is the state that
  produced the reversed axes in the first place, so restoring defaults would have handed
  back a known-wrong vehicle. All eight at −1 is the globally-uniform state verified in
  water. Effective direction is now `[-1] × 8`.

**Final state:** rev 6 · MANUAL · disarmed · motor dirs uniform · `CAL_LVL_R/P` restored ·
`FS_GCS_COMPID` 191 · `JS_GAIN_DEFAULT` 1.0 · payload roles restored (1-4 + 9-16 SWITCH,
5-8 SERVO) · **`DEPTH_OUT` 0.000 — the wound-up integrator is gone**, cleared by the erase.
`bringup_check` → **0 FAIL**.

**Still owed, and it is the whole point of rev 6: run MOTOR_DETECT in water, armed.** The
current directions are a *global* correction that happens to work; detect will derive each
thruster's true sign and store it in `CAL_MDIR`, which is the readable, per-thruster truth.
On rev 6 it converges in one pass from any starting state, and an inconclusive run now
reports FAIL and changes nothing instead of silently resetting all eight.

> ### BEFORE YOU RUN IT: `MOTOR_DETECT` and `FRAME_REVERSE` are redundant, and stack
>
> **A successful MOTOR_DETECT makes `FRAME_REVERSE = 1` wrong.** They are two different
> fixes for the same symptom, and after detect converges only one of them is still needed.
> Measured against `calibration.cpp` and `task_control_loop.cpp` on `d6f1da5`.
>
> **The detect run itself is safe.** `MOTOR_DETECT` drives thrusters through
> `driveTestMotor()` → the test-override branch's `oneToDshot(test_throttle, in.dir[motor])`.
> That path uses `in.dir[]` but **never reaches `mixer::mix()`**, and `FRAME_REVERSE` is
> applied inside the normal control branch immediately before the mixer
> (`task_control_loop.cpp:863`). So `FRAME_REVERSE` cannot contaminate what detect measures.
> Leave it as-is for the run.
>
> **The problem is what detect converges to.** Its compose form is
> `c' = c · agree` with `agree = c·p·s`, so `c' = p·s` and the effective direction
> `c'·p = s` — every thruster ends up **agreeing with the mixer's expected angular
> response**, i.e. `s = +1` uniformly. That is the point: after a clean detect the mixer's
> intent is what the hull actually does.
>
> But `FRAME_REVERSE = 1` then negates all six demands *after* the controllers, turning that
> corrected frame into a uniform `[-1]×8` flip — **every axis inverted again**, which is the
> original rev-6 complaint.
>
> ```
> after successful MOTOR_DETECT:   s = [+1]×8   mixer intent achieved
>   with FRAME_REVERSE = 0     ->  correct
>   with FRAME_REVERSE = 1     ->  s = [-1]×8   every axis backwards
> ```
>
> **Sequence for the water test:**
> 1. Read and record `MOT_1..8_DIRECTION`, `CAL_MDIR1..8`, `FRAME_REVERSE` **before arming**.
> 2. Run MOTOR_DETECT in water, armed, hull free to rotate. Require **SUCCESS** — a `FAIL`
>    is inconclusive and writes nothing, so a re-run is the correct response, not a param edit.
> 3. **Then set `FRAME_REVERSE = 0`** and save.
> 4. Re-verify MANUAL axes and only then STABILIZE.
>
> If the axes are still inverted with `FRAME_REVERSE = 0` after a SUCCESS detect, the
> inversion is **not** in the motor directions — look at the attitude/gyro convention next,
> and do not simply put `FRAME_REVERSE` back, because that hides which of the two is wrong.

### FOLLOW-UP: a global flip cannot fix a RELATIVE asymmetry

Reversing all eight `MOT_n_DIRECTION` fixed the manual axes, then STABILIZE span the
vehicle about **yaw**, and autotune reported `RollRate ... CLAMP`, `PitchRate FAIL: period
unstable`, `Autotune ABORTED: rate loop untuned`.

**Effective direction is `CAL_MDIR<n>` × `MOT_<n>_DIRECTION`.** Multiplying every element
by −1 changes the global sense but **cannot change which elements differ from each other**.
The asymmetry left by the earlier MOTOR_DETECT run (motors **1** and **8** opposite to
their groups) therefore rode straight through the flip:

```
before flip   eff = [-1,+1,+1,+1,+1,+1,+1,-1]     1 and 8 out of step
after  flip   eff = [+1,-1,-1,-1,-1,-1,-1,+1]     1 and 8 STILL out of step
```

(`CAL_MDIR` read back as all `+1` afterwards because "Calibration saved" folds the detected
sign into `MOT_n_DIRECTION` and normalises — the asymmetry moved, it did not go away.)

**Both symptoms map exactly onto those two motors**, using the mixer matrix:

| motor | group | rows it drives | consequence of being inverted |
|---|---|---|---|
| **1** FR horiz | yaw / fwd / lat | `yaw +1, fwd −1, lat +1` | yaw couple broken → **STABILIZE spins in yaw**; forward injects yaw torque |
| **8** RL vert | roll / pitch / thr | `roll −1, pitch +1, thr −1` | roll & pitch authority ≈ **halved**; heave injects roll+pitch torque |

That is precisely the autotune output. Halved roll authority makes the tune ask for a gain
the envelope refuses → `CLAMP`. Halved pitch authority *plus* heave cross-coupling makes
the limit-cycle period wander past `PERIOD_SPREAD_MAX = 3.0`
(`autotune.cpp`: `s_half_max > s_half_min * 3.0` → `"period unstable"`). **The autotune
failure is a symptom, not a separate fault — do not chase gains.**

**Fix applied 2026-08-06** (live, disarmed, confirmed by readback): `MOT_1_DIRECTION = -1`
and `MOT_8_DIRECTION = -1`, giving `eff = [-1] * 8` — uniform.

**The decisive physical check, and it needs no reasoning about mount geometry:** the
throttle column is `−1` for **all four** verticals, so under motor test at the same
positive throttle, thrusters **5, 6, 7 and 8 must all push the same way**. If one opposes
the other three, its direction flag is wrong. Do this before arming.

Then, in order: **MANUAL first** (no attitude feedback, so it cannot flip) — pure forward
must not yaw, pure throttle must not roll or pitch. **STABILIZE only after that.**
**Autotune last.**

**Caution: Do not re-run MOTOR_DETECT to "fix" this** — it is what introduced the asymmetry, by
detecting against thrust that was already globally inverted. And these two writes are
runtime-only: **Save on the Parameters tab only after in-water verification.**

### Rev 7: FRAME_REVERSE changes what MOT_n_DIRECTION should be

> **This section is the old Dubomini hull.** On the Arati hull (`FRAME_CLASS` 4) the board reads
> `FRAME_REVERSE` **0** and `MOT_n_DIRECTION` `-1,1,1,-1,1,1,1,1` (2026-12-14, firmware
> `6135a88`; M4 to M7 were flipped at the pool before the first dive). Every "set to 1" below is
> history. See *First water, 2026-12-14* for what that dive showed about each axis.

**Everything above this heading describes the rev ≤ 6 world and is now superseded on the
motor-direction question.** Read this before acting on the `[-1] × 8` advice above.

Rev 7 ships `FRAME_REVERSE` (`83ef62e`), and it solves the "every axis is backwards"
problem at the layer where it belongs. `task_control_loop.cpp` negates all six demands —
roll, pitch, yaw, throttle, forward, lateral — **after the controllers and before the
mixer**:

```cpp
if (g_params.frame_reverse > 0.5f) {
    roll = -roll; pitch = -pitch; yaw = -yaw;
    thr  = -thr;  fwd   = -fwd;   lat = -lat;
}
mixer::mix(roll, pitch, yaw, thr, fwd, lat, norm);
```

Placement is the whole point. The attitude PIDs keep operating in the sensor's frame, so
their signs, integrators and the autotune relay stay self-consistent and only the actuator
side flips. Negating at the *setpoints* instead would invert the pilot's stick but not the
stabilisation loops — the half-fix that leaves a hull flyable in MANUAL and divergent in
STABILIZE, which is exactly where this vehicle sat on 2026-08-06.

`DEF_FRAME_REVERSE = 0.0f`, so no other frame is affected. It was set to 1 on the old hull.

**The two params now have genuinely separate jobs, and this is the bit to internalise:**

| param | job | correct value here |
|---|---|---|
| `FRAME_REVERSE` | whole-frame axis flip, applied once to the demands | `1` |
| `MOT_n_DIRECTION` | compensate an **individual** thruster wired backwards | `-1` on **M1 and M8 only**, `+1` on M2–M7 |

`502eb23` folds that second row into the firmware defaults, so a freshly-erased rev-7 board
comes up as-flown. Note this makes the **factory default correct** for the first time — the
"factory default is +1, which is the known-wrong state" reasoning above no longer applies.

#### Right: RESOLVED 2026-08-07 — the board is in the intended configuration

Read over the bridge, disarmed, MANUAL:

```
FRAME_REVERSE   = 1
MOT_n_DIRECTION = [-1, +1, +1, +1, +1, +1, +1, -1]     M1, M8 only -- as-flown
```

That is the rev-7 intent exactly: whole-frame flip on, per-thruster wiring compensated,
net sign `s = -(w · dir) = [-1] × 8` uniform. **The `[-1] × 8` we restored on 2026-08-06 is
NOT what is on the board** — someone corrected it (consistent with `502eb23`, which reports
reading M1/M8-only off a board on 08-07). Also confirmed: `CAL_LVL_R` 0.0396 / `CAL_LVL_P`
0.0131 intact, `MAG_YAW_REF` 1, `JS_GAIN_DEFAULT` 1.0, fw behaviour rev **7**.

**The hazard below did not occur. Keep the section** — it is the reason the check exists,
and the configuration can regress the moment anyone hand-edits motor directions again.
**Caution:** `FRAME_REVERSE` is still **unverified under thrust**: MANUAL axes first, STABILIZE second,
autotune last.

> **Warning: This pairing is correct only until MOTOR_DETECT succeeds.** `CAL_MDIR` is all `+1`,
> i.e. detect has **never** written to this board — so the first successful run is ahead of
> us, not behind. Detect converges every thruster to *agree* with its mixer column, at which
> point `FRAME_REVERSE = 1` inverts the corrected frame and every axis is backwards again.
> **After a SUCCESS detect, `FRAME_REVERSE` must go to 0 in the same session.** Full
> derivation and sequence: [the box in the MOTOR_DETECT section](#-before-you-run-it-motor_detect-and-frame_reverse-are-redundant-and-stack)
> (firmware team, PR #6).

#### The double-inversion hazard — check this before you arm

**`MOT_n_DIRECTION = [-1] × 8`, which the 2026-08-06 restore above deliberately wrote and
which this document told you to verify, is no longer the intended configuration** — and it
does not merely cancel the axis fix, it **reproduces the exact rev-6 fault**. Derived from
`mixer.cpp`, not asserted:

Write `w[m] = -1` for a thruster wired backwards (M1 and M8 here, `+1` elsewhere). Physical
thrust is `w[m] · MOT_m_DIRECTION · (M[m] · demand)`, and `FRAME_REVERSE = 1` negates
`demand`. So the net sign each motor contributes, relative to the mixer's intent, is
`s[m] = -(w[m] · dir[m])`:

```
w              = [-1, +1, +1, +1, +1, +1, +1, -1]    M1, M8 wired backwards
dir = correct  = [-1, +1, +1, +1, +1, +1, +1, -1]  -> s = [-1]*8   uniform: the frame flip, intact
dir = [-1]*8   = [-1, -1, -1, -1, -1, -1, -1, -1]  -> s = [-1, +1, +1, +1, +1, +1, +1, -1]
                                                          ^^ M1 and M8 out of step with M2-M7
```

That second row is the 2026-08-06 fault verbatim. Push it through the yaw column
`M[1..4][yaw] = [+1, -1, -1, +1]`:

```
intended (s uniform)   -[+1,-1,-1,+1] = [-1,+1,+1,-1]    a real yaw couple
actual   (s mixed)      [-1,-1,-1,+1]                    three thrusters pushing the same way
```

Which is 83ef62e's own sentence — *"three thrusters pushing the same way is not a torque at
all"* — and is why the vehicle span about yaw in STABILIZE. The vertical group breaks the
same way on roll (`M[5..8][roll] = [+1,-1,+1,-1]` → `[+1,-1,+1,+1]`), which is the halved
roll/pitch authority behind `CLAMP` / `period unstable`.

> ### Right: SETTLED 2026-08-07 — the board is in the GOOD state
>
> Read off the vehicle over COM8, **twice**: once as a pre-flash backup and again after
> flashing `d6f1da5`, with a full 232-param diff between them showing **zero drift**.
>
> ```
> MOT_1..8_DIRECTION : [-1, +1, +1, +1, +1, +1, +1, -1]
> CAL_MDIR1..8       : [ 1,  1,  1,  1,  1,  1,  1,  1]
> FRAME_REVERSE      : 1
> ```
>
> That is the **first** row of the derivation above — `dir = correct` → `s = [-1]×8`, the
> clean uniform frame flip, intact. **The feared `[-1]×8` double-inversion is NOT present**,
> so the residual-on-M2–M7 failure mode does not apply to this hull right now.
>
> Note `CAL_MDIR` is all `+1`, i.e. MOTOR_DETECT has never successfully written to this
> board — effective direction is `MOT_n_DIRECTION × CAL_MDIR = MOT_n_DIRECTION`. That is
> also why the box in the MOTOR_DETECT section above matters: the first successful detect
> will change this, and `FRAME_REVERSE` has to come off in the same session.
>
> The reasoning below is kept because it is correct and is the thing to re-run if the
> directions are ever touched again; only the "we could not check" is now resolved.

**~~We do not know which state the board is in, and we could not check~~** — the vehicle was
unreachable when this was written. The evidence points both ways and neither side is ours:

- We restored `[-1] × 8` on 2026-08-06 and it was saved to flash. **NVS beats defaults**, so
  `502eb23` changing the defaults does *not* correct a board already in service, and the
  rev-7 flash notes report "232 params re-read, zero drift" — i.e. whatever was stored
  stayed stored.
- But `502eb23`'s own message says all 232 params were read off a board over COM8 and only
  M1/M8 were negative. If that was this vehicle, someone had already corrected it.

**One param read settles it. Do it before arming, not after:**

```bash
ros2 run arati_manager connect          # or Bondor -> Setup -> Motors
# expect: FRAME_REVERSE = 1
#         MOT_1_DIRECTION = -1, MOT_8_DIRECTION = -1, MOT_2..7_DIRECTION = +1
# if all eight read -1, the axis fix is CANCELLED and M2-M7 are inverted -- fix before arming
```

Then the physical check from the previous section still stands and still needs no reasoning
about mount geometry: the throttle column is `−1` for **all four** verticals, so under motor
test at the same positive throttle, **5, 6, 7 and 8 must all push the same way**.
`DO_MOTOR_TEST` bypasses the mixer *matrix* but **does** apply `in.dir[]`
(`task_control_loop.cpp:789`), so it is a real test of the direction flags — it just cannot
see `FRAME_REVERSE`, which is applied inside the mixed path only.

**Caution: `FRAME_REVERSE` is unverified under thrust** — the firmware team flagged this in PR #5
and props were off. MANUAL axes first (no attitude feedback, so it cannot flip), STABILIZE
only after that, autotune last.

### Right: Full-stack verification over direct USB — 2026-08-07

Board on this dev box, `/dev/ttyUSB0`, by-id `usb-1a86_USB_Serial-if00-port0` (CH340
`1a86:7523`). Everything below measured, not inferred.

| check | result |
|---|---|
| `bringup_check` | **0 FAIL, exit 0** — every SROT line PASS |
| fw behaviour rev | **7** (via `MAV_CMD_REQUEST_MESSAGE(148)`) |
| `FS_GCS_COMPID` | **191**, written and confirmed in flash (above) |
| barometer spread | **2.94 mbar** on USB vs **5.87** over the August bridge — visibly cleaner |
| Bar30 health | healthy; `AUTO`/`DEPTH_HOLD` available |
| manager startup | connects, banner correct, `/arati/state` populating |
| payload roles | FIREABLE (switch) `[1,2,3,4, 9..16]` · arm/PWM `[5,6,7,8]` · **unreadable none** |
| telemetry | BAT 13.3–13.6 V · WTEMP 27.9 °C · `MAGACC 2` · LEAK dry · KILL clear · RPM all 0 |

**`arati_ws` is compatible with the current firmware and needs no code change to fly it.**

**Caution:** Two things this does **not** prove, both still open:
- **The depth loop.** `DEPTH_OUT +0.00` disarmed is a *stale register*, not a settled loop
  (that is the §8.1 ask in the firmware PR). The two armed checks still gate every AUTO move.
- **`MAGACC 2` does not close the mag gate.** The firmware needs `>= 2`
  (`yaw_ref.cpp:185`, `need_acc = have_our_cal ? 0 : 2`) so the *accuracy* gate is satisfied —
  but nothing publishes `yaw_ref::State`, so **we cannot tell `LOCKED` from `REFUSED_CAL`**.
  If it never locked, `ATTITUDE.yaw` is relative to the BNO's boot orientation and absolute
  `MOVE_TURN` turns to a meaningless number. Accuracy is not a proxy: the firmware's own
  comment says the alignment is protected by the `|B|` band and the sample-agreement test,
  neither of which depends on the sensor's self-assessment. **Prefer relative turns until
  the state is observable** (§8.8 in the firmware PR).

### Bondor and the companion-lost failsafe — do not arm from Bondor alone

`FS_GCS_SYSID`/`FS_GCS_COMPID` (255/191) scope the companion-lost failsafe to **one named
source — arati_ws**. Bondor is **255/190**, so its heartbeat never feeds that timer. The
board latches "companion seen" once the named source has appeared, so a Bondor-only session
on a *freshly booted* board is fine — but once arati_ws has connected **in that power
cycle**, arming with only Bondor trips the failsafe ~5 s later: out of MANUAL into
**SURFACE**, and the four verticals spin up. Measured 2026-08-06; it reads as "arming ran the
motors on its own" and is neither a Bondor nor a firmware bug.

Config, tuning, calibration, param save/export and payload roles need **no arming** — do them
with Bondor alone. The one exception is motor direction (`DO_MOTOR_TEST` is gated on armed);
Bondor's **BENCH MODE** covers it by setting `FS_GCS_COMPID = 0` with a `PARAM_SET` only,
never `PREFLIGHT_STORAGE`, so a power cycle restores the flight value. **Never press Save
while bench mode is active**, and never take the wildcard into the water: a dead companion
could no longer be told from a live GCS, and the vehicle would station-keep instead of
surfacing. `bringup_check` grades `FS_GCS_COMPID` and FAILs on the wildcard.

### Payload identity comes from the board (`SERVOn_FUNCTION`)

Two orthogonal per-channel params, and keeping them apart is the safety property:

| | what it is | who enforces it |
|---|---|---|
| `SERVOn_ROLE` | **authority** — 0 off / 1 PWM (arm) / 2 switch (payload) | the board; `fire()` refuses anything that is not 2 |
| `SERVOn_FUNCTION` | **identity** — torpedo / dropper / gripper / light / camera / aux | nobody. It is a label. |

Setting a FUNCTION never makes a channel fireable. The firmware deliberately does not read
`servo_func`; it is NVS storage so the payload map **travels with the hull** instead of
living in a launch file that goes stale on a re-wire — and the failure mode of a stale
payload map is firing the manipulator arm during a drop.

Set it in **Bondor → Payload → Function**, then **Save** on the Parameters tab (it is
NVS-backed and does not persist without the save). arati_ws reads all 16 roles *and*
functions in one traversal at bring-up and prints them:

```
[PAYLOAD] board roles: FIREABLE (switch) [9..16] | arm/PWM [1..8] | unreadable none
[PAYLOAD]   ch 9: SWITCH -- fire(9) will actuate (torpedo)
```

`payload_channels` survives only for per-instance names the board's fixed enum cannot
express (`torpedo_1` vs `torpedo_2`, which share one FUNCTION). When both are set and
disagree, the override is used **and a warning names both** — that warning is the
stale-copy detector.

Canonical numbers: `SROT_SERVO_FUNC_*` in the firmware's `include/config.h`, mirrored in
`fc/srot_protocol.py` and Bondor's `shared/protocol.ts`. **Append-only** — inserting a
value silently renames every payload after it. `test_srot_protocol_drift` referees all
three copies, including Bondor's, because Bondor's only gate is `npm run typecheck` and
that cannot see the firmware.

### Right: Bar30 fixed — and why that is NOT "depth verified"

The connector fault is **resolved**, measured on the vehicle 2026-08-03 against the
2026-08-02 failure:

| | 2026-08-02 (faulty) | 2026-08-03 (fixed) |
|---|---|---|
| `press_abs` | 317–874 mbar | 978.8–987.7, **sd 1.97** |
| water temp | 6–30 °C | 31.68–31.71 (**0.03** spread) |
| depth in air | +0.9 … +6.8 m | −0.05 … +0.07 m |
| `DEPTH_OUT` | pinned **−1.00** | **0.000** |

`bringup_check` now grades `barometer 983.7 mbar, spread 5.92` and `depth loop
settled` as PASS. The arming hazard from the phantom-depth saturation is gone.

**That is the barometer, not the loop.** On rev 4, `DEPTH_CMD` read `-0.329202` while
`DEPTH_OUT` and `DEPTH_ERR` read **exactly 0.000 across 90+ samples** — a live controller
with a −0.33 m command against a +0.01 m measurement cannot produce zero error, so the loop
was not running while disarmed. `check_depth_loop_settled` passing proves only
`|DEPTH_OUT| < 0.90`, which a stopped loop satisfies trivially.

**Re-measured on rev 5 (2026-08-06) the numbers are different, and the reading changed with
them.** Disarmed, 74 samples over 20 s: `DEPTH_OUT` **−0.115** and `DEPTH_ERR` **−0.029**,
both with **zero variance**, while `DEPTH_CMD` moved (−0.479..−0.297). So the loop is no
longer publishing a flat zero — it evaluated something and then froze. Frozen non-zero
outputs are *not* evidence of a healthy loop either: a live controller tracking a moving
command cannot hold a constant error to three decimals. Both readings support the same
conclusion for opposite reasons, which is why the conclusion has not moved:

**The depth loop has still never run closed in `AUTO`** (the 2026-08-06/07 water tests closed
`DEPTH_HOLD` only, and the transition to `AUTO` crashed the board), it gates *every* AUTO move (`move_forward`
included — there is no depth-free path through AUTO), and the two **armed** bench checks
in the runbook below remain the gate. "Bar30 fixed" must never be read as "depth verified".
**Caution:** Note `|−0.115| < 0.90`, so `check_depth_loop_settled` still passes — it is an
anti-saturation guard, never a proof the loop works.


## The offload boundary

**The board owns:** attitude + depth hold, heading hold, thrust allocation (vectored 6-DOF),
timed motion primitives **with on-board braking**, arming + pre-arm checks, leak / low-battery
/ companion-lost failsafes → SURFACE, ESC RPM telemetry.
**The Pi owns:** perception, mission logic, *which* verb next, vision servoing, payload
sequencing, localization, logging.

## The driver (`arati_control/fc/`)

```
fc/base.py          Telemetry + MoveResult, the types the facade and the node share
fc/srot_protocol.py THE wire constants (cmd 31000, move types, modes, ACKs, MC scaling)
fc/srot_fc.py       SrotFC: MANUAL_CONTROL, SROT_MOVE + ACK relay, telemetry, payload
fc/port_guard.py    one process per serial port
```

`SrotFC` exposes intent: `arm` / `disarm` / `set_mode` / `manual(fwd, lat, up, yaw)` /
`move(verb, *, on_progress, abort_fn)` / `stop_motion` / telemetry / `send_heartbeat`.
`manual()` is the streamed axis demand the vision loops use; `move()` is one on-board
`SROT_MOVE` and its four-terminal ACK relay. There is one backend, so there is no selector.

## The verb table (`fc/srot_moves.py:_build_params` + `srot_fc.MOVE_VERBS`)

**One `SROT_MOVE` (31000) each** — `move()` sends one command and relays the ACK:

| arati verb | p1 type | params |
|---|---|---|
| `move_forward` / `move_back` | 0 / 1 | p2=duration, p3=speed (gain/100) |
| `move_left` / `move_right` | 2 / 3 strafe | p2=duration, p3=speed |
| `yaw_left` / `yaw_right` | 4 turn (**relative**) | p2=∓degrees, p4=0 |
| `turn` | 4 turn (**absolute**) | p2=heading, p4=1 — **needs `MAG_YAW_REF=1`** |
| `set_depth` | 5 dive | p2=**−target** (arati negative → SROT positive depth); refuses target>0 |
| `stop` | 6 brake | also the ROS-cancel wire action |
| `pause` | 7 hold | station-keep (there is no channel release on this board) |
| `style_roll` | 8 style | p2=count (roll only, 90°/s) |

Firmware #138 applies the same 600 s duration/timeout, 10 m depth, and
360° turn envelope as these builders. STYLE requires a whole count from
1 through 150. The action's unset zero count keeps its existing one-roll
default, and invalid explicit counts are refused before transmission.
The pinned firmware includes #137, which feeds TURN/ARC body yaw rates
directly into the controller, independent of joystick expo.

**On the host, not through `move()`:** `arm` / `disarm` / `set_mode` (COMPONENT_ARM_DISARM
400 / DO_SET_MODE 176, with the mode **verified** on a heartbeat heard *after* the command,
because a silent refusal looks exactly like success and a cached heartbeat already in that
mode used to count as the answer); `surface` → `Arati.surface()`: `stop_motion()`, then
`set_mode('SURFACE')`, then wait for the depth to read within `SURFACED_M` of zero. If it
never does, the verb **fails** and says the board is still ascending: SURFACE stays engaged,
but a surface nobody saw is not reported as reached; `fire` → `SrotPayload` (the board's
PCA9685 over `DO_SET_SERVO`), which takes the **board channel directly** (`fire(9)` =
`DO_SET_SERVO param1 = 9` = `SERVO9_ROLE`) and refuses any channel the board does not call a
SWITCH; `head`, `mission_reset`, `calibrate_depth`, `calc_distance`, `motor_test`;
`vision_align` / `vision_move` via `manual()` in POS_HOLD, or DEPTH_HOLD without fresh flow
(entered by the verb; STABILIZE only with `keep_mode`).

**Warning: `surface()` is the last motion.** `stop` is itself a `SROT_MOVE`. The host refuses one
while the board is in SURFACE, and firmware from srot #129 denies it; a board flashed before
that enters AUTO and re-dives. `test_sauvc_srot_port.py`
refuses a board move after `surface()` in any mission.

**What is not here, and why.** A host heading lock, distance-closed moves (`*_dist`), `arc`
and a STYLE yaw spin belonged to the old backend. The board holds heading itself, there is no DVL
to close a distance on, `MOVE_ARC` takes a yaw *rate* where the old `arc` held an absolute
heading, and the board has no selectable STYLE axis. They were deleted rather than refused; a
mission that still names one fails at the node with `Unknown command`.

## How the board differs from what a host loop expects

- **Message rates are pinnable** (fw rev ≥ 2): `MAV_CMD_SET_MESSAGE_INTERVAL` (511) and
  `GET_MESSAGE_INTERVAL` (510) work; ATTITUDE pinned from 10.8 Hz to **55.2 Hz** on the bench.
  `SROT_MESSAGE_RATES` in the manager sets them. HEARTBEAT cannot be disabled, and an unknown
  msgid is DENIED rather than accepted-and-dropped. A rate past the 20 ms floor is ACCEPTED
  and clamped, so the manager reads each stream back with 510 at start-up and logs
  `telemetry rate: asked N Hz, the board runs M Hz` for any it does not get.
- **`MANUAL_CONTROL` always carries all four axes.** There is no RC override and no per-axis
  release; an axis you are not driving is sent as 0 and the board's centred-stick hold keeps
  it.
- **No depth-setpoint stream** — `SET_POSITION_TARGET_*` is UNSUPPORTED. Depth is a mode
  (`DEPTH_HOLD` latches the current depth) or a DIVE move, so the vision loops never command
  depth: `set_depth` first, then align.
- **The ≥1 Hz MAVLink HEARTBEAT is mandatory** — 5 s of silence surfaces the vehicle — and it
  comes from the manager's heartbeat thread, which nothing in an action callback may block.
- **The pilot gain is the pilot's from rev 24.** The board takes our `MANUAL_CONTROL` as sent
  and scales everyone else's by the live `GAIN`. Below rev 24 it scales ours too and boots at
  0.5: `SrotFC.set_default_gain()` writes `JS_GAIN_DEFAULT` 1.0 there, which reaches only the
  next power-up, so check the `GAIN` NAMED_VALUE_FLOAT. That write stays stored: after moving a
  board to rev 24, set `JS_GAIN_DEFAULT` back to what the pilot wants (the firmware's is 0.5).
- **Modes are the board's** (STABILIZE 0, ACRO 1, DEPTH_HOLD 2, SURFACE 9, POS_HOLD 16 from rev
  23, MANUAL 19, AUTO 23, STUNT 100, PATTERN 101, plus the tuning modes 20–22). A mode name the board does not have (`ALT_HOLD`, `POSHOLD`) resolves to
  nothing and `set_mode` refuses it.
- **Transport:** one USB-C cable at 115200. `connection_config.resolve_srot_profile()` finds
  the board (CP210x / CH340 / CH9102 by-id, `ttyUSB*`/`ttyACM*` fallback) and refuses to guess
  between two; `-p mav_device:=` overrides with a path or any pymavlink connection string.
  Vehicle sysid/compid 1/1; we are 255/191.

## Bench bring-up runbook (each step gates the next)

Prereqs (operator, via **Bondor** — no arati_ws code): ESCs on a compatible **Bluejay** build with bidirectional DShot telemetry
(`DSHOT_BIDIR=1`). Keep `RPM_LOOP=0` for the current open-loop propulsion path;
`RPM_LOOP` selects a different control law and is not an RPM telemetry enable.
Verify actual RPM receipts; thruster **directions** verified (motor-detect);
**Bar30 fitted**; a **`.params` export** taken (a `PARAM_DEFAULTS_VER` bump wipes `CAL_*` —
otherwise unrecoverable).

1. **Telemetry (props off):** `ros2 run arati_manager connect --watch`, then the manager;
   confirm `/arati/state` populates (yaw/depth/armed/mode) and `/arati/esc_rpm`. Nothing
   actuates.
2. **arm/disarm (props off):** from the CLI. Confirm the pre-arm STATUSTEXT surfaces on a
   reject.
3. **`manual()` per axis:** each of fwd/lat/up/yaw **individually**, direction checked against
   the firmware's `docs/THRUSTER_MAP.md`. A wrong sign is positive feedback — fix it on the
   board (`FRAME_REVERSE` / `MOT_n_DIRECTION`), never in code.
4. **DEPTH LOOP — MANDATORY, the depth loop has never run closed in `AUTO` (AUDIT R1; see *IN-WATER 2026-08-06* for the one `DEPTH_HOLD` run):**
   - Enter `DEPTH_HOLD`, raise & lower the hull by hand: verticals must push **back toward**
     the latched depth, not away.
   - Force SURFACE (trip the leak input) at depth: the demand must be **ascend**.

   > **Caution: This gates EVERY AUTO move, not just the dive-dependent verbs.** `SROT_MOVE`
   > auto-enters `AUTO`, and the `AUTO` branch calls `depth::setTarget(md.depth_target)` +
   > `depth::update(...)` underneath **every** primitive (fw `task_control_loop.cpp:236-237`)
   > — there is **no depth-free path through AUTO**. A plain `move_forward` with no
   > `set_depth` anywhere still runs the unverified loop, and a vertical runaway mid-leg is
   > indistinguishable from a buoyancy problem in the water.
   >
   > A successful **in-air** `move_forward` is not partial validation: at ~0 m the latched
   > target and the measurement agree, so the loop is never actually exercised.
5. **`move()` verbs:** each runs and reports ~3 Hz progress; ROS-cancel brakes (type 6); a
   preempting second move resolves the first as PREEMPTED, not a hang.
6. **Vision:** `vision_thrust_check` disarmed for every sign, then `vision_align` armed in
   STABILIZE, props clear.

### Firmware behaviour rev 3 (2026-08-02) — absence became a signal

Rev 3 landed with the board **in the vehicle**, and its theme is that the firmware now
**refuses to report data it cannot stand behind**. Three consequences reach us:

1. **The Bar30's calibration PROM is validated (CRC-4) and no longer read in a race.**
   The vendored MS5837 driver's `reset()` compared `micros()` against a `millis()` baseline,
   so the mandatory ~2.8 ms post-RESET reload delay was **zero** and `initConstants()` read
   the PROM while the sensor was still reloading it. The coefficients were boot-time luck.
   That is not a display bug: `dT` feeds `offset` and `sens`, so a bad PROM corrupted
   **pressure and depth** silently, by an amount whose sign you cannot predict. On a vehicle
   whose depth loop had never run closed, that is what the first dive would have flown on.
2. **An unhealthy or stale baro now refuses `DEPTH_HOLD`/`AUTO`/`PATTERN`.** `SROT_MOVE`
   enters `AUTO`, so this means **every move verb is denied** — `move_forward` included.
   `bringup_check` reads it via `_baro_health_verdict` off `SYS_STATUS`, because on
   the deck the symptom is "it arms and then does nothing".
   The Bar30 rows in `connect` and `bringup_check` also decode `BARO_INIT`. It
   distinguishes waiting for the first valid pressure sample from reset or PROM
   I²C errors, short reads, and invalid calibration or pressure. Older firmware
   without the field shows "not reported". `bringup_check` still grades Bar30 health
   from `SYS_STATUS`.
3. **`WTEMP` and `SCALED_PRESSURE2` are suppressed when the baro is unhealthy**, and
   `SCALED_IMU2.temperature` sends MAVLink's `0` "not provided". Absence is the signal.
   **Caution: `VFR_HUD` is NOT gated on `depth_ok`** — and `VFR_HUD.alt` is where we read depth. So
   our depth number keeps arriving on a board that has declared its baro dead. That is safe
   only because the same `depth_ok` flag *also* refuses AUTO (`task_control_loop.cpp:107`
   and `:348` use the identical condition), so no closed-loop move ever runs on it. Read
   health from `SYS_STATUS`, never infer it from the presence of a depth value.

> **Warning: CORRECTED 2026-09-07. `FW_BEHAVIOUR_REV_REQUIRED` IS 10, NOT 2**
> (`srot_protocol.py:733`). The paragraph below was true when written and has
> been false since round 26, which is the dangerous kind of stale: it names a
> **safety floor**, and a reader who trusts it believes the host will fly a
> rev-2 board that it will in fact refuse. (The board itself now reports rev 14 —
> root `CLAUDE.md` §2 — but the *required floor* is still 10; read
> `FW_BEHAVIOUR_REV_REQUIRED` in source, not either number quoted from memory.)
>
> The floor was raised because revs 3-10 are **not** all additive, which is
> exactly what the original reasoning assumed: **rev 10 INVERTS YAW** and rev
> 13 requires ARMED for `SROT_MOVE`. A rev-2 board would take our yaw commands
> with the wrong sign. Raising the floor strands a vehicle that would
> otherwise turn the wrong way, which is the safety gain the paragraph said
> did not exist.
>
> Kept verbatim below, struck through, because the *reasoning* is the thing
> that was wrong and deleting it hides that.

~~**`FW_BEHAVIOUR_REV_REQUIRED` stays at 2, deliberately.** Rev 3's changes are additive for
this host, so a rev-2 board still runs it correctly; raising the floor would strand a
working vehicle for no safety gain.~~

**LEAK moved to `SYS_STATUS` extended health — and we cannot read it.** pymavlink 2.4.49's
`SYS_STATUS` has thirteen fields and no extensions, so the board's 40 bytes are parsed
against a 31-byte schema and the rest discarded; `onboard_control_sensors_health_extended`
is always `None`. Exactly the `ESC_STATUS(291)` trap in a new hat. The firmware therefore
keeps `NAMED_VALUE_FLOAT("LEAK")` as a deprecated duplicate and **the real fix is host-side**
(next section). `srot_protocol.SYS_STATUS_HAS_EXTENDED_HEALTH` records why, and a test fails
loudly when pymavlink catches up.

### Reading multiplexed `NAMED_VALUE_FLOAT` — why the reader hook is mandatory

The board rides `LEAK`, `WTEMP`, `STUNT_PRG`, `ATUNE`, `KILL`, `CURR` and `GAIN` on one
msgid, **all seven back-to-back inside a single 500 ms tick** (`mav_stream.cpp`, `iv_nvf`).
pymavlink keeps exactly one message per msgid. So by the time anything samples
`master.messages['NAMED_VALUE_FLOAT']`, the whole burst has already drained through the slot
and only the **last** name — `GAIN` — is left, and it stays there for the ~475 ms until the
next burst.

That means sampling the slot does not lose `LEAK` *occasionally*. **It loses it always.**
The uniform-lottery framing is wrong: the burst has a fixed order, and `LEAK` is first.

`SrotFC` therefore keeps its own per-name table with a freshness stamp, fed from
`auv_manager_node.reader_loop` — the only code that sees the names in between — via
`note_named_value()`. `_drain_named()` folds each message object **once**; that identity
check is load-bearing, because pymavlink never clears its slot and re-folding would re-stamp
a dead value as fresh forever, defeating the `max_age_s` the table exists to enforce.

### Bench findings, 2026-08-02 — measured on the vehicle, not inferred

The board was on the dev box inside the AUV, disarmed, thrusters off. Read-only.
**Two faults block the water test and one host bug was fixed as a result.**

**1. The Bar30 is producing NOISE, and the board reports it HEALTHY.**

```
30 samples over 6 s, still on a bench:   press_abs 317 .. 874 mbar   (sea level ~1013)
                                         WTEMP       6 .. 30 C
                                         VFR_HUD.alt +0.9 .. +6.8 m  (in air)
SYS_STATUS ABSOLUTE_PRESSURE health bit: SET  ("healthy")
```

This is **not** an offset and **not** a drift — it is per-sample garbage, the signature of a
bad I2C read / loose connector, and it matches the firmware team's own last-session note that
"the Bar30 stopped responding... I believe this is the sensor connector, not firmware."

The important part is **why rev 3's protection does not catch it.** The firmware validates
each sample against a deliberately wide plausibility band (~`[300, 40000]` mbar, chosen loose
so a judgement call cannot ground the vehicle). Every one of those readings is individually
inside the band, so `SCALED_PRESSURE2` keeps streaming, `WTEMP` keeps streaming, and the health
bit stays set. **A per-sample band is structurally blind to variance.** `bringup_check`'s
`_baro_noise_verdict` checks peak-to-peak over a window, which is the thing a board-side
pre-arm check (one sample) cannot do.

**2. That phantom depth SATURATES the depth controller — and it is the arming blocker.**

```
disarmed, stationary:   DEPTH_ERR -3.0 .. -6.7 m     DEPTH_OUT -1.00 (full scale)
                        MIX_VERT  -1.00              MIX_VSGN  4
```

The firmware team reported "on arming, props off, nothing commanded, the four VERTICAL
thrusters spun to ~3000 RPM while the horizontals idled correctly" and could not explain it.
This is the explanation, and it is fully determined by their own source:

`mixer.cpp`'s matrix is **block-diagonal** — motors 5-8 (vertical) are non-zero only in
**roll, pitch, throttle**; motors 1-4 (horizontal) only in yaw/forward/lateral. The throttle
column is `-1` for all four verticals. So a heave demand of `-1.0` becomes `+1.0` on every
vertical and `0` on every horizontal the instant the outputs go live. **Verticals at full,
horizontals idle** — the reported symptom exactly, with no residual mystery.

> A hypothesis worth recording as **refuted**: this was first attributed to the wiped `CAL_*`
> level calibration feeding a phantom tilt into the attitude loop (which also drives only the
> verticals). The live board says otherwise — roll `-0.81°`, pitch `+1.77°`, both small. The
> attitude loop is fine; the depth loop is not. Reading the board settled in one probe what
> source-reading had got wrong.

**3. Host bug found by the same probe: `get_battery()` was a coin flip.**

The board streams `BATTERY_STATUS` **twice** — id 0 (PM1 electronics) and id 1 (PM2 thruster
pack) — at 2 Hz each, and pymavlink caches one message per **msgid**, not per instance. A live
sample showed the slot alternating between **1.35 V and 14.74 V**. `/arati/state`'s battery
voltage was therefore whichever arrived last. Same failure as `NAMED_VALUE_FLOAT`, one layer
down; fixed the same way (`SrotFC.note_battery`, fed from the manager's reader thread).
`get_battery()` is now pinned to id 0 and `get_batteries()` returns both.

### Payload: the board owns the channel role, we only read it

Each PCA9685 channel's role is a **firmware parameter** — `SERVO{n}_ROLE`, n = PCA channel + 1
(`0` disabled, `1` PWM servo, `2` MOSFET/switch). **Measured on the vehicle 2026-08-02:
1-8 = SERVO, 9-16 = SWITCH.**

`arati_ws` drives **switch channels only**. The PWM channels are the on-board manipulator
arm, and firing one from a mission would move the arm mid-drop. `SrotPayload.fire()` therefore
reads the role from the board and refuses anything that is not `2`, **failing closed on an
unreadable role**.

**There is no host-side channel map at all any more (2026-08-03).** `fire(N)` addresses
BOARD channel N — the same N as `DO_SET_SERVO param1` and as `SERVO{N}_ROLE`. The old
`payload_fire_map` routed a "host channel" 1..4 onto a PCA channel; it bought nothing and
cost a second numbering to keep in sync by hand, whose failure mode is driving the arm.
`payload_fire_map` is now a **hard startup error** — silently ignoring it would be worse,
because its old numbers (1..4) are now valid board channels that on the default role layout
ARE the arm. `payload_channels:="9:torpedo_1"` supplies labels for the log and nothing else;
a stale label can mislabel a line but cannot misdirect a shot.

**The "1-8 arm / 9-16 switch" split is a DEFAULT, not a rule.** It is only the initial value
of `SERVO{n}_ROLE` (fw `params.cpp:368-371`: `(c < 8) ? 1.0f : 2.0f`), and every channel is
independently re-rolable from Bondor. Any host table encoding that split is wrong the moment
someone uses the feature — which is why we read all 16 roles at bring-up and print them.

**`fire()` returns a typed outcome**, not a bool: `FIRED` / `REJECTED_ARM_CHANNEL` /
`DISABLED_CHANNEL` / `DENIED` / `NO_ACK` / `BUSY` / `NOT_READY`, carried to a mission in
`Move.Result.final_value`. `FireState` now returns `FAILED` (not an unconditional `SUCCEED`)
when the shot did not go out, and the vision mid-hold fire logs a refusal at ERROR instead of
discarding it.

**Caution: `FIRED` means the board ACCEPTED the command, not that a solenoid moved.** The firmware
streams no actuator readback of any kind and its PCA9685 driver sets its health flag with no
I2C probe, so a physically disconnected expander ACKs exactly like a working one. This is the
strongest claim the wire supports.

**Warning: The board does NOT yet enforce the role contract — we do.** `DO_SET_SERVO` on a role-1
channel writes `servo_us` and returns `ACCEPTED` (fw `mav_commands.cpp:475-481`): it moves the
arm and reports success. Until `MAV_CMD_SROT_PAYLOAD_FIRE` lands (spec:
`TASKS_FROM_DUBURI_WS.md` §7), the host-side role read is the only interlock. Also unfixed
board-side: **no failsafe de-energises a latched payload channel** — leak, disarm and GCS-loss
all leave it energised, so the host's `finally` OFF is the only thing that clears it.

`DO_SET_SERVO` addresses a channel by its own number whatever its role, because the firmware
reads the µs as a LEVEL for a role-2 channel (`mav_commands.cpp:471-479`) — so one code path
covers both, and the role check is the only thing distinguishing them.

**Caution: `preflight_roles()` needs the reader thread running.** `get_param` reads the pymavlink
cache and never calls `recv_match()` itself, so with no reader every role reads `None` and the
payload reports UNREADABLE — indistinguishable from a mis-roled board. The manager starts the
reader before `_preflight_payload`; `test_the_reader_thread_starts_before_the_payload_role_read`
pins that ordering.

### A timed move is NOT voltage-independent (firmware, confirmed 2026-08-03)

`move_forward --duration N --gain G` is **purely timed** — no distance sensor, no estimate — and
at the firmware's shipped defaults **nothing compensates for battery voltage**. All three
mechanisms that would are off:

| Mechanism | Param | Default |
|---|---|---|
| slow per-thruster RPM trim | `THR_TRIM_EN` | **0** (recommended route; not water-validated) |
| mixer battery feedforward | `MOT_BAT_V_MAX` | **0** = off (also needs `ESPNOW_EN=1` + the 2nd board) |
| Pico closed-loop RPM | `RPM_LOOP` | **0** — deliberately, it oscillates in the stabilisation path |

Throttle commands **volts, not thrust** (`RPM ~ duty·V_batt/Kv`, `thrust ~ RPM²`): a T200 at the
same PWM makes 3.71 kgf at 12 V and 6.7 kgf at 20 V. **So the same `move_forward` travels
further on a full pack than a flat one**, and a mission tuned at the start of a session drifts
as the battery drains.

The firmware's `ALGORITHMS.md §11.1` used to promise the opposite ("the same distance every
run, full or low battery") on the strength of an RPM loop that is disabled. Corrected in
`srot-control-board` `fd563cd`. **Plan timed legs at a roughly constant state of charge, or
enable `THR_TRIM_EN` and tune it**, until we have a distance source.

### Display conventions — one rule: match the board

**Heading is `0..360` on every surface.** The board wraps it explicitly for both its OLED and
`VFR_HUD.heading` (`mav_stream.cpp:254-256`), and `SrotFC.get_attitude` / `Telemetry.yaw_deg`
already do the same (`% 360.0`). `ATTITUDE.yaw` is signed radians on the wire, and rendering
that raw printed `yaw -162.23°` next to the board's `heading 197°` — the same angle,
disagreeing by exactly 360, on adjacent lines. **Roll and pitch stay signed** (`CAL_LVL_R/P`
are signed radians; a 3° list to port is not a 357° list).

`srot_format.py` is the single definition of every conversion — `connect`, its dashboard,
`--json` and the manager's `[SROT ]` block all call it, so they cannot drift again. That
module and `srot_changes.py` are pure and unit-tested without hardware.

`connect` prints our heading beside the board's `VFR_HUD` copy on purpose: two numbers that
must agree, side by side, so a future drift is visible in one glance rather than after a dive.

### Absence, on a bare board

With the board alone — no thrusters, no Bar30, no 2nd board — most of the vehicle is
legitimately absent, and every one of these is a place a `0` would have lied:

| Field | Absent because | Trap |
|---|---|---|
| depth / pressure / `WTEMP` | no Bar30 | **Caution: `VFR_HUD.alt` is NOT gated on baro health** (`mav_stream.cpp:258`), unlike `SCALED_PRESSURE2`/`WTEMP` which *are* suppressed. The board streams `-0.000 m` with no barometer fitted at all, so read the `SYS_STATUS` health bit — never infer health from the presence of a depth value |
| `Vservo` / battery id 1 | `Vservo` **is** PM2, the thruster pack, which arrives over ESP-NOW from the 2nd board | absent ≠ 0 V |
| ESC temps | no Pico, no ESCs | an ESC reporting 0 °C is implausible → an all-zero temp row means nothing is attached. **RPM is different**: 0 RPM is legitimate for a stopped ESC, so only a *missing frame* is `--` |
| `DEPTH_OUT` / `DEPTH_ERR` | the depth loop does not run without a barometer | — |

`Vcc` is a **hardcoded `5000`** in the firmware (`mav_stream.cpp:328`), not a measurement — it
is labelled `(nominal, not measured)` so nobody debugs a 5 V rail off a constant.

An unwired PM1 pin **floats**: the change log caught it oscillating **1.20 ↔ 5.96 V** on the
bare-board bench. That is a floating ADC, not a pack, and it is exactly the kind of thing a
periodic snapshot shows as a plausible-looking single number.

### PlatformIO — we build the firmware now

`pio` 6.1.19 is installed in an isolated venv (`~/.platformio-venv`) so it cannot disturb the
ROS/`pymavlink` site-packages this workspace depends on:

```bash
~/.platformio-venv/bin/pio run -e esp32doit-devkit-v1   # the flight controller
~/.platformio-venv/bin/pio run -e pico                  # RP2350 thruster co-processor
~/.platformio-venv/bin/pio run -e second-board          # thruster-pack voltage TX
```

| env | built 2026-08-03 |
|---|---|
| `esp32doit-devkit-v1` | RAM 24.3%, Flash 29.6% |
| `pico` | (14m42s — RP2350 toolchain fetch) |
| `second-board` | (12s) |
| `groundstation-esp32`, `esp32_4way`, `esp32_4way_diag` | *"Nothing to build"* — **stale env definitions**, their `build_src_filter` points at `src/groundstation/` and `src/esp32_4way/`, which have never existed in that repo. Those sources live in `srot-ground-station/` and `srot-esc-flasher/src/esp32_4way/` |

**Warning: Build only. Do not flash without an explicit decision.** `app0` must stay at `0x10000`
(PlatformIO hardcodes the app offset and does *not* read it from the CSV — moving it makes
every upload land where the bootloader will not look), and the 20 KB → 128 KB NVS change means
`pio run -t erase` first, which **wipes the `CAL_*` block** — accel, mag and level calibration
plus detected motor directions, recoverable only from a Bondor parameter export.

### Host-side workarounds for firmware defects (see `srot-control-board/JETSON_FEEDBACK.md`)

> **Read `srot-architecture.md` first.** Most of this section is now history. The firmware
> answered nine of the eleven `JETSON_FEEDBACK` items in its Round 6 (`AUDIT.md` R35–R44), and
> the workarounds below have been **removed from the code**, not just annotated. The version
> gate is `srot_protocol.FW_BEHAVIOUR_REV_REQUIRED`; the board reports its own via
> `SROT_FW_BEHAVIOUR_REV` in `include/config.h`.

- ~~**`MOVE_STOP` does not brake**~~ — **FIXED in fw REV 2, and our brake is GONE.**
  The firmware now captures the outgoing leg's axis and speed *before* zeroing them and
  restores both into `PH_BRAKE`, so `MOVE_STOP` decelerates on its own.
  `SrotFC._brake_last_leg` **has been deleted**; `stop_motion()` is a bare `MOVE_STOP`.
  **Caution: This is the one change with a hull-relevant failure mode in BOTH directions:** run this
  host code against pre-REV-2 firmware and `stop` coasts again; run the old host code against
  REV-2 firmware and the hull is braked **twice** — a reverse leg on top of the board's own
  deceleration. Do not mix.
  **The interlock is `SrotFC.check_behaviour_rev()`**, which runs at connect and again inside
  `arm()`, and **refuses to arm** below `FW_BEHAVIOUR_REV_REQUIRED`. The board reports its
  revision in `AUTOPILOT_VERSION.middleware_sw_version` (request msgid 148); `0` means
  pre-2026-08-01 firmware and fails closed. Override: `allow_fw_behaviour_mismatch:=true`.
  `test_firmware_behaviour_rev_is_new_enough` checks the same number, but it **skips when the
  firmware repo is not checked out beside the workspace — i.e. it skips on the vehicle**.
  That is precisely why the runtime check exists.
  (The previous drift test could not catch this: it grepped the firmware's `Type::STOP` case
  for `abort()` and stayed **green** through the entire fix. Source-text greps across repos
  are not a version contract; a declared revision number is.)
- ~~**A failsafe mid-move never sends a terminal ACK**~~ — **FIXED in fw R35.** A failsafe now
  resolves the in-flight move with a terminal ACK instead of freezing `mv_active=true` and
  streaming `IN_PROGRESS` forever. `_ack_budget_s` is retained but **reframed as a backstop**:
  it is no longer the only terminator, so it does not have to be tight enough to be the
  liveness guarantee. (Separately fixed in fw R44, found on hardware: a resolved move could
  emit a terminal ACK *repeatedly* — ~100 ACCEPTEDs for one DIVE — because the completion path
  used `s_seq = 0` as its "already answered" sentinel and sequence 0 is a legal sequence. It
  now latches an explicit `s_resolved` flag. This bug predates the srot branch.)
- **A FIFTH ACK result exists** — `TEMPORARILY_REJECTED` (3) on a state-mutex miss, not in
  `JETSON_COMMS.md`'s four-result table. Treated as terminal + reported as retryable.
- **Depth sign** — `VFR_HUD.alt` already arrives NEGATIVE-below-surface (our convention).
  We were negating it a second time, which made `/arati/state.depth_m`
  positive when submerged and silently disabled every depth guard in the stack (they all
  compare against a negative constant, so none of them errored — they just stopped firing).
- **pymavlink's DEFAULT dialect is MAVLink *1* (`dialects.v10.ardupilotmega`), where
  `ESC_TELEMETRY_1_TO_4`/`_5_TO_8` (11030/11031) DO NOT EXIST.** Measured in-vehicle: the
  board's ESC frames arrive and are reported as `UNKNOWN_291` / `UNKNOWN_11030` /
  `UNKNOWN_11031` — zero RPM that looks exactly like an ESC or wiring fault. `MAVLINK20=1`
  must be set **before** pymavlink is imported. `fc/srot_fc.py` does it at import, so
  importing the driver on its own (`bringup_check`, a test, a script) never silently loses ESC
  telemetry.
  The drift test now asserts against `mavutil.mavlink.mavlink_map` — **the map the vehicle
  actually decodes with** — not against the `dialects.v20` module, which is a different
  object and was passing while the runtime path decoded nothing.
- **`ESC_STATUS` (291) is in NO pymavlink dialect** (upstream removed 290/291 from `common`),
  and pymavlink drops unknown msgids **silently**. This finding was correct and still stands —
  but the firmware now **also** emits `ESC_TELEMETRY_1_TO_4`/`5_TO_8` (11030/11031), which
  decode fine, so the fallback you already wrote is live. **`/arati/esc_rpm` is now
  published** (`_publish_srot_telemetry`), and LEAK is surfaced on an edge latch rather than
  per-tick spam. Note `MAV_CMD_SET_MESSAGE_INTERVAL` needs msgid 291 as a *number*:
  `mavutil.mavlink.MAVLINK_MSG_ID_ESC_STATUS` **does not exist** and referencing it is an
  `AttributeError` at import, so `srot_protocol.MSG_ID_ESC_STATUS = 291` is a literal.
- **`NAMED_VALUE_FLOAT` multiplexing is a real hazard** (your finding, and a good one):
  pymavlink caches exactly one message per msgid, so with MV_STATE / LEAK / WTEMP / GAIN all
  riding NAMED_VALUE_FLOAT, whichever arrived last wins and **LEAK detection is
  probabilistic**. Not yet fixed either side. Firmware proposal: move LEAK onto `SYS_STATUS`
  sensor-health bits, where it is a dedicated bit that cannot be overwritten by a temperature
  reading. Say the word and it lands.
- **params may not have persisted before firmware `8cb4203`** (fw R14: the NVS partition
  was too small, writes silently failed). Assume `set_default_gain()`'s `JS_GAIN_DEFAULT=1.0`
  never stuck → `MANUAL_CONTROL` at half authority. **Reflash + read back `GAIN`.**

## Status

The live status — what is verified, what is built, what water and the firmware still have
to decide — is [`ROADMAP.md`](../ROADMAP.md), the one status file. The integration history
(the srot branch, the merge to main) is in `git log`.

Cross-repo rules: [`cross-repo-contract.md`](cross-repo-contract.md) (mirrored as `AGENTS.md`
in each sibling repo).

## Battery compensation: the same demand is the same thrust

With `MOT_BAT_V_MAX` set (16.8 on our board) the firmware divides each thruster's duty by
the pack's fraction of full (srot #131), so a demand gives the same thrust as the pack drains.
The thruster-pack voltage comes from the power board over ESP-NOW.

**Key point:** nothing is capped on a full pack. A low pack is given more duty, and what it
cannot reach is cut by the allocation, not by one thruster.

| what | state |
|---|---|
| thrust equals demand at 16.8, 14.8 and 13.2 V; a trapezoid and an S-curve leg travel the same distance on any pack | RUNS TODAY on the control bench, through the firmware's own `oneToDshot` (`tools/bench/control_bench/test_pack_independent_motion.py`). Switched off, the same leg at 13.2 V falls more than a tenth short |
| a low pack's cut is scaled across the group and shows in `MIX_SAT_H/V`; a lost voltage source holds its value while armed; the board reports `BAT_COMP` | firmware [srot #143](https://github.com/Compasless/srot-control-board/pull/143), merged 2026-12-08 (a non-finite voltage is treated as a missing source). BUILT, NEVER FLOWN: not flashed |
| the manager's `battery_compensation` health line | reads `BAT_COMP`: unknown on a board flashed before #143, degraded when 0 (off), ok with the pack fraction |
| pack voltage from the ESCs as a second source | upstream ask, [srot #144](https://github.com/Compasless/srot-control-board/issues/144) |

**Warning: not measured on our thrusters.** The bench proves the arithmetic, not the
motor. Compensation is exact if thrust depends on duty and supply voltage only through their
product; the curve's `MOT_THST_EXPO` does not enter into it (it decides whether half the demand
is half the thrust, a separate question). `tools/bench/thrust_voltage_law.py` is the load-cell
test for both, with its pass and fail bars written before the run: `--plan` prints the
procedure (three supply voltages, nine duties, each direction, about ten minutes), and scoring
a CSV fits the voltage exponent and the curve and checks the fit against a voltage it was not
given. With propellers off, the bench session can check the premise only: at a fixed demand,
RPM should not move when the supply voltage does.

## Whole-chain bench, 2026-12-09: the first armed run of this stack

Kutum, the board, the power board, the ESCs and four motors, propellers off, a
person on the kill switch, the hull resting at about 22 degrees of pitch. The
board carried `esp32-arati7-fused-distance` built from firmware main at 34ffecd
(revision 16) with `FRAME_CLASS` 3. **This is a bench result. Nothing here was in
water**, and an in-air depth target says the loop pushes the right way, not that
it holds a depth.

| what was checked | what was seen |
|---|---|
| the frame the board flies | boot banner `Frame: arati7, 6 DOF`, `AUTH sw1.99 su1.00 hv3.99 pi0.52 rl0.23 yw0.35`. `FRAME_ACT` is sent at boot only, so `bringup_check` run later says "requested but not confirmed" (firmware PR srot #147 sends it every cycle) |
| capabilities announced | `MOVE_CAP` 1, `MC_EXT` 3, `DIST_CAP` 1, `FLOW_CAP` 1, `BAT_COMP` 0.851 at 14.3 V (14.3 / 16.8) |
| which outputs have an ESC | 1 to 4 answer; 5 to 8 have none. Outputs 1 and 3 reach about 6 700 rpm at 20 %; **outputs 2 and 4 never read above 200 rpm** and the board logged `Thruster 2 LOST telemetry` and `Thruster 4 STALLED`. The owner's answer: those two ESCs are not flashed yet |
| the mixer against the table | `drive` in STABILIZE at 25 %: sway turned output 1, heave output 3, surge neither of 1 to 4 (surge is output 5). Matches `ARATI7_T` for what four outputs can show |
| the kill switch while armed | the manager disarmed, the board confirmed, `arm` was refused with the power-cut reason and a move with "disarmed"; after release it armed again |
| `DEPTH_HOLD` | entered; `DEPTH_OUT` and the depth error start being reported |
| `set_depth` -0.5 m, hull in air | error -0.50 m, `DEPTH_OUT` to -0.34 (down), and the verb **failed with a timeout** as it should |
| `DEPTH_HOLD` to `AUTO` and back, live barometer | three times (`set_depth`, `move_forward`, `yaw_left`), no reset. The crash of 2026-08-07 did not recur on the bench at this revision |
| `move_distance` with no flow source | refused in MANUAL by the host; from DEPTH_HOLD denied by the board: "DIST needs DEPTH_HOLD and fresh velocity" |
| Ctrl-C on the manager while armed | the board was left disarmed |
| the manager killed outright while armed in `DEPTH_HOLD` | about 5 s later `Failsafe: surfacing (companion lost)` and SURFACE; 5 s after that `Failsafe: surfaced - disarmed`. `COMP_SEEN` 1 |
| the other board verbs, from `DEPTH_HOLD` | `move_left`, `move_right`, `move_back`, `move_arc` and `pause` completed; `turn` and `style_roll` timed out on a hull that cannot move and failed; `drive` with pitch and roll was accepted (`MC_EXT` 3); `surface` reached SURFACE and `stop` after it was not sent |
| `motor_test` in STABILIZE | turned output 3 at 4 020 rpm beside the output under test, from the attitude loop. The verb now refuses outside MANUAL |

**Not checked:** output order and rotation sense on the hull (numbering is not
decided), outputs 5 to 7, the cameras and the flow chain (none connected),
pack-independence at two voltages, anything in water. `FRAME_REVERSE` is still 1
and the `MOT_n_DIRECTION` values are those of the old vehicle; both are decided
with the thruster numbering. `MIX_VERT` and `MIX_VSGN` read 0 on this frame: the
firmware probes outputs 5 to 8, the old vehicle's verticals. Firmware main from
`01f03a4` projects each of the active frame's vertical thrusters onto vehicle-up
and adds `MIX_ZSUM` and `MIX_ZNUM`; not yet read on our board, which has not been
flashed with it.

Raw logs and both parameter snapshots are on Kutum under
`~/arati/runs/bench-20261209/`.

### Afternoon, 2026-12-09: the output map, the kill latch and firmware 317988c

Same bench, hull level within 10 degrees, thruster power on, a person on the
switch. Motors on outputs 1 and 3 only (our ESC firmware); the ESCs on 2 and 4
answer and turn nothing; 5 to 8 are not attached. **Bench, not water.**

| what was checked | what was seen |
|---|---|
| output to ESC (`tools/pool/srot_gate0.py map`, 15 % for 2 s each) | output 1 turned channel 1 only (5 818 rpm), 3 turned 3 only (6 005), 4 read 337 on 4, the rest none. No output turned a second channel. Each was below 300 rpm 0.18 to 0.43 s after the last keep-alive |
| the mixer in MANUAL (`srot_gate0.py axes`, 30 %, 4 s legs) | sway and yaw turn output 1 (6 890 and 8 000 rpm, both signs), heave output 3 (8 300, both signs), surge neither. The `ARATI7_T` order for the four wired outputs |
| reversal | with 2 s legs sway minus and heave plus read near idle: an unloaded motor still coasting from the previous leg took over a second to reverse. 4 s legs are symmetric |
| `drive` in DEPTH_HOLD | output 3 turned through every leg, surge and yaw included: the board levels a hull resting at -10 degrees of pitch. A bench drive in a holding mode cannot show what one axis demand does; MANUAL can |
| thruster power cut while a host keeps demanding, firmware before 354d935 | the board stayed armed and accepted every keep-alive with the power off. Nothing restarted at power-up under a constant demand, which is the ESC refusing to start, not a latch |
| the same, on 317988c | `Thruster power cut - outputs inhibited` and every keep-alive refused from the cut; output 1 under 300 rpm in 0.28 s; after power returned `Thruster power restored - disarm to re-arm` and 0 rpm to the end of the 30 s demand. The board saw the cut 0.5 s before the host's `KILL` changed |
| the flash | full 4 MB backed up first (on Kutum, `backup-pre317988c.bin`), partition table byte-identical, app only at 0x10000, hash verified, all 241 parameters unchanged |
| the vertical probe on 317988c | `MIX_VERT` 1, `MIX_VSGN` 4, `MIX_ZSUM` 3.988, `MIX_ZNUM` 4, `FRAME_ACT` 3, `ESC_PRES` 15 |

**Caution:** the board's `CFG` line gives effective directions
`-1,1,1,1,1,1,1,-1` while `MOT_1..8_DIRECTION` read `-1,1,1,1,-1,-1,-1,1`:
stored motor-detect signs flip outputs 5 to 8 (firmware #34). They take effect
the moment those outputs are wired, so read the `CFG` line, not the parameters,
when the remaining thrusters go on.

Still open: which physical thruster each output drives and its rotation sense,
the bow reference, and outputs 5 to 7. Evidence is on firmware #82 and #41.
Raw records are on Kutum under `~/arati/runs/bench-20261209b/`.

## First water, 2026-12-14: driven by hand, on ropes

Water polo swimming pool, Bangladesh, about 20:34 to 22:06. Firmware `6135a88`, `FRAME_CLASS` 4,
`FRAME_REVERSE` 0. The pilot drove from **Bondor**; Kutum relayed the link and recorded. Arati's manager was
started once, disarmed, and stopped before the driving. **Nothing here tests a Arati verb, `AUTO`,
a mission or vision in water.** Numbers and method: [measured-bars](../measured-bars.md) §122.

| time | what was done | what was seen |
|---|---|---|
| 20:08 | each motor alone, from Bondor | M1, M4, M6, M7 named as lift, M5 as forward by the pilot. M4 to M7 directions changed: `-1,1,1,-1,1,1,1,1` |
| 20:38 | first armed drive | yaw swung both ways at 99 % effort and pulled the pack below 13.2 V; the failsafe surfaced it. Yaw effort capped |
| 21:13 | STABILIZE, then 23 s of `DEPTH_HOLD` | level and on heading. The depth loop ran closed for the first time on this hull: 0.17 to 0.33 m around a 0.21 m target, with its output changing sign about every second. On a rope, so not a grade |
| 21:29 | hull hung on ropes | 147 s of STABILIZE; sideways sticks rolled it 10 to 14 degrees |
| 21:33 | roll gain doubled | less roll under a sideways stick |
| 21:53 | tether out, driven over LoRa | armed and held level for 57 s. The radio dropped under water; `GCS link lost` started the surfacing, then thruster power was cut |
| 21:59 | turned by hand | yaw comes back in about a second, then sits a few degrees off |
| 22:03 | tilted by hand | it sat at 15 to 25 degrees, held with a rope, and came back when let go. The low-battery surfacing that followed ran over two minutes with the rope still holding it, so it did not come up |

**Which way each axis pushes.** Roll, pitch and yaw corrections turned the hull the right way, and the up stick
raised it. Forward is the pilot's report. **Left against right was not recorded**: a yaw turn
cannot show it, so look for it first next time.

**`DEPTH_HOLD` to `AUTO` was not tried.** The 2026-08-07 crash stays open for water.

## Second water, 2026-12-15: Arati's own missions, untethered

Water polo swimming pool, Bangladesh, about 19:15 to 21:31. arati_ws `5ebcbc15` on Kutum. The
firmware was flashed at the pool to branch `pool-1215-flash`: main `fd4ce39` with srot #191
(`DEPTH_FLTE`, `DEPTH_SLEW`) and #192 (the `DEPTH_HOLD` carry into `AUTO`). Numbers and method:
[measured-bars](../measured-bars.md) §124. Recording:
`docs/evidence/recordings/2026-12-15-untethered-auto.csv`.

| time | what was done | what was seen |
|---|---|---|
| afternoon | depth hold in `DEPTH_HOLD`, gains tuned live against the PID trace | `MOT_SPIN_MIN` 0.15 made the vertical pair bang-bang; 0.03 fixed it. The jerks left were mostly the D term on pressure noise (measured-bars §125) |
| 20:33, 20:35 | every board verb for 1.5 s, tethered | the target ratcheted 0.20 to 0.39 m and the 0.4 m shield tripped: each `DEPTH_HOLD` to `AUTO` entry reset the target. Fixed in firmware (#192) and flashed |
| 20:55 | mock video mission, tethered | every step completed; kill switch at the end |
| 21:02 | the same, untethered, 5 s countdown | every step completed; a 180 of two relative 90s came out 184 degrees |
| 21:11 | turn check at `ATC_ANG_YAW_P` 3.5 | worse: 9 degrees over and a stall; reverted to 6 |
| 21:16 | video 1, untethered: 7 s, 180, 7 s, 180, 5 s, hold | legs within 0.4 degrees; each 180 about 3.7 long |
| 21:23, 21:29 | videos 2 and 3, turns to absolute headings | each 90 within 1.0 to 2.4 degrees; the kill switch came during the last leg both times |

Every board verb ran in water on 2026-12-15, tethered, 1.5 s each at 20 % (the 20:35 verb test:
`move_forward`, `move_back`, `move_left`, `move_right`, `yaw_right`, `yaw_left`, `drive`, each
completed). How far each moved was not measured: no flow ran. What is still not tested in water:
vision, the velocity estimate, the position filter, any move by distance, `stop`, style, arc,
an absolute `turn` other than the 90s of videos 2 and 3, and the surface command under power (each
run ended with the kill switch and the hull floating up). The mission log's `err=+0.000` for every
`set_depth` is fixed: the error is measured from the target, NaN where nothing measured it (#751).

### What the two days taught

From the 2026-12-14 hand-driven night (*First water*) and the 2026-12-15 missions. Each line names
the evidence; the numbers are in measured-bars §122 and §124 and the session archives.

- **The hull is top-heavy submerged.** A fit of the clean 0.2 m hold (no rope) gave a negative
  restoring term in roll and pitch, about -4 to -10 rad/s² per radian, a control authority of about
  100 rad/s² per unit output in roll and pitch and 60 in yaw, and about 100 ms of delay. The roll
  wobble at 0.88 s sits at the rate loop's crossover. Moving weight down or foam up is a hardware
  ask; the rate gains (`ATC_RAT_RLL_P` 0.035, `ATC_RAT_PIT_P` 0.045) are tuned around it.
- **Bang-bang had two causes, both in the depth path.** `MOT_SPIN_MIN` 0.15 put every vertical
  thruster on a 15 % floor, so any demand jumped from off to 15 %; and `DEPTH_D` times a noisy
  pressure rate reversed the four verticals 5 to 6 times a second. `MOT_SPIN_MIN` 0.03 ended
  the first; `DEPTH_D` 1.0 to 0.4 cut the reversals to 3.8 a second, and 0.2 flew. What jerk remained came mostly from the D term on pressure
  noise, not from P (measured-bars §125); srot #193 fuses the ICM into the depth rate for it.
- **A board without srot #192 cannot fly a mission.** Each `DEPTH_HOLD` to `AUTO` entry reset the
  depth target to the depth of the moment and zeroed the integrator that was holding a heavy hull,
  so every verb sank it a little deeper (0.20 to 0.39 m in one verb test). Both pull requests are
  merged since 2026-12-16; firmware main is the tree that swam.
- **Turns.** Two relative 90s measure the second from where the first stopped, so their overshoots
  add (184 degrees for a 180). Turning to absolute headings taken from the first leg ended each 90
  within 1.0 to 2.4 degrees. A softer heading gain (`ATC_ANG_YAW_P` 3.5) made it worse; the yaw
  integrator (`ATC_RAT_YAW_I` 0.05) winding through a turn is the leading suspect, untested.
- **Straight legs hold heading, not track.** 7 s legs at 20 % moved the heading less than 0.5 degrees;
  sideways drift was not measured because no flow ran.
- **Zero depth at the float line, every session.** Floating read +0.22 m before zeroing, so SURFACE
  (target 0) pushed up at full power forever and drained the pack; after zeroing it read -0.01 to
  -0.04 m.
- **Floating untouched, the hull reads 0.10 to 0.17 m deep.** Every mission's `mission_reset`
  re-zeroes the barometer while the hull is being readied; after each run, floating free and
  disarmed, it read -0.10 to -0.17 m for minutes, back to about 0 only when handled for the next
  start (recording, 20:55 to 21:31; already -0.11 at 20:55, before that day's first mission zero).
  So the barometer most likely sits about 0.15 m under the waterline of a floating hull, and a
  SURFACE target of 0 is above where the hull floats: that fits SURFACE pushing up at full power
  and stalling at 0.13 to 0.21 m on 2026-12-14. Not settled: handling at the moment of zeroing can
  shift it too. Zero once with the hull floating untouched, and ask the board for a surface target
  at the float depth (bead arati-dy1).
- **The hull is buoyant, about 10 cm/s up after a disarm at 0.4 to 0.5 m** (7 of 7). Disarming is a
  faster, gentler way up than SURFACE under power, which rose 3 to 4.5 cm/s with the nose up to 31
  degrees.
- **Never command as 255/191 without that ID's heartbeat.** A script that sent `MANUAL_CONTROL` as
  255/191 with no heartbeat made the board declare its companion lost (`FS_GCS_COMPID` 191):
  SURFACE, full vertical thrust, a power cut. The manager sends its own heartbeat.
- **LoRa does not reach below about 0.2 m.** 100 % at the surface, drops of up to 4 s from 0.2 to
  0.3 m down; drops under 5 s reset the link-loss timer, so the failsafe fires late.
- **The kill switch works.** Five missions ended with it: thruster power cut, `SROT_MOVE` refused,
  SURFACE, disarmed, the hull floated up.

## Third water, 2026-12-18: the video runs, untethered, and the first control A/Bs

Four untethered takes of the video route (0.2 m, two 7 s legs, two 180s as 90s, a held
depth until the kill switch), then tests of every board verb not yet flown. Firmware: srot
#214 (ESC witness for the kill state), #215 (dive arrival on the fused depth rate) and #216
(the reversal gate), flashed from their branches. Logs: `~/arati/runs/` on Kutum
(`video_take1..4.log`, `ctrl_untested_take1.log`, `legs_ab_take1.log`, `tune_ab_run1.log`)
and the board tlogs with `CTRL_TRACE` 1.

- **ESP-NOW does not reach through water.** The kill state went UNKNOWN about 2 s into every
  dive and the board inhibited its outputs. #214 lets the ESCs' own telemetry witness thruster
  power while armed after a fresh CLEAR (`KILL_ESC_WIT` 1); no inhibit after it.
- **`set_depth` never arrived** because arrival differentiated raw Bar30 depth (2 cm noise)
  over 100 ms. #215 uses the fused rate and a 5 cm band; every dive since arrived within 1.5 cm.
- **The roll and pitch shake was the depth loop.** The heave output buzzed at 1.7 Hz, 59 % of
  its power at 1 to 3 Hz, through the four off-centre vertical and roll thrusters (correlation
  0.75 to 0.97). `DEPTH_VEL_P` 2.0 to 1.0 and `DEPTH_SLEW` 2.0 to 0.3 took the hold to depth
  1.1 cm sd, roll ±0.9, pitch ±0.7 degrees, no reversals. Raising the roll and pitch gains first
  did not help: the cause was upstream of them.
- **Gains flown:** `ATC_RAT_RLL_P` 0.13, `ATC_RAT_PIT_P` 0.12, `ATC_RAT_RLL_I` 0.05 (was 0.015:
  the pusher's torque rolled every 7 s leg -2 to -4 degrees; after, -0.7 to -1.5),
  `MOT_SPIN_MIN` 0, `MOT_REV_HYST` 0.04, `THR_TRIM_EN` 1 (no measured effect in one run).
- **Turns.** Relative 90s turned 88.6 to 90.0 degrees each; absolute `turn` ended within 0.05 to
  1.8 degrees. Without `ATC_RAT_YAW_FF` (0.08) the finals were 0.6 to 1.5 degrees, so it stays.
- **`TRIM_EN` 1** steadied roll and pitch to ±0.6 but loosened depth (1.4 cm sd, 7.6 cm p2p)
  and the crew saw it; it is off again. One run each: an indication, not a measurement.
- **Legs hold heading, not track.** Heading moved under 0.8 degrees per leg, but the hull crabs
  left or right; the lateral pair holds ±0.07 to 0.11 against each other all the time. Nothing
  on the hull measures sideways motion without the downward camera's flow.
- **Localization without flow diverges**: 12 m by the end of the dive, 934 m by the end, sigma
  163 m, with zero-velocity updates and the demand aid on. It needs flow or a prop anchor.
- **`surface()` disarmed under water.** It counted -0.17 m as surfaced (a 0.20 m margin, never
  measured), and the hull, heavier than water, sank to the floor. `SURFACED_M` is 0.06 now.
- **Zero depth at the float line before every run.** Unzeroed, the float read +0.16 m; the
  deck missions call `calibrate_depth` before the countdown.

### The video runs, in detail

The qualification video is the route the owner set on the day: from the surface, dive to 0.2 m
and hold, forward 7 s, wait, turn 180 degrees clockwise as two 90s, wait, forward 7 s back, turn
180 again, then hold 0.2 m until a person shows the kill switch. It flew untethered five times:
once at 19:33 and then four takes from 20:25, the four the camera crew filmed. Take 2's footage
was lost on the camera side; its run was as clean as the others.

**The mission file.** `~/arati/deck/missions/mock_video_2.py` on Kutum, started detached so a
pulled tether cannot end it: `nohup ... mission mock_video_2 --blackbox`. In order, the commands
it sends:

| step | command | where it runs |
|---|---|---|
| 1 | `mission_reset` | host: clears a stale latch, leaves SURFACE for STABILIZE |
| 2 | `countdown(15)` | host: 15 s to pull the tether, on the terminal and on Batighor's Vitals (`/arati/mission/countdown`) |
| 3 | `arm` | board, after its arming checks (kill state CLEAR, barometer healthy, behaviour revision 20) |
| 4 | `set_depth(-0.2, settle=2)` | board: `SROT_MOVE` dive, arrives when within 5 cm and still for 300 ms, then held 2 s |
| 5 | `move_forward(7, gain=20)` | board: 7 s at 20 % on the axial pusher, heading and depth held |
| 6 | `pause(1)` | board: hold in place |
| 7, 8 | `yaw_right(90, settle=0.5)` twice | board: two relative 90 degree turns, depth held |
| 9 | `pause(1)` | board |
| 10 | `move_forward(7, gain=20)` | board: the leg back |
| 11, 12 | `yaw_right(90, settle=0.5)` twice | board |
| 13 | the hold | nothing is sent: the finished move hands the board to `DEPTH_HOLD` with its target and integrator, which holds 0.2 m continuously. The mission polls `/arati/state` and ends the hold when the board reports disarmed (the kill switch), or after 5 min |
| 14 | `surface`, `disarm` | the mission's `finally`, which runs whatever happened before it |

An earlier version held with repeated 10 s `pause` moves; each re-entered `AUTO` and disturbed the
depth, so the hold now sends nothing.

**The chain, from the file to the water.**

1. **Arati on Kutum** (Raspberry Pi 5). The mission runner turns each command into one goal on
   the `/arati/move` action. `auv_manager_node`, the only process that talks to the board,
   executes it through the `arati_control` facade and `SrotFC`: MAVLink 2 over the USB-C cable
   (through `srot-router` on Kutum, 115200 baud), sent as system 255, component 191, with a 2 Hz
   heartbeat for the whole armed session. Every board move is one `SROT_MOVE` command (31000).
2. **Hengla on the SROT board** (ESP32, control loop at 500 Hz on core 1). `SROT_MOVE` enters
   `AUTO`, and every primitive closes the depth loop: a position loop feeding a velocity loop
   (`DEPTH_POS_P` 1.0, `DEPTH_VEL_P` 1.0, slew 0.3) on a depth fused from the Bar30 and the ICM
   accelerometer (`DEPTH_EST_W` 3). Heading and attitude run as an angle loop over a rate loop
   (roll P 0.13, pitch P 0.12, yaw feed-forward 0.08) on the magnetometer-referenced heading
   (`MAG_YAW_REF` 1). A dive arrives on the fused vertical rate (srot #215); a finished move
   hands over to `DEPTH_HOLD` with its target and integrator (srot #192).
3. **The mixer and the thrusters.** Frame 4 maps the six axis demands to the seven thrusters; a
   reversal gate stops a thruster rather than flick it through zero on a small opposite demand
   (`MOT_REV_HYST` 0.04, srot #216); bidirectional DShot goes through the RP2350 to the Bluejay
   ESCs, and each ESC's RPM telemetry comes back.
4. **The kill switch.** The power board sends the kill state over ESP-NOW, which dies under about
   0.15 m of water. While armed after a fresh CLEAR, the ESCs' own telemetry now stands in for it
   (`KILL_ESC_WIT` 1, srot #214), so the outputs stay live underwater. Rakib's kill cuts thruster
   power, the ESCs go silent, the board inhibits its outputs and disarms; the mission sees the
   disarm, ends the hold and runs its `surface` and `disarm`.
5. **What recorded it.** The board's MAVLink log on Kutum with `CTRL_TRACE` 1 (a 20 Hz trace of
   every demand, rate and angle target, attitude, depth and thruster command), the session bag,
   the blackbox verdict for each run, and the mission's own log.

**Each take, as the board reported it.** Headings are absolute; each 90 is the difference.

| run | dive (target 0.2 m) | legs | the four 90s, as headings | each 90 |
|---|---|---|---|---|
| 19:33 | 0.203 m | 0.195 / 0.192 m | 95.0, 184.4, 272.8, 2.1 | 89.4, 88.4, 89.3 |
| take 1 | 0.193 m | 0.200 / 0.194 m | 87.5, 177.4, 266.0, 355.4 | 89.9, 88.6, 89.4 |
| take 2 | 0.189 m | 0.188 / 0.227 m | 86.4, 175.9, 264.5, 353.9 | 89.5, 88.6, 89.5 |
| take 3 | 0.208 m | 0.190 / 0.203 m | 87.7, 177.7, 266.5, 355.8 | 90.0, 88.8, 89.4 |
| take 4 | 0.185 m | 0.210 / 0.185 m | 85.5, 175.1, 264.4, 353.9 | 89.6, 89.3, 89.5 |

In the 19:33 run's control trace, depth held within about 1 cm and roll and pitch within about
1 degree through the legs, the turns and the final hold, with almost no thruster reversals; the
kill cut power at once ("Thruster power cut - outputs inhibited") and the board disarmed 0.5 s
later. The first 90 after each leg is the shortest of the four.

**Caution:** the depths in the video runs are the board's readings. The barometer had not been
re-zeroed since the afternoon and the floating hull read +0.16 m, so the real depth was about
0.35 m. The deck missions now zero it at the float line first.

**The parameter set the video flew.** `DEPTH_VEL_P` 1.0, `DEPTH_SLEW` 0.3, `DEPTH_EST_W` 3,
`ATC_RAT_RLL_P` 0.13, `ATC_RAT_PIT_P` 0.12, `ATC_RAT_RLL_I` 0.015, `ATC_RAT_YAW_FF` 0.08,
`MOT_SPIN_MIN` 0, `MOT_REV_HYST` 0.04, `KILL_ESC_WIT` 1, `THR_TRIM_EN` 0, `TRIM_EN` 0. Firmware:
main with srot #214, #215 and #216 on their branches (behaviour revision 20, `FRAME_CLASS` 4).

### Every mission that ran on 2026-12-18

| mission | runs | what it was for | result |
|---|---|---|---|
| `depth_check` | several, tethered | arm, dive to 0.2 m, hold, surface | found the ESP-NOW kill inhibit and the dive that never arrived; both fixed in firmware the same evening |
| `hold_03` | several, tethered | dive to 0.3 m and hold, for live tuning | found the depth loop shaking roll and pitch; the hold reached 1.1 cm sd, roll ±0.9, pitch ±0.7 degrees |
| `mock_video_2` | 5, untethered | the qualification video | every run completed; the table above |
| `ctrl_untested` | 1, untethered | sway left and right, back, absolute turns to 90 and 270, a 6 s arc, a 4 s `drive` leg, down to 0.4 m, surface | every step completed; turns 90.3 and 270.0 degrees; found `surface()` disarming under water |
| `legs_ab` | 1, untethered | four 7 s legs on absolute headings after `ATC_RAT_RLL_I` 0.05 and `THR_TRIM_EN` 1 | roll in the legs -0.7 to -1.1 degrees (was -2 to -4) |
| `tune_ab` | 1, untethered | a 30 s hold, four absolute 90s, two out-and-back pairs, with `TRIM_EN` 1 and no yaw feed-forward | depth 1.4 cm sd (worse), roll and pitch ±0.6; both changes reverted; localization diverged without flow |

The mission files and the scoring scripts are on Kutum and are collected at the next connection
(bead `arati-n1l`), with the board logs, so the water registry can cite a recording.
