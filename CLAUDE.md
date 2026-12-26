# Arati — the AUV autonomy stack

> **Project**: Arati — an independent ROS 2 control / mission / vision stack for autonomous underwater vehicles.
> **This codebase**: `arati_ws`. **Default platform**: the **SROT board** (firmware
> **Hengla**) + **Raspberry Pi 5 with a Hailo-8 AI HAT**.
> The workspace is `arati_ws` and the ROS graph is `/arati/*`: every producer and consumer
> moves together, so a name is never changed in one place alone.

**Read first, in this order:**

| Document | What it gives you |
|---|---|
| [`docs/the-shift.md`](docs/the-shift.md) | the architecture from first principles: why reflexes live on the board and thinking on the Pi |
| [`docs/capability-map.md`](docs/capability-map.md) | every capability with its evidence and an honest verification state |
| [`.claude/context/ROADMAP.md`](.claude/context/ROADMAP.md) | **the one status file** — where we are, what is left, what is blocked |
| [`.claude/context/packages/`](.claude/context/packages/README.md) | one page per package |
| [`.claude/context/BUGS.md`](.claude/context/BUGS.md) | **the single defect register** |
| [`.claude/context/README.md`](.claude/context/README.md) | **the book** — every context doc, in reading order |

**Precedence:** if anything here contradicts `src/`, the code wins. If a doc contradicts a
measurement, the measurement wins — and both belong in
[`measured-bars.md`](.claude/context/measured-bars.md).

**Three states, never blurred.** Say which one you mean:
**RUNS TODAY** (on the bench / on footage) · **BUILT, NEVER FLOWN** · **BLOCKED** (on
hardware, water, or a firmware merge). **The current platform was first in water on 2026-12-14,
driven by hand from Bondor in STABILIZE, on ropes** (measured-bars §122; the record is
`srot-integration.md`, *First water*). **On 2026-12-15 Arati's own missions drove it, four of
them untethered**: the manager, the mission runner and the board's `AUTO` moves (arm, dive to
0.2 m, forward legs, 180 degree turns, hold, kill switch), holding 0.20 to 0.21 m on average
(measured-bars §124; *Second water* in `srot-integration.md`). **No vision, localization or
position control has run in water**: those missions steered on the board's depth, heading and a
clock. The board had been in before: on 2026-08-06 and
2026-08-07, in the old Dubomini hull, driven by the firmware team's own tools (their commits
`09d0033`, `f533bd2`; our record is `srot-integration.md`, *IN-WATER 2026-08-06*). So has the
Duburi stack this repository began as, at RoboSub 2026 on a Pixhawk vehicle (kept at the tag
`last-with-pixhawk-and-sim`). Each event and its
evidence is in `docs/evidence/water.json` (the page is `lineage.md`, generated); a water status
belongs to the platform it was earned on and is never inherited.

---

## 1. The vehicle

| Part | What |
|---|---|
| Flight controller | **SROT board**, firmware **Hengla** — ESP32 (dual core) + RP2350 Pico |
| Control loop | **500 Hz** on ESP32 core 1 (sensors, control, DShot). Core 0: MAVLink 100 Hz, LoRa/SD 20 Hz, display 30 Hz |
| Companion | **Raspberry Pi 5 + Hailo-8 AI HAT** (ROS 2 Jazzy on the vehicle; Humble on dev boxes) |
| Link | **one USB-C cable**, MAVLink 2 at 115200, compid **191** (`MAV_COMP_ID_ONBOARD_COMPUTER`) |
| IMU / depth / leak / kill / batteries / ESC RPM | all **on the board** |
| Thrusters | **final hull: 7**, all in the CAD (`Arati.step`): a lateral tunnel pair, a vertical tunnel pair, one axial unit and **2 roll thrusters, one per side**, so all six axes are actuated. The axial unit is a **pusher at the stern**. The vehicle flies **`FRAME_CLASS` 4** (`arati`, the owner's output numbering, firmware rev 20; owner 2026-12-10), with the motor directions set and driven in water on 2026-12-14 (§2). The frame selector is in every build (srot #147), and the default is 0, the old Dubomini 8 × T200 matrix, in every image but the vehicle's own (`esp32-icm-arati` starts on frame 4 with these directions, srot #245), so read it before arming. Bluejay ESCs, bidirectional DShot |
| Cameras | forward + downward USB; measured calibration in `arati_vision/config/calibration/` |
| Velocity / distance | **the downward camera** — no DVL is fitted, and none has ever been validated in water |
| Payload | board channels over MAVLink (`fire(N)` = **board channel N**, 1–16) |


> **Three thruster counts, one vehicle.** Say which one a number belongs to.
>
> | count | what it is | where it lives |
> |---|---|---|
> | **7** | **the final Arati hull, in the CAD.** Body **702.0 × 176.1 × 171.1 mm** (319.5 mm across the roll pods), fineness **4.04**; four ⌀84 mm tunnels (lateral pair 353.1 mm apart, vertical pair 519.0 mm apart), one axial unit on the hull axis, and a roll pair 231.5 mm apart; all six axes actuated | `Arati.step` read by `tools/site/step_to_glb.py` into `arati_control/config/hull_geometry.yaml`, `geometric_allocation.py`, `docs/assets/cad/hull.arti` |
> | **5** | the earlier CAD (to 2026-12-03): the same tunnels and axial unit with no roll pair, so roll was unactuated. Docs dated before then that say "five thrusters" mean it | git history; measured-bars §115 |
> | **8** | the old Dubomini vehicle. Its `vectored_6dof` matrix (8 × T200 at 45°) is the firmware's **default** frame (`FRAME_CLASS` 0) in every image but `esp32-icm-arati`. Nothing on the host mirrors it: `allocation.py` fits the drive path to frame 4, held against the firmware's allocator by the control bench | firmware `mixer.cpp`; the geometric frames of [srot-control-board#39](https://github.com/Compasless/srot-control-board/pull/39) are in every build since #147; the vehicle sets `FRAME_CLASS` 4 (`arati`, rev 20). Frame 3 (#125) is the same hull end for end with other channels |
>
> The 8-thruster figures in older docs (RoboSub 2023/2025) belong to the old vehicle. Mass,
> net buoyancy and drag are not concluded: Onshape assigns **no material to any part**, and a
> float test measures net buoyancy better than CAD can (`hull_geometry.yaml`, `unknown:`).

Full hardware detail: [`vehicle-spec.md`](.claude/context/platform/vehicle-spec.md) ·
[`srot-architecture.md`](.claude/context/platform/srot-architecture.md) ·
[`srot-board-soul.md`](.claude/context/platform/srot-board-soul.md)

### Related firmware and operator repositories

`srot-control-board` (**Hengla**, firmware) · `srot-ground-station` (**Bondor**, GCS +
LoRa bridge) · `srot-esc-flasher` (bench tool). **Firmware development team lead: Rakibul
Islam.**

[`srot_power_subsystem`](https://github.com/Compasless/srot_power_subsystem)
owns the local A3144/MOSFET thruster power switch and ESP-NOW battery sender.
It reuses Hengla's existing PM2/KILL path; the ROS surfaces and boundaries are
in [SROT power subsystem — Hall switch and battery telemetry](.claude/context/platform/power-subsystem.md).

**Warning: Fahim and Rakibul both maintain Compasless, firmware included, and develop it directly.** What holds the two sides together is the checks, not who may write: firmware lands with its build and host regressions green, a shared constant changes on both sides together, and the drift test below proves it. Firmware work happens in the contributor clone `Arati_others/hengla-dev`, never in the read-only mirror `Arati_others/srot-control-board` the drift tests read. The shared
wire constants are frozen on both sides, `fc/srot_protocol.py` is our **single copy**, and
`test_srot_protocol_drift.py` reads the firmware headers to prove it has not drifted.
Asks we have sent: [`upstream/`](.claude/context/upstream/README.md). Rules:
[`cross-repo-contract.md`](.claude/context/platform/cross-repo-contract.md).

**A missing low-level feature is a pull request, not a host workaround.** The hardware is not
final either — a capability that needs a new sensor is a conversation with the hardware team.

---

## 2. Working with the board — the traps that cost us runs

**Warning: Every move verb closes the depth loop.** `SROT_MOVE` enters the board's
automatic mode and **every** primitive there closes the depth loop — including a plain
`move_forward`. It first held depth in water on 2026-12-15 (measured-bars §124), on firmware
carrying srot #191 (depth filter, slew) and #192 (the `DEPTH_HOLD` carry into `AUTO`), open pull
requests on the day and merged on 2026-12-16, so firmware main (`94ebac7`) is the tree that swam.
A board without #192 resets its depth target on that entry and ratchets deeper (0.20 to 0.39 m in
one verb test); `bringup_check` names a board missing #191's parameters. Earlier history: The 2026-08-06/07 water tests closed it
in `DEPTH_HOLD` on the old hull: it bounced at `DEPTH_P` 3.0, was tuned in water to
P 0.5 / I 0.1 / D 0.01 (on this hull it swam P 1.2 / I 0.3 / D 0.2 on 2026-12-15, tuned in water that day and the firmware default since: measured-bars §124), and a `DEPTH_HOLD` to `AUTO` transition crashed the
board, which the bench could not reproduce because it needs a live barometer. On the bench on 2026-12-09, armed with
a live barometer and propellers off, the loop pushed the right way for a target below it and
`DEPTH_HOLD` to `AUTO` and back ran three times with no reset (`srot-integration.md`,
*Whole-chain bench*). An in-air move is *not* partial validation (at ~0 m, target and
measurement agree). [`srot-integration.md`](.claude/context/platform/srot-integration.md)

**Warning: Firmware version is a hull-safety interlock.** The board reports `SROT_FW_BEHAVIOUR_REV`;
`SrotFC.check_behaviour_rev()` runs at connect **and inside `arm()`**. The floor is
`FW_BEHAVIOUR_REV_REQUIRED` in `srot_protocol.py` — **not** a number to quote from memory,
because revision 10 **inverted yaw** and a board below the floor takes every turn backwards.
The firmware is at rev 32 and the floor is 20 (frame 4 and the integral units of rev 17). `test_doc_drift.py` fails any doc that states a stale
value. Override (knowing all this): `allow_fw_behaviour_mismatch:=true`.

**Warning: `FRAME_REVERSE` negates all six axis demands before the mixer, and it is 0 on this
hull** (read off the board 2026-12-14 with `FRAME_CLASS` 4 and `MOT_n_DIRECTION`
`-1,1,1,-1,1,1,1,1`, the values it was driven with in water). It was 1 on the old Dubomini hull, and older pages say so.
With those values roll, pitch, yaw, up and forward push the right way; left against right is not
recorded. Change one motor at a time with `MOT_n_DIRECTION`, never by
turning `FRAME_REVERSE` back on. Read the parameters before arming.

**Warning: An unhealthy barometer refuses `DEPTH_HOLD`/`AUTO`/`PATTERN`** — and since `SROT_MOVE`
enters `AUTO`, that means **every move verb is denied**: the vehicle arms and simply will not
move. `bringup_check` reads this off `SYS_STATUS`. `VFR_HUD` is *not* gated on baro
health and is where we read depth, so **never infer sensor health from the presence of a depth
value**.

**Warning: An UNKNOWN kill switch refuses arming.** The kill state comes from the second
board over ESP-NOW; with no link it is UNKNOWN, and `arm` is refused unless
`allow_unknown_kill_switch` is set (bench only, under `nodes:` in `~/arati/deck/bringup.yaml`). A
kill while armed, or a mission that dies armed, latches: the manager keeps disarming or
surfacing until the board confirms it, and refuses every verb but `disarm`, `stop` and
`surface` meanwhile. Unconfirmed after three tries, it also withholds the heartbeat so the
board's link-loss failsafe acts. A restart does not clear this: a board heard ARMED at
start-up latches the new manager until DISARMED (`BUGS.md` B-93, B-94, B-97).

**Key point: the depth floor is the deck's to set.** `shield_max_depth_m` (under `nodes:`
`arati_manager:`) surfaces a hull that stays past it for a second while armed, whatever the
mission asked for, and holds the same latch. It is 0, off, until set, and `bringup_check`
warns. The board has its own floor from srot #197: `FS_DEPTH_MAX` (default 10 m) surfaces
it in any mode after 1 s past it, so set it a little deeper than the deck's (`BUGS.md` B-111).

**Warning: A finished move leaves `AUTO`; a cancelled one does not.** A move that completes or
times out hands the board back to `DEPTH_HOLD` (`POS_HOLD` when the move started there, rev 23;
`STABILIZE` with no fresh depth) and says so in
a STATUSTEXT. A cancelled move does not, and in `AUTO` every MANUAL_CONTROL frame is discarded.
So the vision verbs never assume the mode: they set it and **verify it took** (`set_mode` is
best-effort on this wire — a silent refusal looks exactly like success).

**pymavlink decoding traps, each of which returns a plausible number:**
- `BATTERY_STATUS` is instanced and pymavlink caches per msgid — sampling that slot alternates
  between the electronics pack (~1.35 V) and the thruster pack (~14.7 V). De-multiplex by
  `id`, as `SrotFC.note_battery` does.
- `SYS_STATUS` extended health (where LEAK moved) **cannot be decoded** by pymavlink, so LEAK
  is read from `NAMED_VALUE_FLOAT` — through a per-name table fed by the reader thread,
  because seven names burst inside one tick and pymavlink's single slot keeps only the last.
- `ESC_STATUS(291)` is undecodable here; per-ESC RPM comes through the manager's own path.
  **958/958 frames read exactly 0 with nothing attached**, so a message count can never prove
  a thruster is alive.

**Absence renders `--`, never `0.0`.** From rev 3 the board suppresses values it cannot stand
behind; rendering that as zero recreates the bug the suppression fixed. Same rule on our side:
a missing number in `AratiState` is `NaN`.

### Reading and gating the board

```bash
ros2 run arati_manager connect --watch      # everything the board sends; no ROS graph needed
ros2 run arati_manager bringup_check # grades each subsystem, exits non-zero on a fault
ros2 run arati_manager connect --support   # what the board can do: stock, experimental, storage only
ros2 run arati_manager connect --param-set FRAME_CLASS 4   # one parameter, disarmed, manager stopped
```

`connect` **reports** (always exits 0); `bringup_check` **grades and gates**. Use the first to
look, the second to decide. `--param-set` is the one option that writes: it is refused unless
the board is disarmed, prints the value before and after, and exits 1 unless the board echoes
the value asked for. Take a `--params-out` snapshot first.

### Where each verb runs

33 verbs; the generated list is [`reference/commands.md`](.claude/context/reference/commands.md).

| Group | Verbs | Where it runs |
|---|---|---|
| On the board | `move_forward` `move_back` `move_left` `move_right` `move_arc` `move_distance` `yaw_left` `yaw_right` `turn` `set_depth` `stop` `pause` `style_roll` `go_to_seen` `follow` | one `SROT_MOVE`, braked on the board |
| Host | `arm` `disarm` `set_mode` `head` `surface` `mission_reset` `calibrate_depth` `calc_distance` `fire` `motor_test` `vision_align` `vision_move` `locate` `start_at` `travel` `around` `go_to` `drive` | a loop here, or one message |

The board holds heading and depth at 500 Hz, so there is no host heading lock. A move by
distance is the board's too: `move_distance` closes on its own estimator fed by the downward
camera's flow, and refuses without the measured-distance profile and fresh flow. With `turn_deg` it
is a curve that a current does not bend (rev 26). `move_arc` is a forward leg at a held yaw rate, on
a clock. `go_to_seen` (rev 27) turns to, lines up with or stops short of a thing the cameras saw: the board
keeps its place from `LANDING_TARGET` and closes on the place, so a late or missing picture does not move the hull. From rev 29 a
stop below zero goes past it: `vision.through`, `touch` and `over` are that one move, and it curves round what must never be touched.
`follow` (rev 32) swims a line of up to 32 points as one smooth curve, in the plane or in depth: metres from the hull, or a way drawn on Batighor's
pool map and kept by a name. It is swum as drawn, whatever stands on it, unless `avoid=True`.
Vision commands never search unless told (`search='look'`); `arati.search`, `arati.until_seen` and `arati.where` are the rest of it.
`around` lists every thing seen since the arm, with range, side and error. `drive` is the open-loop compound leg: surge, sway, heave and yaw rate in one
frame for a lease of at most 10 s, neutral at the end. It also takes `pitch` and `roll`,
held by the board as an angle, and refuses them unless the board says it reads them
(`MC_EXT`, firmware from srot #126). `vision_align` / `vision_move` (and `go_to`) actuate through `MANUAL_CONTROL` in
POS_HOLD when the board takes our flow (so a current does not carry the hull; never verified in water), else in
DEPTH_HOLD, which they enter themselves, logging the depth it will hold: the board holds the
depth it is at on entry, never an earlier `set_depth`. `keep_mode=true` stays in STABILIZE,
without depth hold; SURFACE is never left. They refuse while the board says another sender, such as
a Bondor stick, holds its sticks (`PILOT_SRC`), because it would drop every frame of ours.
**Warning: The vision loops never command depth**: the forward camera's image-Y axis and a
fill-driven descent both raise `ValueError` — `set_depth` first, then align. Downward lat +
surge runs normally.

**Warning: `surface()` is the last motion.** Every board verb — `stop` included — is a `SROT_MOVE`,
and the host refuses one while the board is in SURFACE. Firmware from srot #129 denies it
too; a board flashed before that enters AUTO and re-dives. A cleanup that ends
`surface(); stop()` is wrong either way; `test_sauvc_srot_port.py` refuses it.

Modes are STABILIZE · ACRO · DEPTH_HOLD · POS_HOLD · SURFACE · MANUAL · AUTO · PATTERN plus the tuning
modes, and `POS_HOLD` (rev 23, measured-distance builds): DEPTH_HOLD plus the point over the
floor held on the downward camera, the DVL vehicle's position hold, denied without fresh flow.
A name the board does not have (`ALT_HOLD`, `POSHOLD`, `GUIDED`) resolves to nothing and is refused.
There is no `RC_CHANNELS_OVERRIDE`. Depth is reported as altitude: **negative below the
surface**.

---

## 3. Architecture

```
[arati CLI] ─┐
[mission]    ─┼── /arati/move (one action, 33 verbs) ──► auv_manager_node ──USB-C──► SROT board
[run_plan]   ─┘                                              │                         (500 Hz)
                                                             └──► /arati/state, /arati/imu,
                                                                  /arati/esc_rpm, /arati/demand,
                                                                  /arati/board_link
[vision nodes] ──► detections · lock · velocity ──► [localization] ──► /arati/odom
```

**Exactly one node touches the board**: `auv_manager_node`. Everything else is a client.

Eight packages, one page each in [`.claude/context/packages/`](.claude/context/packages/README.md):
`arati_control` (verbs + the board driver) · `arati_manager` (the node) ·
`arati_vision` · `arati_localization` · `arati_planner` (CLI, DSL, missions) ·
`arati_interfaces` (one action for every command, one state topic, and the telemetry messages) · `arati_runtime` (how every node
runs: spin, parameters, launch defaults, restarts) · `arati_batighor` (the operator
center: Lichtblick served from Kutum, `batighor:=true`).

**Every command, generated from the code**:
[`reference/commands.md`](.claude/context/reference/commands.md) — verbs, fields, defaults, what
the board runs vs refuses, executables, launch arguments, node parameters and wire constants.
Regenerate with `python3 tools/ci/gen_reference.py`; a test fails if it drifts.

**Adding a verb** touches two files: a row in `arati_control/commands.py` and a method of the
same name on the facade. The CLI, the action server and the Python client pick it up
automatically.

**Vision verbs**: two, pixel-native, never raise —
[`command-reference.md`](.claude/context/missions/command-reference.md) ·
[`vision-results.md`](.claude/context/missions/vision-results.md) ·
[`precision-alignment.md`](.claude/context/missions/precision-alignment.md).
**Mission DSL**: [`client-and-dsl-api.md`](.claude/context/missions/client-and-dsl-api.md) ·
[`mission-cookbook.md`](.claude/context/missions/mission-cookbook.md) ·
[`detected-paradigm.md`](.claude/context/missions/detected-paradigm.md).

### ROS surface

- **Action** `/arati/move` (`arati_interfaces/action/Move`) — one verb per goal.
- **Topic** `/arati/state` (`AratiState`) — armed, mode, yaw, depth, battery; `NaN` when
  absent, published every 0.5 s telemetry tick.
- Params: `mav_device` (empty = find the board), `payload_channels`, `velocity_uplink`,
  `position_uplink`, `allow_fw_behaviour_mismatch`, plus the `vision.*` tunables in
  `vision_tunables.py`. There is one board, one heading (the board's AHRS) and one link, so
  there is no backend selector. Launch defaults can come from `~/arati/deck/bringup.yaml`
  (`$ARATI_BRINGUP`); anything typed as `name:=value` still wins. **Node parameters
  go in the same file, under `nodes:`** -- one file for the deck, and every node
  refuses a misspelt key or one a launch argument already sets. The vision launch
  files read it too, each from `launch: <file>:`, only when typed themselves.

Older context files mention `/arati/arm`, `/arati/depth_cmd`, `Attitude.msg`,
`RCOverride.msg`. **None of these exist.**

---

## 4. Vision, in brief

Hailo-8 detection (measured **99.0 Hz** standalone on the fixed colour path; **53.9 Hz** through
the ROS graph, an older figure not yet re-taken; 18.0 ms photon-to-detection -- measured-bars §3), a camera **mailbox** that keeps the newest frame (16.9 ms stale vs
396 ms for a queue), per-camera calibration measured in air and carried into water by Snell's law (the downward
camera: **63.8°** air, so **46.7°** water -- computed, not yet checked in water), flat-port refraction correction in `optics.py`, and a lock ladder sized against
**71 real detection gaps**.

**Warning: Image preprocessing stays off.** Measured in 17 configurations across four props and three
venues: never positive; on the gate it destroyed 95 % of detections. The preprocessor is
deleted; `tools/studies/recall_matrix.py --clahe` re-runs the measurement.

**Warning: A model's `<stem>.yaml` sidecar must ship beside the artifact.** Missing sidecar → empty
allowlist → a silent `[]` every frame, with the pipeline looking healthy.

Detail: [`hailo-vision.md`](.claude/context/perception/hailo-vision.md) ·
[`vision-architecture.md`](.claude/context/perception/vision-architecture.md) ·
[`underwater-vision.md`](.claude/context/perception/underwater-vision.md) ·
[`camera-and-calibration.md`](.claude/context/perception/camera-and-calibration.md) ·
[`downward-camera.md`](.claude/context/perception/downward-camera.md) (the axis remap) ·
environment pins: [`pi-and-env-traps.md`](.claude/context/kutum/pi-and-env-traps.md).

---

## 5. Localization

No GPS, no DVL. A right-invariant EKF predicts on the board's IMU and corrects with depth,
optical-flow velocity, headings and prop fixes. With `retrodict:=true`, late measurements
are **replayed at the instant they describe**; by default (`false`) they are applied on
arrival. Course priors are per venue and
overridable on the deck (`~/arati/deck/courses`) with a survey tool to measure the real thing.

Verified: the downward camera as a velocity sensor — three 30 cm slides, worst error
**1.09 cm**, implied height 0.72 / 0.69 / 0.70 m against a 0.72 m tape.

[`packages/arati_localization`](.claude/context/packages/arati_localization/README.md)

---

## 6. Running it

```bash
# Kutum, the vehicle's Pi 5 + Hailo-8 (kutum/README.md). The machine is made
# once with `sudo kutum/setup.sh --system` on it; deploy after every change.
# Deploy stops on a doctor FAIL and exits NON-ZERO if the vehicle's own gate refuses.
kutum/deploy.sh fh1m@kutum.local              # sync + doctor + build + gate
kutum/deploy.sh fh1m@kutum.local --check-only # the doctor alone
kutum/deploy.sh fh1m@kutum.local --rollback   # back to the previous release
kutum/backup.sh fh1m@kutum.local              # pull what only the vehicle has

# On Kutum, for a pool day (README, "Pool day: first command to last"):
arati-up                                     # manager in tmux, recording; again = reopen
arati-check                                  # bringup_check
mission --new my_route --from pool_route      # your copy: ~/arati/deck/missions/my_route.py
mission my_route --dry-run                    # its commands, nothing sent
mission my_route --countdown 0                # tether on; leave it out for the countdown
arati-down

./build_arati.sh                 # mirrors ~/models and ~/missions in, then builds
source install/setup.bash

ros2 launch arati_manager bringup.launch.py vision:=true    # the vehicle
ros2 run arati_manager bringup_check                 # can it arm?
ros2 run arati_planner arati arm                           # one verb
ros2 run arati_planner mission --list                       # missions
```

**Every capability is a switch with a defensible default** (ROADMAP §9): `vision`,
`localization`, `flow`, `lock`, `retrodict`, `zupt`, `demand_aid`, `use_yaw`, `tile_m`,
`lane_lines`, `caustics`, `dwn_detect`, `mixer_aware`, `velocity_uplink`, `position_uplink`. Bring the
vehicle up bare, then add one at a time and measure what it costs.
[`launch-combinations.md`](.claude/context/platform/launch-combinations.md)

**Operator tooling** (off the mission path): `tools/pool/pool_session.sh` pins one folder per
run; `tools/pool/pool_record.sh` records and replays a bag; scorecards land in `ARATI_RUN_DIR`.
[`foxglove-and-bags.md`](.claude/context/platform/foxglove-and-bags.md) · [`pool-day.md`](.claude/context/platform/pool-day.md)

### Kutum, the vehicle's computer

Kutum is the Pi 5 + Hailo-8 AI HAT+ on the vehicle: Ubuntu 24.04, ROS 2 Jazzy, answering as
**`kutum.local`** on Ethernet and Wi-Fi alike. `kutum/` is that machine as files, and
[`kutum/README.md`](kutum/README.md) is the runbook (network, clock, rebuilding from a blank
card). The chapter is [`.claude/context/kutum/`](.claude/context/kutum/README.md).

| script | runs on | what it does |
|---|---|---|
| `setup.sh --system` | the Pi, with sudo, **once per machine** | Hailo driver, firmware and runtime from source; udev, systemd, netplan; passwordless sudo for `fh1m`; then the user half and the doctor. The operator runs it, because it asks for the Wi-Fi password |
| `deploy.sh fh1m@kutum.local` | the dev box, after every change | refuse before writing anything if the stack runs or the board is armed or unreadable; stage a new release beside the live one, run the doctor, build it, switch with one rename, run `bringup_check`. A failed step leaves the active release as it was; `--rollback` returns to the previous one |
| `doctor.sh` | either (read-only) | `ok` / `WARNING` / `FAIL` for every assumption the stack makes about the machine; exits 1 on `FAIL` |
| `backup.sh fh1m@kutum.local` | the dev box | pull what only the vehicle has, into `~/kutum-backup/arati/` (`--runs` adds runs and footage) |
| `env.sh` | every shell on the Pi | ROS and the workspace, already sourced |

**Caution:** the Pi's Python must keep **NumPy 1.x**. The system `cv2` is
built against it, and a NumPy 2 pulled in by any `pip install` kills every vision node at
import. `kutum/constraints.txt` pins it for every install, and the doctor checks it. The
other environment traps (shadowed OpenCV, the empty `trackers 2.5.0` wheel, the board with
no `/dev/ttyUSB*`) are in [`pi-and-env-traps.md`](.claude/context/kutum/pi-and-env-traps.md).

Scripts reach the Pi with `ssh -o BatchMode=yes`, by key, never by password. Run long
sessions inside **mosh + tmux**
([`remote-access.md`](.claude/context/kutum/remote-access.md)), so a run outlives a dropped
tether.

---

## 7. What is not on main

`main` is the Pi + Hailo-8 + SROT vehicle and nothing else. The earlier stack — the Pixhawk /
ArduSub backend, the Jetson, the BNO085/DVL sensor package and the Gazebo + ArduSub SITL
simulator — is preserved, whole, at the tag **`last-with-pixhawk-and-sim`**. Read it there; do
not port it back. A capability that needs something from it is rebuilt against the board.

---

## 8. Safety rules (non-negotiable)

1. **Always have a disarm path.** Ctrl-C on the manager stops and disarms.
2. **Cooperative abort.** Every motion loop checks the abort flag once per tick; `disarm`,
   `stop` and `surface` bypass the busy gate so they always execute.
3. **Heartbeat keeps ticking.** Nothing in an action callback may block long enough to break
   it — the board surfaces after 5 s of silence.
4. **Neutral on startup.** No axis is commanded until a verb asks for it.
5. **Propellers clear, and a human on the kill switch**, before anything arms.
6. **Never claim a verb worked without seeing the value it produced.** The recurring defect in
   this codebase is a plausible number standing in for an absent measurement.

---

## 9. How we work

- **How code and docs are written.** Plain words, no emojis: in docs a marker that matters is a
  label (**Warning:**, **Caution:**, **Key point:**); in operator output it is `WARNING:` /
  `ERROR:` / `ok` / `FAIL`. Comments are sentence case and say *why the code is this way
  now*; the history (what a value used to be, who found the bug, on which day) belongs in
  `BUGS.md`, `measured-bars.md` and the git log, with a pointer (`measured-bars §21`) where
  the reader needs it. A class too long for one file is split into mixins named by job
  (`lock_setup.py`, `lock_inputs.py`, `lock_publish.py`), with a file map in the node's
  docstring; tests read it whole through `tools/code_text.py:source_of`.
- **Write the scorer BEFORE the run, and say what would falsify it.** Measured
  the hard way this session: six model-free candidates were built, and the four
  whose pass/fail criterion was written down first were each settled in one
  run. The two scored afterwards both produced a confident number that was
  wrong — a vanishing point jittering 20 227 px while its own quality metric
  read 0.958, and a "top 10 offenders" list that turned out to be measuring
  base64 on disk rather than context. `tools/studies/tau_from_scale.py --self-test`
  is the shape to copy: it runs the ranking against synthetic sources whose
  bias was chosen, so a bug in the scorer cannot be mistaken for a defect in a
  sensor on the day — and it corrected its own author before any water.
  **Warning: A quality number a method computes from the data it just fit is not
  evidence.** The only trustworthy check is a second, independent observation.
- **A citation is not a measurement.** `approach.py` shipped a band citing
  §23, correctly, around numbers §23 never states — §23 measured pixels of
  sqrt-area and the code compared fraction of frame height. It survived weeks.
  `test_shipped_constants_match_the_ledger.py` now compares shipped constants
  against the digits in `measured-bars.md`, in **both** directions, and caught
  a missing entry on its first run.
- **Warning: THE MODELS IN `models/` ARE DEVELOPMENT HARNESSES.** They exercise
  logic and pipelines; the models that matter are chosen and swapped **on the
  day** during water testing, and verified against archive footage. So **never
  hard-code a class list in more than one place.** Retiring one model on
  2026-09-28 touched 85 files by textual substitution and left `task_gate` and
  `pool_day_practice` steering on `rescue`, which the new graph does not emit —
  both ran, reported success and thrust open loop, because
  `detection/hailo.py` logs an error and **ignores** an all-unknown allowlist.
  Checks key on the one line that already names the model (`set_model`), so a
  swap is a one-line edit:
  `test_missions_only_name_classes_a_model_emits.py`.
- **Measure, then ship.** Every shipped threshold is in
  [`measured-bars.md`](.claude/context/measured-bars.md) with the method, the conditions and
  the bar it must clear — including the numbers we later retracted. Tests read that file.
- **Injection-verify a guard.** A test that has never failed against a real defect is not a
  guard. Break it deliberately, watch it fail, restore it.
- **Warning: No capability ships unreachable.** A module is either **imported by something that
  runs**, or it carries a written reason naming the consumer it waits for. There is no third
  state. This is the repo's oldest and most expensive defect — the lock ladder in no launch
  file, `lock_s` held at 0, the bank storing a position nothing passed, `device_path` read and
  ignored, loop closure wired into the launch `bringup` does not include, and **ten orphaned
  modules found on 2026-09-24, five of them written that day**. Every one looked finished:
  correct code, passing tests, and nothing on the vehicle. Decide at write time — that is the
  only moment anyone knows whether a consumer exists.
  `test_no_capability_is_built_and_unreachable.py` enforces it for modules,
  `test_no_function_is_built_and_uncalled.py` for functions. **A test is not a
  caller**: until 2026-11-06 both counted one, a stem match let `anchor/draw.py`
  pass because a different `draw.py` was imported, and 34 functions only tests
  ever ran read as live. Imports resolve by dotted name now, in one place
  (`tools/ci/orphan_sweep.py`); a deliberate wait goes in `DEFERRED_FUNCTIONS`
  with its consumer named.
- **The docs are read and edited in the [GitHub wiki](https://github.com/Compasless/arati_ws/wiki).**
  Each page is also a file under `.claude/context/` (or `docs/`). The wiki workflow turns
  every wiki edit into a **review branch and pull request**; only a merged, checked PR reaches
  `main`. A push to `main` rebuilds the wiki. The bot must never push an unreviewed wiki edit
  straight to `main`, even when its own doc guards pass. That PR is opened with the workflow
  token, so its checks wait until someone with write access presses **Approve workflows to
  run**; editing the description does not start them.
  If Actions cannot create the PR, the branch remains and must be reviewed manually. Editing
  the file here updates the wiki only after that PR merges. Publishing refuses while the
  wiki holds an edit `main` does not have, builds on the wiki's own history and never
  force-pushes, so a page saved mid-run rejects the push instead of vanishing.
  `tools/ci/wiki_build.py` defines conversion; `test/test_wiki_edits_pass_pr_gate.py` and
  `test/test_wiki_publish_never_overwrites_an_edit.py` protect the workflow contract.
- **Four required checks, and none may be talked past.** `ROS humble` and `ROS jazzy`
  build the whole stack from a clean container and run every test on both distros
  (`.github/workflows/ros.yml`, all of it in `tools/ci/ci_ros.sh`). A PR need not be up
  to date with `main` to merge (branch protection `strict` off since 2026-12-04: re-running
  every queued PR after each merge was most of CI's wall time). So **`main`'s own push run
  is the proof of every merge**: ROS and the integrity gate run on each push to `main`, and
  while one is red nothing else merges until it is fixed. A defect that lives only in the
  combination of two PRs shows there, on the merge that made it. **What lands, and what CI
  runs, is the owner's:** rulesets require the owner's review on `main` (`.github/CODEOWNERS`),
  and only the owner creates branches or tags here, so a contributor's PR comes from a fork
  and its workflows run read-only. The integrity gate runs
  `tools/ci/run_repo_integrity.py`, the one list of guards: a new guard is a line there, and
  any skip or a guard file with no passing test fails it. Three of them are the linters,
  pinned in the workflow and run by the edit hook on every save: `ruff check --select F,E9`
  over every tracked Python file (`test/test_python_names_resolve.py`), the pyflakes rules
  only, no style: an undefined name, an unused one (often an assertion never written), a
  silent redefinition; and `shellcheck -S warning` over every script
  (`test/test_shell_scripts_pass_shellcheck.py`); and actionlint over every workflow, its
  `run:` blocks shellchecked at the same level (`test/test_workflows_pass_actionlint.py`). An exception is a `# noqa: F...` or a
  `# shellcheck disable=` on the line, with its reason. Both workflows' shape is an
  allowlist in `tools/ci/ci_contract.py` (no `if:`, known actions, exact commands), which the
  workflow contract job also runs, because GitHub counts a skipped required job as passed.
  Dependabot proposes weekly and never
  merges itself; a `/kutum` pin moves only after it is installed on the vehicle
  (`kutum/setup.sh`, the user half: `deploy.sh` never installs pins) and `kutum/deploy.sh` then
  passes there, its doctor refusing any pin the machine does not have,
  and nothing that needs numpy 2 or is a major version is proposed at all
  (`test_dependabot_respects_numpy_one.py`).
- **The workspace stays clean.** A clone looks like the project, not like the last
  machine that touched it: the top level is a fixed list, nothing generated or
  left behind by a tool is tracked, and every directory a local tool creates is
  in `.gitignore` (`test/test_workspace_stays_clean.py`, in the integrity gate).
  A tool goes where the person who needs it under pressure would look: `tools/pool/`
  (the operator on the day), `tools/bench/`, `tools/ci/`, `tools/site/` or
  `tools/studies/`, with only shared libraries at the top of `tools/`
  (`test/test_every_tool_is_indexed.py`; the map is `tools/README.md`).
  A merged or abandoned branch is deleted, with an `archive/<what>` tag first if
  any of its commits are not on `main`; a worktree is removed when its work lands.
  On Kutum, `kutum/release.sh prune` keeps the releases tidy, and anything else
  that is stale moves to `~/attic/<date>/`, never deleted.
- **Warning: Docs change in the same commit as the code they describe — not after.** A
  removal is not finished until every file that names the removed thing says what
  is true now: docs, skills, agents, launch comments, test docstrings, the site.
  This rule exists because the 2026-11-06 backend removal deleted the code in one
  commit and left **53 live files** describing it — a package page drawing the
  deleted driver, a runbook listing "refused" verbs that no longer existed, a guide
  whose first step started the deleted simulator. Three guards hold it, and the
  edit hook runs the first two on every doc edit:
  `test/test_the_retired_stack_stays_retired.py` (every tracked file, every
  retired token, each exemption with its reason), `test_docs_contract.py` (every
  context doc reachable from the book, under its own title; every link resolves),
  and `tools/ci/gen_reference.py` + `test_operator_commands_are_real.py` (every
  command a doc tells an operator to type exists). A doc that cannot be made true
  is deleted, not left.
- **Truth tests, not agreement tests.** Comparing a new estimator against the incumbent
  measures agreement and cannot rank them; construct a case where truth is known.
- **Refuse loudly.** A verb that reports success while the vehicle does nothing is the failure
  mode that ends competition runs.
- **One truth, two copies is the bug.** When two places state the same constant, make one read
  the other, or have a test compare them.
- **We own the chain, so we never settle for less data than it can give.** Arati is ours from
  firmware to thruster: board, sensors, wire, companion, models. When a design compromises
  because a measurement is missing, coarse, late or unstamped (a heading we cannot command, a
  rate guessed from two samples, a camera not triggered by the board), the compromise is not
  finished until we have asked for the data where it can be produced: a firmware pull request
  in `upstream/`, a sensor or wiring ask to the hardware team, a new field on our own wire.
  Ship the interim workaround only beside that ask, name it in the code (`upstream ask N`)
  and in the PR's **Compromises** section. Data first, then the cleverness that works
  around its absence.
- **Fix the chain, not the line.** A defect in vision or control is traced through the whole
  path it lives on (photons, detection, lock, sample, authority, command, mixer, thrust), and
  the neighbours on that path are fixed in the same change. Then the same pattern is searched
  for in every other package, because a mistake made once was usually made twice.

---

## 10. Context index

`.claude/context/` is shelved by subject. Five anchors stay at the top because they are the
entry points and because tests read them:

| Anchor | What it is |
|---|---|
| [`ROADMAP.md`](.claude/context/ROADMAP.md) | the one status file — where we are, what is blocked |
| [`capability-map.md`](.claude/context/capability-map.md) · [`the-shift.md`](.claude/context/the-shift.md) | what the vehicle can do, and why it is built this way |
| [`measured-bars.md`](.claude/context/measured-bars.md) | every shipped constant with the measurement behind it |
| [`BUGS.md`](.claude/context/BUGS.md) | the defect register |

Everything else is shelved by subject under `platform/`, `perception/`, `missions/`,
`packages/` (one page per package), `upstream/` (asks sent to the firmware team), `scouting/`
and `future/` — `ls` them. Start with **`platform/first-pool-verification.md`**: what water
has to decide, in order.

## 11. Claude automations

Subagents (`.claude/agents/`) and skills (`.claude/skills/`) are listed by the harness every
session; two notes on them:

> **`geohot-guidelines` is standing, not optional**, for anything larger than a one-liner:
> complexity is the enemy; ask whether a thing can *not* exist before adding a layer; a wide
> interface means the abstraction is wrong; never claim code works without seeing the value.
> Its fence matters here more than usual — this is a vehicle, and several "simplifications" in
> `BUGS.md` were guards someone removed.

**Hooks** (`.claude/hooks/`): block edits to the generated `install/` tree; `py_compile` after
an edit; run the matching test file for an edited source file, and the doc guards for an
edited doc, skill, agent or config. `commit_guard.py` blocks a `Co-authored-by:` trailer or an assistant session link in a
commit, a push, or the staged diff, a machine-local home path in a staged Markdown file, and a
commit that overrides the git identity. `checkpoint_guard.py` (Stop) sends a turn back once when
uncommitted changes are newer than `.agent/HANDOFF.md`, or when usage passes 90 % of a window
with the handoff over 30 minutes old. `usage_context.py` (UserPromptSubmit) adds the 5-hour
and 7-day usage to every prompt.

## 12. Working rules

Set from a review of real sessions. Each one is a rule the sessions broke.

- **Evidence over reasoning.** Do not say a change helps or hurts by argument alone. Run an
  A/B on real data (real frame pairs, real clips, real footage), report the measured numbers,
  and use the `/ab` skill. Before any A/B, print the effective value of the knob inside the
  running process: a hardcoded flag has made a whole A/B measure nothing.
- **Every check must be able to fail.** Run a verification script once on a known-bad input
  and see it fail before trusting its pass. Before claiming tests pass, confirm pytest
  collected and ran them; do not pass a flag for a plugin that is not installed.
- **Audits read code.** A review of a package means every file under it and the packages
  that depend on it, read line by line, with docs and comments treated as claims to check.
  Restate the file list and base branch first. Fixes arrive as one PR per finding, not in the
  local working tree. The `/audit` skill runs this.
- **Subagents are Haiku only, one at a time.** Use `haiku-researcher`, never another model.
  The workflow skills (`/audit`, `/perf-swarm`, `/ab`'s skeptic) may start one without being
  asked (owner 2026-12-17); never two at once, because usage is the constraint. Any other
  subagent only on the user's word. Check its diff and output before trusting its report.
- **Handoff at milestones.** After each milestone, update `.agent/HANDOFF.md` (ignored by git,
  under 60 lines): commits pushed, hypotheses and their status, the exact commands to reproduce
  the benchmarks, and the next three steps. This is a resume note, not a task list; tasks stay
  in beads.
- **Pi threads.** The launch files pin `OPENBLAS_NUM_THREADS=1` and the vision split is the
  only parallelism. Do not raise it to tune a result without an A/B that says so.
- **ROS shell.** Do not put a venv on `PATH` before the ROS 2 CLI; append to `PYTHONPATH`
  rather than overwriting it. `pkill -f` can match its own shell; use exact PIDs, or find
  them with `pgrep -f '[n]ame'`. The interactive shell is zsh: it does not split an unquoted
  variable into words, so pass several paths as an array or separate words, never one
  string (rsync took one such string as a single file name on 2026-12-16).
- **One owner per serial port.** Never open `/dev/srot` while the router or the manager holds
  it: a second open reset the board in the middle of a pool motor test. Stop the owner, use
  `connect`, start it again.
- **Restate the scope of a broad request** before starting: paths and packages, base branch,
  what counts as done, the deliverable (PRs or local), what is out. A package review once
  shrank to two uncommitted files with no PRs, and on 2026-12-17 a local run of two packages
  missed three failures CI found in a third: run the whole workspace before calling it green.
- **Capabilities over guards.** Asked for improvements, deliver something the vehicle can now
  do or measure. A new failsafe is not an improvement unless one was asked for.
- **Plan inside the usage you have.** Each prompt carries a usage line (`usage_context.py`).
  Size a plan to it, say when it limits the work, and offer the cheaper option beside the
  full one. Unknown usage is treated as near the limit, never as zero.
- **Ask the way the owner wants to be asked.** A broad, ambiguous or taste-driven request
  gets one `/grill-me` round first: findings, then two to four options with a
  recommendation, then the work. A request with its scope already spelled out does not.
- **Research is read, judged and kept.** Use `evidence-research`: read each source in full,
  not the snippet; judge it against the code and the measurements here; reject what is
  weaker than what we have (the textbook PID skill, 2026-12-17) and record why.
- **Read a script's whole output, not its tail.** An edit script that failed an assertion
  printed its traceback above a passing test run, and only the tail was read: a PR then
  claimed rules it never added (2026-12-17).
- **Checkpoint at every milestone, not at the end.** Commit and push the branch and update the
  handoff after each finished step; sessions end on limits and API errors without warning.

<!-- bv-agent-instructions-v7 -->

---

## Beads Workflow Integration

This project uses a Beads tracker—either the Go `bd` CLI or the Rust `br` CLI—for issue tracking, plus [beads_viewer](https://github.com/Dicklesworthstone/beads_viewer) (`bv`) for graph-aware triage. Issues are stored in `.beads/`. `bv` auto-discovers supported JSONL exports, including `.beads/issues.jsonl` and legacy `.beads/beads.jsonl`.

**Choose the tracker CLI from this repository's instructions and configuration.** Use `bd` commands in a Go Beads workspace and `br` commands in a beads_rust workspace. Do not run both trackers against the same workspace or infer the tracker solely from the JSONL filename.

### Using bv as an AI sidecar

bv is a graph-aware triage engine for Beads projects. Instead of parsing .beads/issues.jsonl / .beads/beads.jsonl directly or hallucinating graph traversal, use robot flags for deterministic, dependency-aware outputs with precomputed metrics (PageRank, betweenness, critical path, cycles, HITS, eigenvector, k-core).

**Scope boundary:** bv handles *what to work on* (triage, priority, planning). The selected tracker CLI (`bd` or `br`) handles creating, claiming, modifying, and closing beads.

**CRITICAL: Use ONLY --robot-* flags. Bare bv launches an interactive TUI that blocks your session.**

#### The Workflow: Start With Triage

**`bv --robot-triage` is your single entry point.** Its `triage` object contains:
- `quick_ref`: at-a-glance counts + top 3 picks
- `recommendations`: ranked actionable items with scores, reasons, unblock info
- `quick_wins`: low-effort high-impact items
- `blockers_to_clear`: items that unblock the most downstream work
- `project_health`: status/type/priority distributions, graph metrics
- `commands`: copy-paste shell commands for next steps

```bash
bv --robot-triage        # THE MEGA-COMMAND: start here
bv --robot-next          # Minimal: just the single top pick + claim command

# TOON output (--format toon): a compact tabular encoding. Measured on this
# repository it is 7% smaller than JSON for --robot-graph but 9-15% LARGER for
# nested payloads (--robot-triage, --robot-plan, --robot-insights,
# --robot-label-health); use --stats to see both sizes before adopting it.
# TOON encoding shells out to the tru binary. With no encoder installed,
# --format toon prints a fallback warning, emits JSON with output_format "json",
# and --stats prints no sizes at all.
bv --robot-graph --format toon
bv --robot-triage --format toon --stats
```

Recommendations can include blocked or assigned work; `triage.quick_ref.top_picks` reflects snapshot readiness. A suggested action records its original local ID, working directory, and tracker route. Use that route rather than a namespaced display ID or an unrelated current directory. Inspect current tracker state before execution: analysis does not reserve work or guarantee that a later claim succeeds.

#### Other bv Commands

| Command | Returns |
|---------|---------|
| `--robot-plan` | Parallel execution tracks with unblocks lists |
| `--robot-priority` | Priority misalignment detection with confidence |
| `--robot-insights` | Full metrics: PageRank, betweenness, HITS, eigenvector, critical path, cycles, k-core |
| `--robot-alerts` | Stale issues, blocking cascades, priority mismatches |
| `--robot-suggest` | Hygiene: duplicates, missing deps, label suggestions, cycle breaks |
| `--robot-diff --diff-since <ref>` | Changes since ref: new/closed/modified issues |
| `--robot-graph [--graph-format=json\|dot\|mermaid]` | Dependency graph export |

Robot analysis commands default to JSON; `--format toon` selects TOON, and `--robot-help` defaults to text. In JSON mode, `--graph-format=dot` or `mermaid` puts diagram text in the `graph` field (`bv --robot-graph --graph-format=dot | jq -r .graph`).

#### Scoping & Filtering

```bash
bv --robot-plan --label backend              # Scope to label's subgraph
bv --robot-insights --as-of HEAD~30          # Historical point-in-time
bv --recipe actionable --robot-plan          # Pre-filter: ready to work (no blockers)
bv --recipe high-impact --robot-triage       # Pre-filter: top PageRank scores
```

### Tracker Commands for Issue Management

Use exactly one command family, matching the tracker configured for the repository.

#### Rust beads_rust (`br`)

Use `br` 0.6.0 or newer when executing saved claim commands. It rechecks
deferred status and future `defer_until` values when the claim runs, so a
recommendation captured before a deferral cannot bypass it. This requirement
applies to executing tracker claims.

```bash
br ready --json                       # Show issues ready to work (no blockers)
br list --status=open --json          # All open issues
br show <id> --json                   # Full issue details with dependencies
br create --title="..." --type=task --priority=2 --json
br update <id> --claim --json         # Claim for the current actor and start work
br close <id> --reason="Completed" --json
br close <id1> <id2> --reason="Completed" --json
br sync --flush-only                  # Export DB to JSONL after Beads mutations
```

#### Go Beads (`bd`)

```bash
bd ready --json                       # Show issues ready to work
bd show <id> --json                   # Full issue details
bd create "..." -t task -p 2 --json
bd update <id> --claim --json         # Atomically claim work
bd close <id> --json
bd dep add <issue> <depends-on>
bd export -o .beads/issues.jsonl        # Refresh the compatibility export read by bv
```

### Workflow Pattern

1. **Triage**: Run `bv --robot-triage` to find the highest-impact actionable work
2. **Verify**: Check the selected tracker's `show`/`ready` output before claiming
3. **Claim**: Use `br update <id> --claim --json` or `bd update <id> --claim --json`
4. **Work**: Implement the task
5. **Complete**: Use the selected tracker's `close` command
6. **Refresh for bv**: Run `br sync --flush-only` or the `bd export` command above so the JSONL export is current

### Key Concepts

- **Dependencies**: Issues can block other issues. `br ready --json` and `bd ready --json` show unblocked work.
- **Priority**: P0=critical, P1=high, P2=medium, P3=low, P4=backlog (use numbers 0-4, not words)
- **Types**: task, bug, feature, epic, chore, docs, question
- **Blocking**: Use `br dep add <issue> <depends-on>` or `bd dep add <issue> <depends-on>` to add dependencies

### Git Policy

Tracker commands do not grant permission to commit or push application code. Follow this repository's own git and tracker instructions before staging, committing, syncing, or pushing. If the repository says "commit only when asked," that rule overrides any generic workflow advice.

<!-- end-bv-agent-instructions -->
