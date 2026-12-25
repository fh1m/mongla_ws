# ROADMAP — the one place for where Arati is headed and what is left

> **Verified against the tree on 2026-09-16** (base `09cf744` plus this audit's commit), by grep
> and by running code, not by reading earlier plans. Every "OPEN" row below was checked absent in
> `src/`; every "BUILT" row has a caller. Board and Pi were NOT connected for this pass, so
> anything that needs them is stated as last-known with its date.
>
> **2026-11-06:** the Pixhawk / ArduSub backend, the Jetson, `arati_sensors` and the simulator
> left `main` (tag `last-with-pixhawk-and-sim`). The platform rows below were re-read against the
> tree that day; rows not touched keep their own dates.
>
> **This file supersedes, for status:** the 2026-06-24 roadmap, `.claude/plans/eventual-bubbling-cocoa.md`,
> `bumblebee-study/CAPABILITY-MAP.md` (body), `bumblebee-study/rounds/round19-gap-reaudit.md`,
> the findings ledger `bumblebee-study/rounds/round12-findings-ledger.md` (statuses only — its
> evidence stays there), and the memory `project_research_implement_queue.md`. Those files keep
> their DETAIL and EVIDENCE; they are no longer where status is decided. When one of them
> disagrees with this file, this file wins until re-verified against the tree.
>
> **Rule for keeping it true:** a row moves to DONE only with a commit, a production caller, an
> executed test and an injection that bites. Re-grep before trusting any OPEN row older than a
> week — a stale ledger is confidently wrong about the one thing it exists to answer.
> Every Monday `tools/ci/backlog_drift.py` (`.github/workflows/backlog-drift.yml`) lists the dated
> OPEN rows past that week, every BUGS entry whose GitHub issue disagrees with it, and every cited
> upstream issue or pull request that has merged or closed, in the one `drift-report` issue.

---

## 1. Where we are headed

**Platform (decided, built):** the SROT board runs every inner loop at 500 Hz with the BNO085 in
hand; the Raspberry Pi + Hailo-8 does perception and estimation and feeds the board. `main` has
one backend and 25 verbs, every one of which the board runs or the host runs; there is no
refused set. The first pool session (2026-12-14) was driven by hand from Bondor, in STABILIZE,
on ropes (measured-bars §122). **On 2026-12-15 missions ran in water, four of them untethered**:
dive, forward legs, 180 degree turns and a held depth in `AUTO`, ended by the kill switch
(measured-bars §124). **On 2026-12-18 Arati flew its SAUVC 2027 pre-qualification video untethered,
five runs of the route, and the video is submitted** (`docs/sauvc-2027.md`, the release
`sauvc-2027-prequal`); the team is waiting for the judges. The same night flew every board
move in water and fixed seven faults found there; the control stack is water-tested and its
firmware defaults are the values that flew (srot-integration.md, *Third water*; measured-bars §129). They steered on depth, heading and a clock; no vision, localization or
position control has run in water. **The YASMIN FSM
layer was retired on 2026-09-22** -- 3,550 lines that had never executed, carrying a defect
(J04) that ended every run one state after DIVE. Missions are the DSL, and `run_plan()` covers
what the FSM was supposed to.

**Competitions:** SAUVC (breach ends the attempt, flare order told to the team after Navigation;
the rulebook published 30 Oct 2026 moved it from the one-off indoor 25 × 16 m pool to an
olympic 50 × 25 m pool -- floor 1.28 m sloping to 2 m, a 1.5 m gate ~12 m out, a new
Surfacing Square, `courses/sauvc_olympic.yaml`) and RoboSub 2026 (outdoor TRANSDEC). Capabilities are keyed by LABEL,
not by competition, with a deck-side override for every venue constant.

**The capability arc, in dependency order:**

1. **Get wet safely** — board and hull can arm, hold depth closed-loop, move and stop.
   *(blocked on the gate in §2)*
2. **Know where we are without a DVL** — RIEKF on board IMU + downward flow + demand model +
   depth + prop fixes, uplinked to the board. *(host side built; board side is PRs #11, #18, #23)*
3. **Close vision loops on the board** — bearings in radians uplinked, board servoes at 500 Hz.
   *(host side built; board side is PR #18, then stages 2–4 of `VISION_API.md`)*
4. **Missions that score on srot** — course priors, budget and fallbacks on the board's verbs.
   *(host side built for SAUVC; nothing flown)*
5. **Run-level autonomy** — budget-driven task choice, score-aware abandonment, explainable misses.

---

## 2. The gate to water (nothing below it matters until these close)

| # | Item | State | Owner / evidence |
|---|---|---|---|
| G1 | **Board depth loop closed in water under this stack.** Every srot move enters AUTO, which closes depth, so this gated `move_forward` too | **DONE 2026-12-15, IN WATER**: six missions, four untethered, held 0.20 to 0.21 m on average, sd 1.5 to 2.7 cm at 1 Hz, dives overshooting to 0.29 to 0.32 m (measured-bars §124). Needs srot #191 (depth filter, slew) and #192 (the `DEPTH_HOLD` carry into `AUTO`) merged upstream: without #192 the target ratcheted 0.20 to 0.39 m | merge #191 and #192 |
| G1b | **Warning: `FRAME_REVERSE` vs MOTOR_DETECT.** On this hull `FRAME_REVERSE = 1`, and MOTOR_DETECT converges to the configuration that cancels it — so a detect run leaves every axis inverted in every closed-loop mode, and Motor Test confirms the wrong answer. **Do not run MOTOR_DETECT on this hull until upstream `pr-q` lands** | OPEN (upstream, [#34](https://github.com/RakibulIslam1/srot-control-board/issues/34)) | `upstream/pr-q-motor-detect-and-frame-reverse.md`; source-read, not bench-verified |
| G2 | **Thrusters fitted and ESC RPM non-zero.** 958/958 ESC frames read 0 with nothing attached; `THR_TRIM_EN=0` WARN | OPEN (hardware) | blocks `thrust_model`, the RPM velocity sensor, ESC current as a BLOCKED channel |
| G3 | **Firmware PR merge.** Our branches on `srot-control-board`, re-checked 2026-12-04: 9 merged (#10, #14-#17, #19, #24, #31, #39), 19 closed, 1 open (#111, ARC). #39's allocator is compiled out of release builds; its seven-thruster class, `FRAME_CLASS` 3, merged on 2026-12-08 (#125) with #123 and #128, and its motor order is unchecked on the vehicle. `tools/ci/backlog_drift.py` re-reads each cited one weekly | OPEN (#111, #114) | `gh pr list -R Compasless/srot-control-board --state all`; see §3 |
| G4 | Board config applied 2026-09-15: Bar30 re-zeroed (+0.005 m), `LEAK_EN=1`, `MOT_BAT_V_MAX=16.8`, read back | DONE (re-verify after any reflash) | operator |
| G5 | Tool offsets: torpedo and dropper are `unmeasured: true`, so every fire through them warns and aims the camera centre | OPEN (tape measure) | `src/arati_vision/config/tool_geometry.yaml` |

---

## 3. Firmware asks from September — where each one is now

The first batch went to the firmware team as pull requests numbered 1 to 28. Most are
merged; the rest were moved to issues on 2026-12-03, so the old numbers no longer open
anything. **Do not author a new firmware PR without checking this list and the open
issues first**; twice already the thing to ask for was already open. State checked against
`Compasless/srot-control-board` on 2026-12-08.

| Tier | Ask | State |
|---|---|---|
| Safety | AUTO never exits (MANUAL_CONTROL discarded after a move) | **merged** (PR 15, 2026-12-03): a finished move hands back to DEPTH_HOLD |
| Safety | SROT_MOVE reports ACCEPTED at 100 % while still running | **fixed** by firmware #109 (issue 96 closed 2026-12-08) |
| Safety | KILL=0 is ambiguous; nothing refuses a cut kill switch | PR 12 closed unmerged; the live asks are issues 41 and 61, and our #83 |
| Safety | `wrapPi` never terminates for a large finite input from PARAM_SET | **merged** (PR 14) |
| Safety | water-test readiness (stale `DEPTH_OUT`) | open, issue 91 |
| Link | companion link 115200 to 1 Mbaud | measured 2026-12-14: 1 Mbaud and 460800 corrupt frames through the CH340; the vehicle stays at 115200 with srot #166's diagnostic cuts |
| Link | protocol honesty (REQUEST_MESSAGE, TIMESYNC) | open, issue 95 |
| Nav | OPTICAL_FLOW_RAD ingest | open, issue 97; superseded in practice by the `VISION_SPEED_ESTIMATE` receiver |
| Nav | DIST leg on the board | PR 23 closed; **merged** as firmware #110 behind `SROT_DISTANCE_CONTROL`, host side is #598 |
| Vision | LANDING_TARGET ingest + echo, actuates nothing | superseded by srot #269 (revision 27, 2026-12-25): the board keeps the places the cameras tell it and flies to them. **BUILT, NEVER FLOWN**: simulator only |
| Vision | standoff validity bound (35 deg) | **merged** (PR 19) |
| Vision | VISION_API FOV + 31001 allocated twice | open, issue 92 |
| Control | mixer saturation computed then discarded; PIDs wind up | open, issue 99 |
| Control | setpoint shaping: Ruckig measured, NOT recommended | decision record, issue 100 |
| Health | ESC presence dropped one line from the wire | **merged** (PR 10) |
| Health | Pico ESC voltage/current/temp decoded then discarded | open, issue 94 |
| Health | telemetry: log the decisions (+54 B/record) | open, issue 93 |
| Sensors | thruster as a velocity sensor | open, issue 101; needs G2 |
| Docs | MANUAL_CONTROL.z deviates from spec | **merged** (PR 16) |
| SAUVC | flare order over LoRa (`MAV_CMD_SROT_FLARE_ORDER` 31020) | **merged** (PR 24); also needs H1 |
| GS | ground station: absent telemetry renders 0.00 m; joystick disable sends no neutral | ground-station PR 4 closed unmerged; re-check Bondor before relying on either |

### 2026-09-25 batch — written then, sent 2026-11-07

Bodies in [`upstream/`](upstream/README.md). They waited six weeks because the session
that wrote them had read-only GitHub access. **P is PR [#39](https://github.com/Compasless/srot-control-board/pull/39)**, merged 2026-12-03 behind a
build flag that release builds leave off (the patch built natively but not for the ESP32
until one stale call was fixed), and
**Q, R, S, T, U are issues [#34](https://github.com/RakibulIslam1/srot-control-board/issues/34) to [#38](https://github.com/RakibulIslam1/srot-control-board/issues/38)**. #25 carries the
corrected geometry and the final seven-thruster hull.

| Tier | doc | What it unlocks |
|---|---|---|
| **Warning:** Safety | **`pr-q`** MOTOR_DETECT converges to the configuration that cancels `FRAME_REVERSE` | **outranks everything in §3.** On this hull (`FRAME_REVERSE = 1`) a *successful* detect leaves every axis inverted in every closed-loop mode, and Motor Test shows the opposite of what the vehicle will do. One multiply |
| Control | **`pr-p`** the geometric allocator, implemented | the arati-5 hull becomes flyable at all; the six axes become commensurate (sway:yaw is **5.714×**, = the condition number); ~~the axial unit's 8.06 mm pitch moment gets cancelled instead of absorbed~~ (retracted 2026-10-02, #9: 8.06 mm was the motor's bounding box; the prop hub is on the axis at +0.12 mm). Also **corrects PR K / their #25**, whose 346.6 / 520.4 mm came from the decimated render asset |
| Control | **`pr-t`** the brake's impulse ignores leg duration | short legs stop reversing — below ≈0.21 s the brake impulse exceeds the forward impulse. Precision alignment |
| Safety | **`pr-s`** a timed-out `DIVE`/`TURN` reports `ACCEPTED` at 100 % | a mission can tell a reached target from a given-up one. Distinct from #8 |
| Control | **`pr-r`** `thrust_trim` predicts the pre-shaping demand | `THR_TRIM_EN=1` stops driving every gain to its −25 % clamp; needed before G2 makes the feature usable |

**To send them:** reconnect GitHub / install the Claude GitHub App on that repo
(<https://claude.ai/connect-github>), or send from a session with write access
there. **Post the PR K correction on their #25 first** — it is the document the
firmware team would implement a mixer from, and it is wrong.

**Sent 2026-11-07:** the DEM_FWD/DEM_LAT echo and HEAP_MIN, as
[srot-control-board#33](https://github.com/RakibulIslam1/srot-control-board/pull/33); the host
already prefers the echo when the board sends it. **Sent 2026-11-10:** the sensor-health draft of 2026-09-11 as
[srot-control-board#76](https://github.com/RakibulIslam1/srot-control-board/issues/76) (`upstream/pr-x`). Mixer `maxabs` is already inside #20 — do not
re-ask.

---

## 4. Host work that is open — verified absent in `src/`

### Control

| # | Item | State | Note |
|---|---|---|---|
| C1 | A distance-closed move | **OPEN, firmware flag** | the board has it as wire type 10 behind `SROT_DISTANCE_CONTROL` (firmware #110), which stock builds deny; the host verb is #598. The host heading lock, `arc` and the STYLE yaw spin left with the old backend (2026-11-06): the board holds heading, and its own primitives cover the rest |
| C2 | `velocity_uplink` / `position_uplink` on by default | velocity **ON** (2026-12-08), position OFF | velocity costs 680 B/s host to board (measured-bars 119) and the status topic says whether the board ingests it and, from its `VEL_OK` / `VEL_REJ` counts, whether it is accepting or rejecting the samples (#602); nothing on the board reads a position yet |
| C3 | Altitude HOLD verb (height above floor as a Z mode) | OPEN | height is published (`floor_height`, `arati.floor_height()`); holding it needs G1 |
| C4 | Near-surface gain set | **DEFERRED (evidence) 2026-09-17** | board depth PID is one fixed gain set (`depth_control.cpp:40`); near-surface suction/wave coupling is a moving-body-in-waves effect and SAUVC 2026 is indoor. After G1, log `DEPTH_ERR` vs depth; add gains (firmware PR) only if the data show a near-surface error |
| C5 | Autotune entry point | **DONE 2026-09-17 (operator, not mission)** | `ros2 run arati_manager autotune` prints the live PID briefing; `--confirm "RUN AUTOTUNE IN WATER"` runs it; Ctrl-C aborts to STABILIZE + disarm; refuses a port the manager holds. Deliberately NOT a mission verb. Needs G1 before it is useful |
| C6 | Goal id on goal/feedback/result; time-margin signal to missions | **DONE 2026-09-17** | scoreboard rows carry the first 8 hex of the action goal UUID, the manager logs the same on `[ACT]`; time margin = `arati.task(deadline_s=)` / budget `remaining_s()` |
| C7 | Mission keep-alive (#13) | **DONE 2026-10-01** | the operator decided both halves: a mission that attached (`/arati/mission_alive`, 2 Hz) and went silent 3 s with the vehicle ARMED -> abort, brake, SURFACE; a manager whose executor is stuck 3 s -> heartbeat WITHHELD so the board's own 5 s failsafe surfaces it. Bench: a `kill -9`ed fake mission was detected and (disarmed) detached; 0 false withholdings in normal running. CLI one-shot verbs never attach |
| C8 | Verify against a RE-MEASURED pose (Block 1C) | **BUILT 2026-10-01, default ON** | after the brake, `vision_align` waits for `align_stable_frames` NEW frames captured after the stop and asks the controller's own question again: in the `err_px` band -> ALIGNED ("verified"), out -> **DRIFTED** (the DSL re-aligns with the budget left), not re-seen in 1.5 s -> LOST. The bar is the controller's own band, deliberately -- BumblebeeAS gate at 2.5 cm / 1 deg; ours needs water to measure. `verify=False` / `verify_off` restores the old exit. The mid-hold fire is NOT gated on it: a shot leaves before the verification, on its own freshness guard |

### Localization

| # | Item | State | Note |
|---|---|---|---|
| L1 | Time-correct fusion | **DONE 2026-09-17 (opt-in)** | the defect was stamp MISUSE, not missing synchronizers: flow/depth/fix/heading were applied on arrival. `retro.Retrodictor` + `retrodict:=true`; fixes carry the detection capture stamp; `pose_fuse` pairs the heading in effect at capture. Pi cost not yet measured |
| L2 | Battery voltage as a demand-model input | **CLOSED 2026-09-17** | the board mixer already scales thrust by PM2 voltage (`mixer.cpp:77-125`, `MOT_BAT_V_MAX=16.8` set 2026-09-15); host compensation would double-count |
| L3 | DeepVL evaluation | OPEN, wants G2 | only a docstring mention |
| L4 | Magnetometer / MAG_CAL consumers | **CLOSED (by design) 2026-09-17** | board `yaw_ref` does the one-shot mag alignment (`MAG_YAW_REF=1`); host reads `YAW_REF` for health; drift bounded by landmark anchor + tile grid |
| L5 | Course priors with measured positions | **TOOLING DONE 2026-09-17; DATA OPEN** | `courses/sauvc26.yaml` template (classes, rulebook dims, positions unset -- the rulebook gives zones, not points); `ros2 run arati_localization course_survey --course sauvc26 --prop final_gate --x .. --y .. --bearing ..` writes the deck copy (`measured: true`) the loader reads first. Positions still need measuring at the venue. **2026-11-07:** the vehicle can also place them itself -- `mission survey_course` turns to each prop from one station and writes `place_prop` results to the deck copy (ledger §67) |
| L6 | `floor_range` validated at taped range in water | OPEN (measurement) | `rounds/round17-range-without-size.md` |
| L7 | Rewind-and-replay lag correction | **DONE 2026-09-17 (opt-in)** | merged into L1: every filter event buffered with its prior snapshot, late ones inserted and the tail replayed |
| L8 | Frame tree (#19) | **DONE 2026-09-30, BENCH** | `frames.py` is the one owner; FRD/NED inside, REP-103 at the boundary; `pool` unreachable until anchored; seen live on the board (`odom → base_link` yaw within 0.4° of the heading). `odom_ned` jumps once, at the anchor -- REP-105 wants odom continuous; treat it as a reset. Optical camera frames OWED: need the measured image→body signs |
| L9 | Camera lever arm + lens height (#27) | **BUILT 2026-09-30; DATA OPEN** (re-checked 2026-11-10: every offset in `frames.yaml` still null) | ω×r in the flow update and the baro→lens gap in flow scale, both off until `frames.yaml` is taped (IMU chip → downward lens, → forward lens, → Bar30 port). Null = uncorrected, `sensor_offsets` DEGRADED, bringup K1c WARN |
| L10 | Anchor test flies with zero gyro (#62) | OPEN | `_fly_board` reports no rate, so the 45 deg turn is carried by the NIS lockout break, not `predict` -- same class as B-77's falling fixture. Fix the fixture, re-read `lockout_breaks` |
| L11 | Optical camera frames | OPEN (needs measurement) | image frames (`forward` / `downward`) are not in the tree; the image->body signs must be MEASURED on the bench (flow_node records four wrong derivations) before an optical edge is published |

### Perception

| # | Item | State | Note |
|---|---|---|---|
| P1 | Hailo model release between tasks | **RE-SCOPED 2026-09-17** | not a binding limit today: configure-once, activate-per-turn, **≥3 groups measured resident together** (`hailo.py:611-626`; the "2-group ceiling" in `measured-bars.md` corrected). Opt-in `release_model(stem)` only if a 4th model is needed -- Pi measurement first (plan C1) |
| P2 | Consumers for published-but-unread topics | **DONE 2026-09-16** | `arati.outline(cls)` reads `*/contours` (polygon, area, OBB angle); `arati.active_models(cam)` + `set_model(..., confirm_s=)` read `*/vision_info`. Both opt-in (subscribe on first call) |
| P3 | OBB angle / class posterior on the wire | **CLOSED 2026-09-17** | OBB angle already on `contours` (`arati.outline().angle_deg`). Posterior: detection HEFs run NMS on-chip per class, so no distribution survives to send. Masks now used in `identity` (symbol pixels vs structure BOX -- a gate's mask is its pipes); `side_on(..., use_outline=True)` opt-in |
| P4 | Monocular depth on the vehicle launch | **MEASURE FIRST** | relative (per-frame min-max) depth, ONNX CPU, no control consumer, Pi cost never measured -- default stays off the vehicle launch unless a Pi measurement and a consumer justify it |
| P5 | Verify the actuation by looking | **PARTIAL 2026-09-17** | `VisionResult.fired` = board outcome per channel (`ch1:FIRED`/`none`/`pending`); opt-in `align(evidence=True)` / `arati.save_evidence()` writes the annotated frame to the run folder. An automatic hit/miss judgement still needs a model class for the shot itself |
| P6 | Detection range per prop | **TABLE CORRECTED 2026-09-17; DATA OPEN** (re-checked 2026-11-10: the 10 px floor is still the COCO `person` measurement) | `measured-bars.md` range table used the downward AIR focal (≈514 px); recomputed per camera at the rectified centre focal. The 10 px floor is still a COCO `person` number -- re-run per competition model |
| P7 | SAUVC bump flares are 16 mm wide | **FIXED IN REHEARSAL** | a model has a box on a pole only inside **~0.91 m** (567 px centre focal, 10 px floor); the search for thin poles (`detection/flares.py`) names one from 4 m in drawn pictures, and three spread 1 m to either side are hit (measured-bars 159). A real flare in water is the test. Golf ball ~2.4 m |

### Missions / autonomy (timed missions ran untethered 2026-12-15; nothing that sees has)

| # | Item | State | Note |
|---|---|---|---|
| M1 | Missions on the board's verbs | **DONE (host) 2026-11-06** | every mission sends only the 25 verbs (`test_every_mission_runs_against_the_real_dsl.py`); the capability queries were deleted with the backend selector. **Open for water, not host:** in STABILIZE nothing but the board holds depth during an align — measure first (armed, STABILIZE, zero heave, log depth ~20 s). Every board move (incl. the creep fallback and blind transit) enters AUTO and is refused without a healthy barometer (`test_sauvc_srot_port.py`). Missions NOT FLOWN |
| M2 | SAUVC Task 4: listen station → `arati.flare_order(timeout=)` → bump in order, else bump all | **HOST DONE 2026-09-17** | `sauvc_full._flares` (colour->class map, ordered or bump-all, on by default, `SAUVC_FLARES_ENABLED`). Rehearsed whole on 2026-12-24, three of three bumped (measured-bars 159). In water needs H1, #24 and a real flare |
| M3 | Use `run_budget` in a real mission | **DONE (host) 2026-09-17** | `sauvc_full` is the first caller of `use_budget`, `worth_attempting` and `task()`: each chunk has a deadline and is abandoned cleanly, Task 3 is skipped by name (no gripper), a blind gate transit is recorded `unconfirmed` via new `arati.note()`, chunks are called via `navigate()`/`acquire()` (their `run()` re-zeroes the baro). Task 4 (listen for the LoRa order, else bump all) is behind `SAUVC_FLARES_ENABLED=False` until P6 measures flare detection range. `test_sauvc_full.py` (3 injections bite); the pinger sweep now over-approximates variable class arguments |
| M4 | SAUVC qualification run + the rulebook re-read | **HOST DONE 2026-11-05** | `sauvc_qualification`: dive to the 0.95 m hanging opening, pass `qual_gate` with `fwd=None`, swim a standoff so the 1.5 m gate fits the frame again, `yaw_right(180)` (clockwise -- the same turn the pre-competition video must show), pass back, and only then surface. Each pass has a blind leg that is flown but never counted. Venue constants re-derived from the current figure: `SAUVC_MAX_DEPTH_M` -1.0 -> -1.35 (main-arena shallow edge 1.66 m less 5 %), `SAUVC_GATE_PASS_DEPTH_M` -0.85 -> -1.0 (gate now 1.5 m tall on a 2 m floor), blind transit 45 -> 40 s (gate ~12 m, not 16), `target_mat` width 2.20 (sim) -> 2.00 (now quoted). `test_sauvc_qualification.py` (4 injections bite), `test_course_sauvc_olympic.py`. NOT FLOWN: on srot every non-vision step, the U-turn included, waits on G1. Open: the Surfacing Square (+20) has no class in any model -- reachable only from a surveyed position |
| M4 | Score-aware abandonment mid-task | **DONE 2026-09-17 (opt-in)** | `with arati.task(name, deadline_s=)` cancels the goal in flight at the deadline and raises `TaskAbandoned` for the fallback; defaults to what the budget has left; safety verbs never blocked |
| M5 | Scorecard records the perception state behind each verb | **DONE 2026-09-17** | each vision row carries `vision: {target, camera, outcome, saw_target, x_px, y_px, fill, fired, model}` |
| M6 | Real-pool auto-labelling | OPEN | new work; Bumblebee's is dead code |

### Ops / tooling

| # | Item | State |
|---|---|---|
| D2 | **The project went independent (2026-09-20)** | **DONE** | the author left BRAC University on principle and continues independently; 868 paths and 805 files renamed by an explicit token map (13 ROS packages, the ROS graph, the CLI, the environment variables); one authorship identity across every package and the licence; `AUTHORS.md` added; the university named only in the past tense; the public site rebuilt. Guards in `test_docs_contract.py` hold both halves |
| D2b | **The project is Arati, a Compasless project (2026-12-22)** | **DONE** | named for Arati of Satyajit Ray's *Mahanagar* ([Why Arati](../../docs/why-arati.md)); `arati_*` packages, `/arati/*`, `class Arati`, the `arati` CLI, `ARATI_*`, `~/arati`; the repository moved to [Compasless/arati_ws](https://github.com/Compasless/arati_ws) with its history; Hengla and the other Compasless repositories took the same name the same day |
| D1 | **Documentation pass (2026-09-19)** | **DONE** | `docs/the-shift.md` (the platform change from first principles) and `docs/capability-map.md` (every capability with evidence and a verification state) published; six diagrams drawn; a page per package under `.claude/context/packages/` plus a stub in each `src/<pkg>/`; command and DSL references rewritten srot-first; README, CLAUDE.md and the Pages site rebuilt; 23 documents about the earlier platform retired (the whole earlier stack now lives at the tag `last-with-pixhawk-and-sim`); `test_docs_contract.py` guards links, package pages and the entry points (4 injections bite) |
| O1 | Per-task Foxglove/Lichtblick layouts | **DONE 2026-09-17** -- now `arati_batighor/layouts/{bins_downward,localization,board_health}.json`; `test_layouts.py` fails when a layout plots a topic nothing publishes |
| O2 | `ImageAnnotations` from perception | **BUILT** -- `arati_batighor/overlay.py` publishes `foxglove_msgs/ImageAnnotations` per camera on `<camera ns>/annotations` (and `floor_annotations`), launched by `batighor:=true`, only while watched; `foxglove_msgs` is an exec_depend of `arati_batighor`. Live publication on Kutum not re-checked since this entry was corrected (2026-12-01) |
| O3 | Warmup | **DONE 2026-09-17** -- warmup already existed; now TIMED: Hailo logs first vs second infer ms, YOLO first vs last pass (`warmup_ms`) |
| O4 | Tiled sim floor texture | **DROPPED** -- sim deprioritised by the operator |

---

## 5. Hardware asks (board or BOM, not code)

| # | Item | Why |
|---|---|---|
| H1 | **External LoRa antenna feedthrough** on the aluminium hull, insulated from water | flare order (#24) cannot work through a Faraday cage; pool range untested |
| H2 | One hydrophone | thruster ego-noise altimeter (20–25 kHz, sim-only, round 20) AND the 45 kHz SAUVC pinger (50-point drum), separate bands |
| H3 | Laser-line altimeter | altitude on a textureless floor, where flow scale and tile height fail |
| H4 | PMW3901 flow ASIC as a second velocity sensor | untested underwater |
| H5 | Second synchronised downward camera | caustic-flicker stereo — parked |

---

## 6. Research — closed, so nobody re-runs it

| Topic | Verdict | Record |
|---|---|---|
| Ruckig jerk shaping on the ESP32 | REJECTED on measurement | PR #21, round 15 |
| ADRC / STSMC for the distance leg | REJECTED: 2–3x reversals / 300–486 per stop on the relay actuator | `rounds/dist_leg/` |
| CLAHE before the detector | REJECTED: 17 configs, destroys 95 % of gate detections | `measured-bars.md` |
| Water clarity from detector contrast | REJECTED: 4 slopes from one clip, one negative | round 18 |
| Fourier-Mellin phase correlation | CLOSED: slower (16.87 vs 12.34 ms), 10–30x the error | `95cd45a` |
| Camera-based flare order | REVERTED `2993d89` (operator) | ledger R |
| Pinax refraction LUT | SCOPED OUT: ~90 % of the error is the central Snell map | round 9 |
| Hailo mask prototype as a descriptor | LOSES to a 160 px grey thumbnail at 1/9.5 the cost | memory `project_hailo_seg_budget` |

---

## 7. This audit (2026-09-16): wiring and arithmetic of the last tiers

**Method.** Mechanical first, then by execution: an AST topic graph (publisher ↔ subscriber), a
caller census of every non-test module, launch parameters against `declare_parameter`, launch
include arguments against `DeclareLaunchArgument`; then independent TRUTH checks of the
arithmetic — numerical Jacobians, a ray-traced flat port, synthetic PnP scenes — never the code's
own formula. Dev suite before any change: 3220 passed, 0 failed.

### Defects found and fixed

| # | Defect | Consequence | Fix + guard |
|---|---|---|---|
| A1 | **The DSL's metric vision (`range_to`, `floor_range`, `bearing_to`, `fix_from_prop`, `standoff_for_prop`) used ONE in-water focal length for every camera**, from a 46.7° water FOV (63.8° measured in air, Snell for water) on the global-shutter unit while it was "forward"; since the 2026-09-07 swap that unit is DOWNWARD. Worse, a flat port has no single focal: the in-water focal grows with field angle (forward camera at 640 px: ~567 px centre, ~634 edge) | 1.5 m gate at 4.0 m, forward camera: old constant read **5.15 m on axis (+29 %)**, 4.59 m at 1.2 m off-axis, 3.33 m at 2.2 m off-axis (−17 %). A per-camera FOV alone would still read 4.40 m on axis (+10 %) | pixels go through the SAME flat-port rectifier `lock_node`/`pnp_node` use (`optics.rectifier_for`, built from the live `CameraInfo` K), then a pinhole at `K_rect`. `medium` (`ARATI_MEDIUM`, default water) matches those nodes. No calibration published → per-camera fallback table (53.6° forward / 46.7° downward), tested against the calibration JSONs. Ray-traced off-axis truth tests for `range_to` and `floor_range` (within 1 % / 0.5 %); both fail with the rectifier removed |
| A2 | **`floor_range` used the frame centre as the principal point.** Forward cy is 290 px at 720 p, 70 px off centre | ~6° of pitch-equivalent: roughly a metre of range bias at 3 m | principal point now comes with `K_rect`; covered by the ray-traced truth test above |
| A3 | **RIEKF update Jacobians disagreed with the filter's own error definition** (`_inject`): body velocity carried a spurious `Rᵀ[v]×` attitude block (the true block is exactly 0); depth and position fixes lacked the `-[p]×` coupling; yaw lacked tilt terms | simulated: **no accuracy change inside a pool** (radius ≤ 15 m, 1 rejection either way); 410 vs 20 gate rejections far from the origin (\|p\| ≈ 48 m) | H corrected; `test_inekf_jacobians.py` checks every H against a finite difference through `_inject`; injecting the old blocks fails |
| A4 | **Bearing refraction was per-axis**; a flat port refracts the polar angle and keeps azimuth, which is the model `optics.RefractiveRectifier` already uses | +0.7° / +1.4° at the forward frame corner, ~0.2° mid-frame | radial `_refract_point`; ray-traced corner truth test fails on the old model. Two existing tests had put their "on-axis" point at `h/2` instead of `cy` and now sit on the true principal row |
| A5 | `vision.launch.py` passed `max_predict_frames` to `tracker_node`, which had renamed it `max_predict_s` | the launch argument did nothing (rclpy ignores undeclared params silently) | launch passes `max_predict_s` (seconds) |
| A6 | Three shims (`arati_vision.{pose_cluster,heading_anchor,resection}`) left by the Tier 5.2 move, **zero importers** anywhere | a second copy waiting to drift | deleted |

### Verified correct (by truth, not agreement)

- **Heading anchor end to end** through the real `solve_pnp`: 6 hull/board geometries, error
  < 0.05°. New `test_heading_anchor_truth.py`; flipping the yaw sign fails 5 of 6.
- **Resection** `fix_from_bearings`: exact on a synthetic 3-prop fix.
- **Position uplink covariance** slots: upper-triangle row starts 0/6/11/15/18/20 match `POS_COV_IDX`.
- **Twist covariance** rotated to the body frame (`Rᵀ P R`) matches the body-frame twist.
- **Published position covariance**: the invariant `P[6:9]` against the world-frame `J P Jᵀ` made
  no measurable NEES difference in simulation (conservative either way) — left as is.
- Every argument `bringup.launch.py` forwards is declared by its target launch.
- Every `fwd_*` / `dwn_*` / shared parameter the Pi launch passes to the dual detector is declared.

### Built but not used — RESOLVED 2026-09-16

| Item | Resolution |
|---|---|
| `run_budget.py` (Tier 5.1) | wired into the DSL, opt-in: `use_budget(total_s, reserve_s)` starts the clock on a successful `arm()`; `worth_attempting(name, points=, worst_case_s=, fallback_s=, fallback_points=)` returns full / fallback / skip and logs it on the scoreboard. No budget = always attempt |
| `arati_control/nav_filter.py` | **false positive** of the `src/`-only census: `tools/pool/srot_replay.py` imports it. Kept |
| `estimator/thrust_model.py` | stays uncalled on purpose until G2 (thrusters fitted) |
| topic `*/vision_info` | `arati.active_models(cam)`; `set_model(name, confirm_s=N)` waits for the detector to announce `name`, then drops detections cached from the old model. Matched by NAME, not epoch (a restarted detector resets the epoch). `confirm_s=0` (default) is the old behaviour |
| topic `*/contours` | `arati.outline(cls)` → largest `Outline(class_name, score, angle_deg, area_px, points)`; a box model gives 4 corners, a seg model the mask outline |

Tests: `test_opt_in_consumers.py` (9, real rclpy publishers), each injection-verified.

---

## 8. Documentation debt

The 2026-11-06 purge removed the retired stack from every live doc and from the code, and
`test_the_retired_stack_stays_retired.py` now fails on any live file that names it again.
Prior-art citations (`sota/`, `upstream/`, `scouting/`) and the defect history (`BUGS.md`) are
exempt by path, because what a competitor runs is a fact about them.

---

## 9. Feature switches — test each alone, then in combinations

Every switch defaults to what ships, so a plain launch is unchanged. Flip ONE at a time first.
`test_feature_switches.py` fails if a bringup switch's default drifts from its node's, or if it is
declared but not forwarded (a knob wired to nothing).

### Launch (`ros2 launch arati_manager bringup.launch.py <arg>:=<value>`)

A mission runs every sensor and fuses them, so a switch is ON unless the
**Why** column names a reason it cannot be: a safety interlock, an input only
the venue can give, a consumer that does not exist yet, or a measurement that
says off. "It costs CPU" is not a reason by itself; the vision graph runs whole
on Kutum with room left (measured-bars 87). `test_feature_switches.py` fails a
switch with no row here, a row whose default is not the launch's, or a row
with no reason.

| Switch | Default | Gates | Lands on | Why |
|---|---|---|---|---|
| `record` | `` | every byte from the board, to a `.tlog` beside the run's scorecard | `arati_manager` | a bench launch needs no log; `arati-up` turns it on for every pool session |
| `vision` | `true` | the whole vision stack | include | this is the vehicle launch; `vision:=false` is for a board-only bench session |
| `vision_stack` | `pi` | `pi` (dual camera + Hailo) or `generic` | include | the vehicle is the Pi with the Hailo-8; `generic` is a dev box |
| `localization` | `true` | the RIEKF node | `arati_localization` | read-only: it publishes `/arati/odom` and commands nothing |
| `flow` | `true` | downward-camera velocity (the DVL role) | `flow_node` | the only velocity sensor; it refuses to publish a speed until it has a height (`pool_depth_m` or tiles) and the board's gyro, and says which is missing |
| `pool_depth_min_m`, `pool_depth_max_m`, `pool_depth_m` | `nan` | flow's height to the floor | `flow_node` | unknown until the venue is measured; a typed default is a confident wrong speed (#35) |
| `lock` | `true` | XFeat anchor + LK follower ladder | `lock_node` | holds the target through detection gaps (the manager steers on it, `vision.lock_s` 1.0) and its XFeat bank publishes loop-closure fixes |
| `paused` | `true` | detectors idle until a mission resumes one | detectors | one model alone has the chip (downward 58.6 Hz against 32 with both); the mission resumes what it needs, `use_both_cameras()` for both |
| `medium` | `water` | flat-port rectification in flow, lock, pnp | three nodes | the vehicle works in water; `air` is the bench |
| `velocity_uplink` | `true` | RIEKF body velocity → board (103); each sample sent is echoed on `/arati/velocity_uplink` and the reason it is or is not sending on `/arati/velocity_uplink/status`, which also says whether the board announces ingest (`DIST_CAP`). A board that runs its own estimator says `FLOW_CAP` instead (srot-control-board#132): it is sent the downward camera's flow itself, each interval with its own variance, as the camera component (100), and our filter's velocity is then not sent. Shown in Batighor's Flow and Navigation tabs (#602) | manager | 680 B/s host to board (measured-bars 119); a stock board drops msgid 103, only a distance-control build ingests it |
| `position_uplink` | `false` | RIEKF pose → board (102) | manager | no firmware consumes msgid 102 yet |
| `mixer_aware` | `true` | srot vision frames prioritised yaw-first + saturation-aware anti-windup | manager `vision.mixer_aware` | measured on the board's mixer |
| `zupt` | `true` | zero-velocity updates when still — and only after the thruster demand has been known-centred for max(1 s, 3 τ) (#25) | localization | bounds drift while holding still |
| `demand_aid` | `true` | velocity from commanded demand on a blank floor | localization | silent until it has learned the gain against flow, so it cannot inject a guess |
| `use_yaw` | `false` | fuse the landmark heading anchor | localization | until `anchor_on()` makes heading absolute, fusing it converges to its own construction; the mission turns it on with the anchor |
| `retrodict` | `false` | apply flow/depth/fixes at their own stamp, replaying later events | localization | measured on Kutum (measured-bars 90): +3.9 to +6.1 % of a core while moving, over the 5 % bar, and with moving truth it buys nothing: 1 mm median leg error with and without (measured-bars 150) |
| `dive_floor` (node parameter) | `true` | the floor's depth measured by a dive of 0.3 m or more, used when it is surer than what was typed | `flow_node` | within 2 % on ten simulator dives over any floor, 8 % high on average over real sea floor; the typed depth is the one number nobody measures (measured-bars 164) |
| `caustics` | `true` | under sun: erosion, bare-floor refusal, and the floor read from the whole picture when the tracker follows the light | flow `caustic_suppression` | measured on the real archive: flow tracks the waves without it; the whole picture, on drawn sun and in the rehearsal (measured-bars 154) |
| `dwn_detect` | `false` | the downward camera feeds flow only, one channel, no detector in its process; `true` puts a detector beside it at about half the flow rate | vision process | the vehicle's mono camera is the velocity sensor (owner, 2026-12-08); the flow rate on Kutum is still owed (measured-bars 118) |
| `lane_lines` | `false` | lane-line heading (mod 180) yaw bound | flow | a path marker is also a dark band, and the reader cannot tell them apart yet (`_read_the_lane`) |
| `tile_m` | `0.0` | tile grating height + yaw bound (0 = off; the venue's tile size = on) | flow | the tile size is the venue's; a wrong one is a wrong height, so it is set on the day in `~/arati/deck/bringup.yaml` |
| `baro_calibration` | `true` | re-zero the Bar30 in `mission_reset` | manager | depth is read relative to the surface on the day |
| `batighor` | `false` | the operator center: foxglove_bridge and Lichtblick on :8000 | include | the deck's viewer, not part of a run; on when a laptop is connected |
| `viewer` | `false` | on-vehicle HUD | vision | the vehicle has no display |
| `allow_fw_behaviour_mismatch` | `false` | arm below firmware rev 2 (safety override) | manager | a hull-safety interlock: a board below the floor turns backwards |

### Live (`ros2 param set /arati_manager vision.<name> <value>`, next goal)

`vision.coast_s` (0.8, 0 = off), `vision.lock_s` (1.0, 0 = ladder off), `vision.mixer_aware`
(true), `vision.range_gain_floor` (1.0 = off), `vision.ki_lat` (0 = off), `vision.ctrl_conf`
(0 = off).

### Mission DSL (opt-in by calling; not calling = old behaviour)

| Call | Adds |
|---|---|
| `use_budget(total_s, reserve_s=)` + `worth_attempting(...)` | run clock, full/fallback/skip |
| `with task(name, deadline_s=)` | cancel the goal in flight at the deadline, raise `TaskAbandoned` |
| `set_model(name, confirm_s=N)` | wait for the model to be live, drop pre-switch detections |
| `active_models(cam)` / `outline(cls)` | model provenance / polygon + OBB angle |
| `side_on(sym, use_outline=True)` | side of the structure from the symbol's segmentation outline, not its box |
| `flare_order(timeout=)` | SAUVC order received over LoRa this mission |
| `floor_height()` / `floor_range(...)` / `range_to(...)` | metric range from the floor and the props (rectified) |
| `anchor_on(prop)` / `fix_position()` / `fix_from_prop(prop)` | absolute heading and pool fixes (need a course with positions, L5) |
| `can_see()` / `motion()` | blind-camera and BLOCKED-hull checks |
| `align(..., evidence=True)` / `save_evidence(cam, tag)` | annotated frame of how a task ended, saved beside the scorecard |
| `ARATI_MEDIUM=air` (env) | DSL metric vision as a plain pinhole for bench runs |
| `align(..., lock_on=, settle=, hold_heading=, fire_pass=, tool=)` | per-call precision knobs |
