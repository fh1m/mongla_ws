# First pool day — what to verify, in order

> Everything below was built or measured **on a bench, on archive footage, or
> on a person in a room**. The first pool session (2026-12-14) answered part of
> Gate 0: see *What the first session settled*. The second (2026-12-15) passed §1:
> four of Arati's own missions ran untethered in `AUTO`, holding 0.20 to 0.21 m
> (measured-bars §124). §2 onward, everything vision and localization, has not run in water. The order is
> chosen so that a failure early invalidates the tests after it — do not
> reorder to get to the interesting part.

**Record every run.** `tools/pool/pool_record.sh record --full <label>` and
`tools/pool/record_session.sh`. A number nobody can replay is a number nobody can
check, and three results were retracted this week for exactly that.

**Warning: `/tmp` is a RAM disk on the dev box.** Bags land in `ARATI_RUN_DIR`
(`~/arati_runs`), never `/tmp`.

---

## Gate 0 — before the vehicle enters the water

These are not tests, they are permissions. A NO here ends the day.

| # | check | command | pass |
|---|---|---|---|
| 0.1 | board talks, firmware rev at or above the floor | `ros2 run arati_manager connect --watch` | `behaviour rev` ≥ `FW_BEHAVIOUR_REV_REQUIRED` |
| 0.2 | **barometer healthy** | same screen | **NOT** "not initialised" |
| 0.3 | leak dry, kill clear | same screen | `leak dry`, `kill switch clear` |
| 0.4 | subsystem grade | `ros2 run arati_manager bringup_check` | exits 0 |
| 0.5 | propellers clear, human on the kill switch | — | stated aloud |
| 0.6 | **the board runs merged firmware**, not a draft build | `connect --watch` banner, against the merged commit | the flashed hash is on Hengla `main` |
| 0.65 | **each transverse propeller turns free in its duct** (#507: the CAD leaves 0.9 mm radial margin and intersects at sampled angles) | turn each by hand, unpowered, through a full revolution | no contact, no scrape mark |
| 0.66 | **the board flies frame 4** | `ros2 run arati_manager bringup_check` | `FRAME_ACT 4 (arati)`; set with `connect --param-set FRAME_CLASS 4` and a reboot |
| 0.67 | **the Pico arms with the board** | same | `thruster link` passes: `PIC_PROTO` 3. Any other and the board refuses to arm ("Pico firmware update needed") |
| 0.68 | **the attitude source is the one the build flies on** | same | `ICM-42605` row: a control build (ICM_CTRL sent) passes only fresh and verified; a BNO08x build says so |
| 0.7 | **the mixer drives this hull** | `ros2 run arati_planner arati motor_test --target <n> --gain 10 --duration 2` per output, in air, in MANUAL and armed again for each; it answers `it turned at N rpm`, `DID NOT TURN` (a dead one), or `NO SPEED was read` (watch it yourself). Which way it turned is for your eyes in every case | each output spins the thruster the mixer thinks it does, in the direction it thinks |

**Warning: 0.7 is nearly done.** Each output was spun alone at the pool and four
directions were changed; roll, pitch, yaw and up then pushed the right way in water.
**Still to see: a right stick moving the hull right**, and each lift motor alone in water. Since srot #147 every build
carries the geometric frames, and the vehicle flies `FRAME_CLASS 4` (`arati`, rev 20:
the owner's output numbering, the axial unit a pusher at the stern; M8 disabled). The
default is still 0, the old Dubomini matrix, so 0.66 must read 4.
`bringup_check` names the class and never passes this row by itself. Test motion only as far as `motor_test` and a short, tethered
`move_forward` proves the axes are right.

**Warning: 0.2 gates most of this document.** An unhealthy barometer refuses
`DEPTH_HOLD`/`AUTO`/`PATTERN`, and since `SROT_MOVE` enters `AUTO` **every move
verb is denied** — the vehicle arms and does not move. It also means no
altitude, so **loop closure cannot fire at all** (§39). On the bench on
2026-09-24 it read *not initialised*.

---

## What the first session settled (2026-12-14)

Manual driving from Bondor, STABILIZE, on ropes, 0.2 to 0.6 m. Numbers: measured-bars §122.

| question | answer |
|---|---|
| does it hold level and heading, hands off | **yes**, within about 2 degrees rms |
| do the corrections push the right way | **yes** for roll, pitch and yaw |
| is it strong enough in roll | **not measured**: it was held with a rope during the hand tilt. Higher gains are on the board, never run |
| does it surface by itself | **not tested**: the one surfacing ran on a drained pack with the hull held by a rope |
| does the radio work under water | **no**: it drops from 0.2 to 0.3 m down. The antenna has to be above the surface |
| does the hull stay dry | the leak sensor did, but the hull lost 14 kPa of vacuum in 95 minutes |

**Before any mission below**, on a charged pack with slack ropes:

1. Each of M1, M4, M6 and M7 alone: its end of the hull goes up.
2. Roll 30 degrees by hand and let go completely, ropes slack, filmed: within 5 degrees in under 1.5 s, no shaking. Then pitch.
3. Yaw 90 degrees by hand and let go: within 3 degrees after 2 s.
4. Surface from 0.5 m with nobody touching it. **The ropes stay on until this has passed.**

---

## Control-only water test: four missions, in order

Each one starts only when the one before it passed, and each refuses to start
until the course sets a depth floor (`shield_max_depth_m` under `pool:` in
`~/arati/deck/courses/<name>.yaml`, measured at the lane). Run the manager and
the mission in two panes of one tmux session on Kutum.

| stage | mission | tether | what it proves |
|---|---|---|---|
| 1 | `ros2 run arati_planner mission wet_depth` | pulled in the countdown | depth loop in `AUTO`: 0.3 m then 0.5 m, a 20 s hold at each |
| 2 | `ros2 run arati_planner mission wet_verbs` | pulled in the countdown | every board verb once at 0.5 m and gain 30, then `drive` |
| 3 | `ros2 run arati_planner mission pool_route` | `--countdown 0` first, then pulled in the countdown | the short route: 0.4 m, 3 s out, clockwise half turn, 3 s back, kill-switch hold |
| 4 | `ros2 run arati_planner mission out_and_back` | pulled in the countdown | the untethered run: dive, out, half turn, back, kill-switch hold |

Each stage counts down 15 s on Kutum before it arms (`TETHER_S`), and refuses
the countdown outside tmux; with the tether kept on, the countdown is only a
wait (`test_water_stages_count_down_before_arming.py`). A refused verb ends
stages 1 and 2 with `surface()` and `disarm()`, and the run's record in
`~/arati_runs/` names it as a failed row, with the release's commit in `git_sha`.

Each stage ends with the board in SURFACE, where every move is refused. The next
mission's `mission_reset` leaves it for STABILIZE only when the board is disarmed
and the host reads the leak sensor dry, and says so in the log; armed, or wet, it
stays in SURFACE, and the board refuses to arm into a leak anyway (`arming.cpp`).
**Before starting the next stage, read why the board surfaced** (the mission's
last lines, or Batighor): a failsafe is a reason to stop, not to restart. Every
mission ends on `surface()`, and `test_surface_is_the_last_motion_of_every_mission`
holds that for every mission in the package. Rakibul's timed JSON files
(`docs/timed-water-test.md`) are the same verbs from Bondor.

## The finals mission, step by step (firmware revision 30)

All of it has flown in the simulator, to every line of the scoresheet (208 points, arena 2), and none of it in water (measured-bars 171 to 177). One step a dive, tether on, someone at the kill switch, the outside
camera running. **A step that fails ends the ladder there**: the next one stands on it. Before the first: `connect --params-out`, flash the latest
`esp32-icm-arati`, and `bringup_check` says 30.

| step | do | passes when | if not |
|---|---|---|---|
| 1 hold | `ros2 run arati_planner arati set_mode --target_name POS_HOLD` over tiles, 60 s, hands off | it stays within 10 cm of a mark on the floor, and no motor stops and starts by ear | listen again with `MOT_KEEP_TURN` 0. Drift with a steady hull is the floor speed: look at the bottom picture |
| 2 legs | `ros2 run arati_planner arati move_distance --target 2.0` and `--target -2.0`, three times each | within 10 cm of a tape, and it sets off gently | write down along and aside separately: a steady share along is the scale, aside is the heading |
| 3 seeing | a red flare on a taped spot 3 m ahead, hull held: `ros2 run arati_planner arati around` | its range within 15 % and its bearing within 3 degrees, for a minute | the model or the calibration, not the control: film it and stop here |
| 4 short of it | `ros2 run arati_planner arati go_to_seen --target_class flare_red --axes turn,ahead --target 1.5` | it stops 1.5 m from the pole, within 20 cm, without swinging past and back | the log says where the board had it: compare with the tape |
| 5 from behind | turn 120 degrees away, and step 4 again | it turns first, then swims straight at it | it slides off sideways: the board is older than 29 |
| 6 into it | the same with `--target -0.4` | the bow meets the pole, and it stops within half a metre beyond | watch from the side which way it missed |
| 7 the gate | `ros2 run arati_planner mission sauvc_navigation`, the orange flare out of the water | through, no post touched, three times | widen nothing: find out where it thought the gate was (`around`) |
| 8 the orange flare | the same with it standing on the way, on a soft foot | passed by at least 30 cm, three times | touching it ends an attempt: not before this passes |
| 9 the flares | `ros2 run arati_planner mission sauvc_full`, no dropper | all three found, then met in order | note which it did not find, from where, and keep the film for training |
| 10 the drum | dropper wired, `ARATI_DROPPER_CHANNEL` set to its channel | three balls of three inside | hold the hull over the drum by hand and drop one: is it the hull or the dropper? |

**Before 7, measure two things with a tape and put them on the map** (`course_survey`, metres from the start): the gate and the Surfacing Square. A measured gate is swum to even when it cannot be seen from the start, which in murky
water it cannot, and without the gate nothing counts. The square is 20 points, and no model knows it: it is gone to only when it was measured.
**Before 9 put the flares there too** (Batighor, Map), by eye is enough: the mission looks there first.
**Record every dive** with the Recording tab's `training`: `training/from_run.py` makes pictures of it with everything the hull felt, the same evening.

## Every verb on the day: how to run it, what proves it

One line per verb in `reference/commands.md`. CLI is
`ros2 run arati_planner arati <verb> --field value`; a mission calls the same
verb as `arati.<verb>(...)` (vision: `vision.align` / `vision.move`). "Proves it"
is the value to look at, never the verb's own success line (CLAUDE.md §8.6).

| verb | needs | proves it | cannot be tested, and why |
|---|---|---|---|
| `arm` / `disarm` | kill switch known (or bench override) | HEARTBEAT armed bit flips; `/arati/state` `armed` | — |
| `set_mode` | — | the mode re-read off HEARTBEAT | — |
| `calibrate_depth`, `mission_reset` | disarmed, at the surface | depth reads 0.00 m afterwards | — |
| `set_depth` | healthy barometer; AUTO | `/arati/state` depth settles at the target; afterwards the board is in DEPTH_HOLD | the DEPTH_HOLD→AUTO crash seen 2026-08-07 needs a live barometer: watch for a reboot banner |
| `move_forward` / `back` / `left` / `right`, `pause` | AUTO (depth loop closes on every move); 0.7 | heading and depth held during the move; ACK REACHED | distance: no DVL. `calc_distance` brackets it with the downward camera |
| `turn`, `yaw_left`, `yaw_right` | AUTO; `turn` absolute needs `MAG_YAW_REF` | `head` before and after | heading truth in a steel-framed pool is the compass's own |
| `style_roll` | roll thrusters in the mixer | the roll itself, on video | **not testable**: no firmware frame maps the roll pair (0.7) |
| `stop`, `surface` | — | depth goes to 0 after `surface`; `surface` is the last motion | — |
| `fire` | the channel's `SERVOn_ROLE` = SWITCH | the payload fires, on video | — |
| `motor_test` | armed | the named thruster spins | — |
| `head` | — | matches a phone compass held on the hull | — |
| `vision_align`, `vision_move` | a model that emits the class; camera calibrated | the log line "entered POS_HOLD" (or "entering DEPTH_HOLD automatically") with "it will hold the depth it is at now, X m", then depth flat on `/arati/state` while it aligns | the target class must exist in the day's model (`set_model`) |
| `go_to`, `locate` | `localization:=true`, flow, a course prior | `locate` sigma, then the hull at the point on outside video | absolute position truth: only the outside camera and the tape |
| `calc_distance` | downward camera, flow | metres against a tape on the pool floor | — |

Each depth-hold verb (`vision_align`, `vision_move`, `go_to`) **enters POS_HOLD itself when the
board takes our flow, else DEPTH_HOLD**, and holds the depth the hull is at when it enters, never an earlier
`set_depth`: Hengla resets the depth loop on every mode change. So `set_depth`
first, let it settle, then align. At the surface the log says so. `keep_mode=true`
stays in STABILIZE, where nothing holds depth.

---

## 1 — The depth loop, closed in `AUTO` for the first time (G1)

**Status: passed in water 2026-12-15** at `DEPTH_P` 1.2 / `I` 0.3 / `D` 0.2, tuned that day
(measured-bars §124); the dives overshot 4.7 to 14.5 cm, which the depth cascade of
§128 answers, built and not yet flown. The plan below is kept as it was run.

**Why first:** every move verb on srot enters `AUTO`, which closes the depth
loop. Until this passes, §2 onward cannot run at all. The board has closed depth
before, in `DEPTH_HOLD` on the old hull (the firmware team's 2026-08-06/07
tests, which settled on `D` 0.01 and crashed going from `DEPTH_HOLD` to `AUTO`), so
watch that transition first.

Follow the two armed bench checks in
[`srot-integration.md`](srot-integration.md). An in-air move is **not**
partial validation — at ~0 m, target and measurement agree.

**Caution: the bench predicts overshoot, and only water measures it.** With the gains
`DEPTH_P` 2.0, `DEPTH_I` 0.1, `DEPTH_D` 1.0 the bench's worst case is 0.21 m; the old
0.5 / 0.1 / 0.01 reached 0.66 m (measured-bars section 15.6). Read the three values off the
board before the first dive. Start shallow: a 0.5 m target, then 1 m, and keep **0.5 m**
of clearance below any target until the water record agrees. Watch `DEPTH_OUT` in a hold:
a steady swing of several centimetres every few seconds is the thrust-curve limit cycle of
section 15.6, not a gain problem, so check `MOT_SPIN_MIN` and `MOT_THST_EXPO` before
touching the depth gains. Do not run depth autotune to fix it: it caps `DEPTH_D` at 0.5 and would undo the 1.0 the bench chose.

**Pass:** commanded depth held within a stated band, no runaway, `DEPTH_OUT`
present. **Record:** depth, demand and mode for the whole run.

---

## 2 — Does the detector see competition props in this water?

Everything above the detector assumes it fires. Our recall has swung
**29.2 / 72.7 / 68.3 %** across venues, so this is measured per venue, not
assumed.

- run `vision_pi.launch.py` with `paused:=false` (the launch default is
  `true`, which consumes frames and publishes nothing — the defect that cost a
  day; it now warns)
- point at each prop at 1 m, 2 m, 3 m, 5 m
- **record:** `/detections` and `image_raw` for every approach

**Pass:** the props the mission needs are detected at the ranges the mission
needs. **Report:** per-prop, per-range detection rate and confidence.

---

## 3 — The gap distribution, in water (closes §50)

**Key point: The measurement the whole lock ladder is sized on, and it has only ever
been taken on a person in a room.**

Same runs as §2 — no extra work, just the analysis:

```
tools/studies/continuity_from_bag.py <bag> --label pool_<prop>
```

**Compare against the air recording:** 338 gaps, p50 116 ms, p90 1.12 s,
p99 3.04 s, max 7.64 s.

**Then, and only then**, the A/B in `config/ladder_candidate.yaml`: run the
same approach twice, once on `shipped` and once on `candidate`, and score
`lost` occupancy from `/lock`. **Pass for the candidate:** lower `lost` with no
increase in false holds. If it is not better in water, the shipped values
stay — the candidate exists to be refuted.

---

## 4 — The lock ladder on real props

Air numbers to beat, from the live run (§36): `detection 48.1 % · follow
15.5 % · anchor 11.2 % · lost 25.2 %`, anchor firing in 42 % of windows.

**Pass:** the anchor rung carries real gaps on a prop, i.e. `anchor > 0` in a
meaningful fraction of windows and `lost` below the air figure.
**Caution:** Do not expect the air numbers — a prop that leaves the frame is a harder
target than a person who walks back in.

---

## 5 — The checkpoint bank on props that repeat

- enrol on approach, then leave and return
- **Pass:** the bank re-identifies the same prop; `identity_ok` fires at the
  40-inlier bar (§25) and does **not** fire on a different prop.
- **Warning: The known failure to hunt:** a preloaded bank said "torpedo" while
  looking at the gate (§22). Point at the *wrong* prop deliberately and confirm
  it refuses.

---

## 6 — Loop closure: the first fix that ever reaches the filter

**Warning: Never fired. Not once, anywhere.** Needs the downward camera, a working
baro (0.2) and `floor_height` from the tile grating. Until 2026-11-18 it could not
fire at all: its self-closure guards read the newest place instead of the matched
one (`BUGS.md` B-117). Until 2026-11-19 switching it on crashed the lock's
setup on every camera (B-122), so no earlier report of it running is true. Now
a test stands the node up with it on; the real XFeat matcher has still never
closed a loop on the vehicle.

```yaml
# ~/arati/deck/bringup.yaml
nodes:
  arati_lock_downward:
    loop_closure: true
```

- swim a loop that genuinely revisits a spot, 30 s+ apart and 1.5 m+ travelled
- **Pass:** a closure fires **at the revisit and nowhere else**, with sigma
  composed from the stored checkpoint's own uncertainty.
- **Warning: Watch for the opposite failure:** `/arati/odom` jumping to a place the
  vehicle never was. A wrong fix is **believed** — the filter shrinks its
  covariance around it (§39) — so a single false closure fails this test.
- **Record:** `/arati/localization/fix`, `/arati/odom`, and the lock log's
  `loop closure N:` lines.

**Caution:** Bar derived on archive: **zero** false closures at 100 inliers across six
cross-venue pairs (§41). If water produces any false closure at 100, raise the
bar rather than keeping it.

---

## 7 — The flow scale cross-check (closes §44, unwires an orphan)

The two heights — tile grating vs `pool_depth_m − |depth|` — have **never been
compared**, because the barometer has never worked at the same time as the
grating.

- measure the real pool depth with a tape, set `pool_depth_m`
- **Pass:** the two agree within 20 %. If they disagree, the module reports
  it and **does not pick a winner** — `pool_depth_m` is the one nobody
  measures. Resolve it with the tape, not with code.

---

## 8 — Fouled lens vs changed world (§ health)

**Declared thresholds, never tested against a real fouled port.** The one
deliberate-damage test in this document, and the cheapest.

- get a clean lock, then **smear the port** (silt, a thumbprint, a bubble)
- **Pass:** the log says `the CAMERA looks degraded, not the scene`
- then **occlude the target instead**, port clean
- **Pass:** it says `the VIEW changed, the camera is fine`

**Warning:** If both read the same, the separator is not a separator and its thresholds
(`COLLAPSE_FRACTION`, `FOULED_FRACTION`) need measuring rather than declaring.

---

## 9 — Things that only exist as numbers until someone swims them

| item | what water decides |
|---|---|
| **XFeat INT8 on the chip** (§38) | 19/20 columns cleared the bar on archive. Re-run the murky table on *this* pool's footage |
| **640 vs 320 pose precision** (§42) | 2.74× more precise on a synthetic warp. Does it survive real range and turbidity? |
| **Downward camera as a DVL** | verified to 1.09 cm over 30 cm **in air**. No in-water velocity number exists at all |
| **Field of view in water** (§3) | 46.7° (downward) and 53.6° (forward) are Snell's law applied to calibrations taken **in air**; neither has been measured in water. Put the board underwater, run `ros2 launch arati_batighor calibrate.launch.py medium:=water` (or set water in Batighor's Calibrate panel), and compare the fitted HFOV with the computed one. Pass: within ±1.5°. A miss shifts every range and every flow velocity by the same fraction |
| **Approach band** (§46) | confidence peaks mid-range on archive. Does the peak sit at the same apparent size in this water? |
| **Fine-tuned XFeat** | only if the checkpoint sweep says it wins on the held-out venue |
| **Time-to-contact from scale** (§62) | tau swings as much as its own value (p50 2.5 s, frame-to-frame p90 27.2 s). Needs ONE run approaching a fixed prop at a **known constant speed from a known start range** — that makes true tau a straight line, so the filter becomes a fit instead of a guess. Cheapest item on this list; it settles tau for the approach controller that will need it |
| **`gate_sharks` in this water** (§59) | +84.2 points of separation at 0.30 on archive, against **+0.0** for `gate_rescue_repair`, which was retired on 2026-09-28 for it. Confirm the separation on this pool's water before trusting it, and swap in the day's model if it does not hold |
| **Orange flare chroma** (§60) | direction (+a*, +b*) held in every run; magnitude collapsed 20.2 → 0.8 between two SIM lighting setups. Only worth re-measuring with a real flare in frame, and only as a diagnostic |
| **The trackability floor** (§58) | `Follower.reset` now refuses below 2.0 grey levels. Measured on a GRID of boxes, mostly water and wall — so the 19.4 % refusal rate is an upper bound. What water decides is the rate on REAL detection boxes |

---

## What to bring back

1. **Every bag.** `~/arati_runs/`, copied off the vehicle before it is powered
   down.
2. **The `continuity_from_bag.py` output** for each prop.
3. **A yes/no per section above** — not a narrative.
4. **Key point: Any number that contradicts this file.** Three results were retracted
   this week; the ones that hurt were the ones nobody went looking to refute.
