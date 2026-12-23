# Pool day

The order of operations for an in-water session, and the reasons behind it. Nothing here is a
ritual: every step exists because skipping it cost a run.

**The commands, first to last, with examples, are in the README:
[Pool day: first command to last](../../../README.md#pool-day-first-command-to-last).** This page is
the reasons, and the long form with the cameras.

---

## Before the vehicle gets wet

```bash
source tools/pool/pool_session.sh <label>     # SOURCE it in every terminal — one folder per run
ros2 run arati_manager bringup_check
```

`bringup_check` grades each subsystem and exits non-zero on a real fault. Read the three
lines that matter:

- **Firmware revision** — the host refuses to arm below its floor, because an older revision
  inverts yaw.
- **Barometer** — variance, not just presence. A per-sample plausibility band cannot see a
  noisy sensor, and an unhealthy barometer makes the board refuse **every** move verb while
  still arming.
- **Depth loop settled** — refuses to arm while the depth controller is saturated.
- **Water-tuned parameters** — the depth, attitude and turn settings the missions flew on
  2026-12-15. A difference is a warning with the `connect --param-set` line that undoes it;
  `DEPTH_FLTE` missing means the firmware lacks srot #191.

Then record what the board is configured with, and compare it with the last session:

```bash
ros2 run arati_manager connect --params-out "$ARATI_RUN_DIR/params.json"
ros2 run arati_manager connect --params-diff <last session>/params.json "$ARATI_RUN_DIR/params.json"
```

The snapshot is read-only and exits non-zero when the board's stream left gaps, naming the
missing indices. It also records the build the board reports (behaviour rev, version, tag:
compatibility data, not proof of the binary), and the diff warns when the two snapshots
came from different builds, where a changed value may be the firmware's new default rather
than an edit. The diff exits 1 on any difference. A changed `FRAME_REVERSE`, motor
direction or depth gain between sessions is a reason to stop before arming, not a footnote.

Nothing in the stack resets parameters, reboots the board or enters its bootloader; a
reset also clears the learned motor directions and flips `FRAME_REVERSE`. The one tool that
saves to flash is `tools/pool/srot_fix_gcs_id.py`: it refuses an armed board, reads every
write back and waits for the board's own "Params saved" line
(`test_maintenance_commands_stay_out_of_the_stack.py`).

**Warning: Every on-board move holds depth, `move_forward` included, so an unhealthy barometer
denies them all.** The vehicle arms and then does not move. `bringup_check` reads the barometer's
health. The loop held 0.2 m in water on 2026-12-15 (measured-bars §124); a leak or link-loss
ascent, which uses the same loop, has not been tried in water.

## Watch what the board is actually saying

```bash
ros2 run arati_manager connect --watch
```

Both battery packs, per-ESC RPM and temperature, the depth controller's own command, error and
output, leak, kill, water temperature, heap and stacks. A value the board cannot stand behind
renders `--`, never `0.0`.

**Kill switch:** confirm it is live before anything is armed. The kill line has three
states: `clear`, `ENGAGED`, and `UNKNOWN` when the second board's link is down, which
refuses arming unless the bench override is set. On rev-15 firmware an engaged switch also
says why: `encoder fault latched` (clear it at the second board) or `not an encoder fault`
(the switch is OFF, or a reason the board cannot name).

## Bringing the stack up

On Kutum, `arati-up` (`kutum/stack.sh`) starts the manager in tmux without cameras or
localization, records every topic (zstd MCAP, raw images left out) and the board's raw stream into one folder, and reopens
the same session after a dropped cable. `arati-up vision:=true localization:=true` adds the rest.
By hand it is:

```bash
ros2 launch arati_manager bringup.launch.py vision:=true
```

Bring it up **bare first** if anything is unfamiliar — control only, then vision, then
localization. Every capability is a switch, and that is exactly so a fault can be isolated
instead of argued about.

Check before trusting vision: the whole graph first (both cameras and detectors, trackers,
lock ladders, flow, the board's IMU and state, odometry; exits 1 on a FAIL), then the target:

```bash
ros2 run arati_vision vision_check
ros2 run arati_vision vision_check --camera forward --require-class gate
```

Require the model stem, a non-empty class allowlist, **and** a live alignment line. A missing
`<stem>.yaml` sidecar yields an empty allowlist and a silent `[]` every frame, with every node
looking healthy.

## Arming

1. **Propellers clear.** Hands, tether, tools, cable ties.
2. **A human on the kill switch**, watching the vehicle, not the laptop.
3. `ros2 run arati_planner arati arm` — and expect the interlocks to refuse if something is
   wrong. A refusal here is the system working.
4. First motion is a small one, on the surface, with someone able to reach it.

## During a run

- **`stop`, `surface` and `disarm` always work** — they bypass the busy gate, so they work
  mid-mission and mid-verb.
- Ctrl-C on the manager stops and disarms.
- The board surfaces on its own if the link goes quiet for 5 s, if it leaks, or if the
  thruster battery sags — whether or not the Pi is alive.
- Record the run:

```bash
tools/pool/pool_record.sh record <label>
```

## The bottom-tracking run

**BUILT, NEVER FLOWN.** This is the run that shows whether the downward camera measures
distance, drift and path in water. `arati-up` alone starts with vision off, so on the last
pool day no downward flow was sent and none was recorded. Name the switches:

```bash
arati-up vision:=true localization:=true pool_depth_m:=1.60
```

1. **Tape the height.** `pool_depth_m` is metres from the downward lens to the floor with the
   hull at the surface, where depth reads 0. An error in it is the same error in every
   distance: 2 % of height is 2 cm in a metre.
2. **Is the board taking the flow?** Held over the floor by hand, disarmed:
   ```bash
   ros2 topic echo --once /arati/velocity_uplink/status
   ```
   It must end `the board is accepting`. `NOT DELIVERING` or `REJECTING` names the cause;
   stop there and fix it, because every measured leg will refuse.
3. **Is it the right way round and the right length?** Mark, slide the hull 30 cm forward by
   hand along a tape, read; mark again and slide it 30 cm right:
   ```bash
   arati travel --phase mark
   arati travel
   ```
   It says metres forward and right, the time the camera was blind, and the speed. It fails when
   the camera gives no speed now. Forward and right are positive. A wrong sign
   here is a hull that runs away from its hold: stop, and do not fly a measured leg or a vision
   verb (they hold the point on this flow too; `--keep_mode true` in DEPTH_HOLD does without it). Both signs
   wrong means the camera sits stern up and its de-rotation gains are not fitted yet; one sign
   wrong is a bug (BUGS B-170).
   **Outdoors, or with sun on the floor:** hold the hull still by hand for ten seconds between `arati travel --phase mark`
   and `arati travel`. It should say under 5 cm. The light on the floor moves, and a tracker that follows it reports
   it as speed; the flow log says `the light on the floor moves` when that was caught, and `light=` counts the samples
   that came from the whole picture instead. More than 5 cm with `light=0` means nothing caught it: fly no measured
   legs in that light (measured-bars 154).
4. **Let one dive measure the floor.** `arati set_depth --target -0.7`, or as deep as the pool
   allows: at least 0.5 m of change, over flat floor. The flow log says `the dive says the floor is ... m down`, and
   `ros2 topic echo --once /arati/flow/height_source` says `dive` when it is surer than the typed
   depth. `FLOOR DEPTH DISAGREES` means one of the two is wrong: tape the pool before any
   measured leg (bottom-tracking, section 7).
   Then a full circle each way on the spot, `arati yaw_right --target 360` and
   `arati yaw_left --target 360`, and read the end of the last line. When
   `camera offset` is more than 1 cm from `in use`, put it in `frames.yaml` (`imu_to.downward_cam`) and
   restart the manager: a wrong offset reads every turn as travel.
   Then localization, with nothing in the pool: `mission localization_check` dives, declares the spot
   (0, 0), drives 1.5 m ahead and back with `go_to`, and says how far off the filter thinks it is.
   Tape that.
5. **Mark the floor** at the start point, then run it on the tether. (The day before, on a PC:
   `tools/bench/rehearse_run.sh` flies and scores the same mission with no vehicle.)
   ```bash
   mission bottom_track --dry-run
   mission bottom_track --countdown 0
   ```
   A diver tapes where the hull rests in the pause after each leg.
6. **Score it before leaving the pool.** The truth file's format is in the mission's own
   text. A run with missing truth is INCONCLUSIVE, not a pass:
   ```bash
   tools/pool/bottom_track_score.py ~/arati/runs/<run>/bag truth.json
   ros2 bag info ~/arati/runs/<run>/bag | grep -E 'flow_path|velocity_uplink|downward/stream'
   ```
   Each of the three must have a count above 0. The downward stream is what a wrong
   distance is explained from afterwards.

The bars are measured-bars §131, set before the run.

## After each run

- A scorecard lands in `ARATI_RUN_DIR`: every verb, its outcome, the goal id, what the camera
  saw. Read it before deciding what the next run changes.
- Replay the bag rather than re-flying the same experiment:

```bash
tools/pool/pool_record.sh replay <bag-dir>
```

- **Write the number down.** A measurement that stays in a terminal scrollback becomes an
  opinion by the next session. [`measured-bars.md`](../measured-bars.md) is where it goes, with
  its conditions.

## Change one thing at a time

The recurring failure in this project is not a broken subsystem; it is two changes in one run
and no way to tell which one moved the result. If the day has three questions, it has three
runs.

Related: [`first-swim.md`](first-swim.md) (the control-only route, step by step) ·
[`foxglove-and-bags.md`](foxglove-and-bags.md) ·
[`srot-integration.md`](srot-integration.md) ·
[`capability-map.md`](../capability-map.md) · [`ROADMAP.md`](../ROADMAP.md)
