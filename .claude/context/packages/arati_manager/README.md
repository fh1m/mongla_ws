# arati_manager — the node that owns the vehicle

**[`src/arati_manager`](../../../../src/arati_manager)**

Exactly one process in the running system holds the link to the flight-control board. This is
it. Everything else — the CLI, a mission, a state machine, the web console — asks *this* node
over one ROS action, and it decides what actually reaches the hull.

That is a deliberate constraint, not an accident of history. Two processes writing motion
commands to the same vehicle is the kind of bug that looks like a broken sensor.

---

## What happens when you send a command

```
arati arm ─────► /arati/move (action) ─────► auv_manager_node
                                                    │
                                    ┌───────────────┼────────────────┐
                                    ▼               ▼                ▼
                          not a verb:        run ON THE BOARD   run HERE as a
                          Unknown command    as one primitive   host-side loop
```

The node answers three questions for every goal:

1. **Is this a verb at all?** A name that is not in the registry fails with
   `Unknown command` and puts nothing on the wire — a mission written for the old backend
   fails by name instead of silently doing nothing.
2. **Can the board do it better than we can?** Eleven verbs — the moves, turns, `set_depth`,
   `stop`, `pause`, `style_roll` — collapse into a single on-board primitive. The board runs
   and brakes the motion itself at 500 Hz and reports when it is done.
3. **Otherwise, run it here.** Vision alignment is the important case: a loop on this node
   streams axis demands while the board stabilises underneath.

### What the cameras see goes to one map and to the board

`node_seen.py` takes every new picture's boxes from every camera and does two things with them. It puts them on the map of
the run (`arati_control/around.py`, `/arati/around`): several things of one name, those out of sight, how sure each is.
And it tells the board (`LANDING_TARGET`, read since firmware revision 27) the bearing in this picture and the range by every look so far, stamped
with the board's own time of the picture. The board keeps one place for each name and flies to it with `go_to_seen`.
The log says when it stops telling and why (`[SEEN ] not telling the board what forward sees: ...`).

### One verb at a time, and only its owner can free the gate

Goals arrive on their own threads, so the node keeps a **gate**: the verb that claims it gets a
token, and only the holder of that token can release it. That is what stops a pre-empted verb
from freeing the gate its successor now holds (B-84). An unknown verb is refused before it
claims anything. While a verb runs, any other verb is rejected, except `stop`, `disarm` and
`surface`, which are accepted and pre-empt it.

```mermaid
sequenceDiagram
    participant A as goal A (move_forward)
    participant G as gate
    participant B as goal B (stop)
    A->>G: claim() → token 1
    B->>G: claim() pre-empts → token 2
    A->>G: confirm(move_forward)
    G-->>A: None — superseded before it started
    Note over A: aborts: "superseded before it started -- not run"
    A->>G: release(1)
    G-->>A: refused — token 2 holds the gate
    B->>G: confirm(stop) → token 2
    Note over B: runs
    B->>G: release(2) → gate free
```

## What it publishes

| Topic | What | Notes |
|---|---|---|
| `/arati/state` | armed, mode, heading, depth, battery | on change plus a heartbeat; a missing number is `NaN`, never `0.0` |
| `/arati/imu` · `/arati/imu_rates` | the board's inertial data | stamped with the board's own clock where available |
| `/arati/demand` | the forward (`x`) and lateral (`y`) demand in force on the board, `NaN` when unknown; `z` is always `NaN`, since the board reports no heave demand here | the estimator uses it to predict motion; see *where the demand comes from* below |
| `/arati/esc_rpm` | per-thruster RPM | from the board's ESC telemetry; a message count never proves a thruster is alive |
| `/arati/board_link` | what the link carries now: bytes/s against the 11520 the line can carry, frames/s per message type, the board's own drop rate and error count (its receive side), the share of the frames the board sent that never parsed here (its transmit side, from the MAVLink sequence numbers) and the bad frames per second, and every `NAMED_VALUE_FLOAT` channel with its age | once a second, over a 4 s window (`link_meter.py`). A channel silent for 3 s is `NaN` with its age, never its last value; drop and errors are `NaN` until `SYS_STATUS` arrives, and the host loss until a frame has. Batighor's `board_link` layout draws it |
| `/diagnostics` | the health board, every subsystem every second, as `diagnostic_msgs/DiagnosticArray` | a subsystem that is not reporting is STALE (level 3), never OK; Foxglove's Diagnostics panel draws it and `pool_record.sh` keeps it |
| `/arati/flare_order` | the competition order received over the radio | latched |

### A flare order is one observation

The host admits `FLARE_ORD`, `FLARE_NON` and `FLARE_AGE` only from the vehicle
system/component and one board `time_boot_ms` stream tick. A partial newer
triplet cannot borrow a field from the previous order. Conflicting fields in
one tick make that triplet ambiguous; duplicate packets cannot renew its
monotonic receipt age. Board restart detection clears the retained order.

The cached board age advances with monotonic time. The manager republishes the
retained `latched_at` estimate instead of subtracting a cached age from each new
publication time. Repeated telemetry for the same colour sequence and nonce
cannot make that estimate newer. Invalid or stale triplets produce no order.

This host-wall estimate still includes unknown first-delivery latency. It is
not an authenticated mission epoch, and it does not replace board-side retry
identity or radio queue expiry. The host snapshot and manager publication tests
cover these software boundaries; radio and vehicle behavior need their own
evidence.

### Where the demand comes from

The command-velocity model and the ZUPT gate both need to know what the thrusters are being
asked for, and must hear *unknown* rather than a guess. `SrotFC.demand()` asks three sources,
best first:

```mermaid
flowchart TD
    Q{"fresh heartbeat<br/>says DISARMED?"} -->|yes| Z["(0, 0) — known:<br/>a disarmed board drives nothing"]
    Q -->|no| E{"board's echo<br/>DEM_FWD + DEM_LAT<br/>both under 1 s old?"}
    E -->|yes| EV["what the mixer was handed<br/>— in every mode, board moves included"]
    E -->|"no (older firmware)"| H{"our own MANUAL_CONTROL<br/>under 0.25 s old?"}
    H -->|yes| HV["what we sent"]
    H -->|"no, or an SROT_MOVE ran"| U["None → published as NaN"]
```

The echo outranks our own record because in AUTO the board **discards** MANUAL_CONTROL: the
record would be a confident demand the thrusters never saw. The echo needs firmware with
[srot-control-board#33](https://github.com/RakibulIslam1/srot-control-board/pull/33); without
it, behaviour is exactly as before.

## Recorder shutdown ownership

The raw MAVLink recorder keeps its bounded queue and drops/counts a new record
when that queue is full. File writes, final flushing and closing belong to the
writer thread. `stop()` atomically ends admission and waits up to the existing
three-second grace for that owner. It never flushes or closes from the caller.
If I/O remains blocked, `stop()` returns `False` and reports incomplete shutdown;
the manager reports that step as incomplete and continues closing its other
observers. The writer retains its handle and bounded pending data until I/O
returns or the process exits. A timeout does not confirm those records persisted.

`True` means the writer finished its final I/O attempts; queue drops and recorded
I/O errors still apply, and the recorder does not promise `fsync` durability.
Messages after the stop boundary are outside that recording and are ignored.
Instances are single-use: manager bring-up already constructs a new instance,
and a second `start()` is rejected before opening/truncating a file. The previous
implementation never cleared its stop event, so restarting an instance was not a
supported fresh session.

`test_recorder_shutdown_ownership.py` holds a real buffered writer at controlled
I/O boundaries and expires only the wait budget. It checks bounded return,
exclusive finalization, unchanged overflow counting, restart refusal and honest
emergency cleanup reporting. These are native software tests, not disk or vehicle
timing measurements.

## Entry points

| Command | What it does |
|---|---|
| `ros2 run arati_manager start` | the node itself (also `auv_manager`, `auv_manager_node`) |
| `ros2 run arati_manager connect` | open the board's link and print everything it sends — no running ROS graph needed, but the workspace must be built and sourced (it is a console entry point). `--watch` for live, `--json` for machines |
| `ros2 run arati_manager bringup_check` | preflight that grades each subsystem and exits non-zero on a real fault; the board is checked whenever one answers (`--skip-mavlink` skips it, `--strict` fails on a WARN) |
| `ros2 run arati_manager autotune` | run the board's own gain tuning, in water, behind a typed confirmation |
| `ros2 run arati_manager flare_order` | send the competition's flare order to the vehicle over the radio |

`connect` **reports**; `bringup_check` **grades and gates**. Use the first to look, the second
to decide.

`connect` also names the firmware build. From firmware 77f963d the board reports a
128-bit build identity; `firmware_manifest.py` matches it against the CI build
manifests kept in `~/arati/deck/firmware/` (`$ARATI_FIRMWARE_MANIFESTS`), and only a
clean, unpatched CI build verifies. A local build reports its identity and reads
unverified, because CI did not build it. A `--params-out` snapshot records the same
identity, commit and verdict, so a parameter set says which binary it came from.

## The map

| File | Role |
|---|---|
| `auv_manager_node.py` | the node's core: link ownership, the reader thread, the action server, dispatch, shutdown |
| `node_setup.py` | bring-up: every node parameter, the board link, the recorder, the preflight reads |
| `node_telemetry.py` | what is published: `/arati/state`, imu, esc_rpm, demand, the console blocks |
| `node_vision.py` | the vision state the verbs read, and the uplinks to the board |
| `node_health.py` | the health report and the two watchdogs |
| `node_support.py` | the node's shared constants and the heartbeat thread |
| `bringup_check.py` | the preflight: its sections in order, and the exit code |
| `bringup_host.py` · `bringup_board.py` · `bringup_grade.py` | the checks of the computer, the checks of the board, and the PASS/WARN/FAIL line they all report in |
| `water_board_set.py` | the board parameters flown in water (measured-bars §124); `bringup_check` names any the live board differs on, with the command that puts it back |
| `srot_connect.py` · `srot_format.py` · `srot_changes.py` | reading the board, formatting it, showing what changed |
| `srot_autotune.py` | the operator's front end to the board's tuning routine |
| `srot_recorder.py` | raw MAVLink capture for later analysis |
| `vision_state.py` | per-camera detection cache: the subscriptions and what they last said |
| `vision_choice.py` | which box to steer on, turned into a pixel error (`bbox_error`, `Sample`) |
| `distance_state.py` | distance travelled, from the downward camera |
| `vision_tunables.py` | the live-tunable vision gains, in one place; set on the deck under `nodes:` in `bringup.yaml` |
| `dispatch_policy.py` | which goals the action server accepts while busy: only `disarm`, `stop` and `surface`, which pre-empt the running verb |
| `health.py` · `health_reporters.py` | subsystem health, reported rather than assumed |
| `kutum_health.py` | Kutum, the Pi and its Hailo-8, as one group in the same report: `kutum.pi_temperature` (the Pi firmware's 80 and 85 C), `kutum.pi_power`, `kutum.hailo` (graded by the zones and throttling levels the chip reports), `kutum.disk`, and `kutum.clock` (the RTC cell, the RTC against the system clock, and any wall-clock move during the session), the Pi power and disk rows with the preflight's own grades. Sampled every 10 s on its own thread, because `vcgencmd` can take as long as the executor's stall limit. Report-only: nothing acts on these rows |
| `connection_config.py` | connection profiles and network constants |
| `arati_runtime/launch_defaults.py` | reads `~/arati/deck/bringup.yaml` for bringup and every other launch file (it lives in the package they all depend on) |
| `yaw_source.py` | heading, read off the board's own fused attitude |
| `estimator/thrust_model.py` | eight signed ESC RPMs to a body-frame acceleration, for the estimator |
| `flare_order_send.py` | `ros2 run arati_manager flare_order R-B-Y` -- tells the vehicle the flare order |
| `launch/bringup.launch.py` | the whole vehicle: control, optional vision, optional localization |

## Running it

```bash
# the vehicle, with vision and the localization filter
ros2 launch arati_manager bringup.launch.py vision:=true

# control only — the smallest useful system
ros2 run arati_manager start

# is the board healthy enough to arm?
ros2 run arati_manager bringup_check
```

Every capability in the launch file is a switch with a default we can defend. Bring the
vehicle up bare, then add one at a time.

## Testing

```bash
python3 -m pytest -q src/arati_manager/test
```

No test needs hardware: the board, the cameras and the ROS graph are all faked at
their real boundaries. Several tests read the documentation in `.claude/context/` and fail
when a documented constant no longer matches the code.

---

Related: [`arati_control`](../arati_control/README.md) (what the verbs actually do) ·
[`arati_interfaces`](../arati_interfaces/README.md) (the action) ·
[The Shift](../../the-shift.md)

## Every module

<!-- modules:begin -->
Generated from each module's docstring by `tools/ci/gen_reference.py`; a module
with no summary line shows as *(no summary)* until it gets one.

| module | what it is |
|---|---|
| `armed_marker.py` | Tells the machine that the board is armed, in a file, while the board says so. |
| `auv_manager_node.py` | AUV Manager Node -- Terminal 1. |
| `bringup_board.py` | Bringup checks of the SROT board (`bringup_check`): firmware, barometer, depth loop, failsafe, memory, frame, Pico link, ESC warnings, ICM. |
| `bringup_check.py` | the pre-flight gate for the SROT vehicle. |
| `bringup_grade.py` | How every bringup check reports: a grade and one aligned line. |
| `bringup_host.py` | Bringup checks of the computer itself: ROS, disk, drivers, cameras, models, the Hailo, power. |
| `connect_report.py` | What `connect` prints: the vehicle, one section per subsystem. |
| `connection_config.py` | How the manager finds the SROT board. |
| `dash.py` | arati-dash: the vehicle on one terminal screen, for the tmux session. |
| `dispatch_policy.py` | Pure goal-acceptance policy for the /arati/move action server. |
| `distance_state.py` | manager-side bridge to the downward distance estimator. |
| `doing.py` | What the vehicle is doing: every verb the manager takes, as it starts and as it ends. |
| `firmware_manifest.py` | Which firmware build is on the board: its identity, matched to a CI manifest. |
| `flare_order_send.py` | ``ros2 run arati_manager flare_order R-B-Y --port /dev/ttyACM0`` -- tell the vehicle. |
| `health.py` | One health surface. Four states, and UNKNOWN is not OK. |
| `health_reporters.py` | Each subsystem's private dialect, translated once. |
| `kutum_health.py` | Kutum in the live health report: the Pi and the Hailo-8 on it, as one machine. |
| `link_meter.py` | What the SROT link is carrying now: bytes and frames per second, per type. |
| `localization_state.py` | the manager's view of `/arati/localization/state`. |
| `node_action.py` | The /arati/move action server: which goals run, how they stop, what they report. |
| `node_health.py` | Is the node alive, and is the mission: the health report and the three watchdogs (executor, mission, kill switch). |
| `node_seen.py` | What the cameras see, told to the board and put on the map of the run: every thing found, as a place. |
| `node_setup.py` | Bringing the node up: parameters, the board link, the recorder, the preflight reads. |
| `node_support.py` | The manager node's shared constants: one home, read by every part of the node. |
| `node_telemetry.py` | What the node publishes about the vehicle: state, IMU, demand, and the console blocks. |
| `node_told.py` | Where the props should stand, by hand: the course file's places, on the axes of the run's own path. |
| `node_vision.py` | The vision side of the node: the vision state the verbs read, and the uplinks to the board. |
| `srot_autotune.py` | ``ros2 run arati_manager autotune`` -- run the board's relay AUTOTUNE, deliberately. |
| `srot_changes.py` | Detect what CHANGED between two SROT telemetry snapshots. Pure, no I/O. |
| `srot_connect.py` | ``ros2 run arati_manager connect`` -- point at the SROT board, see the vehicle. |
| `srot_format.py` | One place that decides how a SROT value is rendered. Pure, no I/O, no pymavlink. |
| `srot_recorder.py` | Record the raw MAVLink stream so a dive can be replayed after the fact. |
| `vision_choice.py` | Which box the control loop steers on, and the Sample it is turned into. |
| `vision_state.py` | per-camera subscriber that the vision motion loop reads. |
| `vision_tunables.py` | ROS-param defaults for every vision_* command. |
| `water_board_set.py` | The board parameters Arati flew its own missions on, in water. |
| `yaw_source.py` | Heading, read off the board's own fused attitude. |
| `estimator/thrust_model.py` | Eight signed ESC RPMs -> a body-frame acceleration for the estimator. |
<!-- modules:end -->
