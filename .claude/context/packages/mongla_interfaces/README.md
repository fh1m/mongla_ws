# mongla_interfaces — the whole cross-package surface

**Messages, and one service for the operators · [`src/mongla_interfaces`](../../../../src/mongla_interfaces)**

One action and one state topic. That is the entire contract between the mission layer and the
vehicle; everything else in this codebase is an implementation detail behind it.

---

## `Move.action` — one action, thirty-one verbs

Every command is the same message with a different `cmd` string. Adding a verb does not add a
topic, a service or a message type.

```
# goal
string cmd            # 'arm', 'move_forward', 'vision_align', …
float32 duration      # seconds, for timed moves
float32 gain          # a SPEED CAP in % thrust, not a target speed
float32 target        # depth, heading — whatever the verb means by it
…plus the vision fields: camera, target class, axes, pixel offsets, fill, fire channels

# result
bool    success
string  message       # human-readable outcome
float32 final_value   # the verb's typed outcome code
```

Three decisions inside this file are worth knowing:

**An action, not a topic.** A goal can be cancelled, it reports when it finishes, and only one
runs at a time. A mission interrupted mid-move still lands somewhere defined — a topic would
give neither the cancellation nor the answer.

**`gain` is a ceiling, never a target.** `gain=40` means "never exceed 40 % thrust". A control
loop is free to use less, and usually does.

**The vision verbs never fail.** They return `success=True` with an outcome code — aligned,
lost, timed out, no camera, aborted — because "I could not see it" is a normal outcome for a
mission to branch on, not an exception to crash into.

## `MonglaState.msg` — what the vehicle is doing

```
std_msgs/Header header
bool    armed
string  mode
float32 yaw_deg
float32 depth_m
float32 battery_voltage
```

Published when something changes, plus a slow heartbeat.

## `MonglaSafety.msg`: leak, kill and the barometer, on `/mongla/safety`

```
std_msgs/Header header    # the same header as the /mongla/state it was published with
int8    leak              # SAFETY_UNKNOWN 0 / SAFETY_CLEAR 1 / SAFETY_TRIPPED 2
int8    kill_switch       # UNKNOWN with no second-board link (the firmware sends 0 then)
int8    baro              # CLEAR = fault code 0; TRIPPED = any other code
string  baro_text         # the fault code as words, '' when unknown
```

## `MoveReport.msg`: the board's running move, on `/mongla/move_report`

```
std_msgs/Header header
string  phase      # idle/cruise/brake/turn/dive/style/hold/done, 'unknown N', or ''
string  type       # forward/back/.../arc, 'unknown N', or ''
float32 progress   # 0..1, NaN when not reported
```

From the board's MV_STATE / MV_TYPE / MV_PROG, published at 20 Hz. The board streams them
every 300 ms while a move runs and goes quiet between moves, so a report older than
`MOVE_REPORT_MAX_AGE_S` (1 s, three board ticks) reads `''` and NaN, never the phase last
heard. A hint for the operator (the Batighor deck shows it) and the recorder; the terminal
ACK alone decides completion (#615).

Their own messages, not fields on `MonglaState`: a bag replays against today's definition, so a
field added to a recorded message leaves every earlier bag undecodable (0 of 39534 state
messages, 2026-11-22). Both messages are frozen by `test_recorded_messages_keep_their_shape.py`.
A tri-state's default is UNKNOWN (0), never clear.

**A missing number is `NaN`, never `0.0`.** That is a safety rule, not a style choice: zero
depth is a *reading* — it means the surface — so a consumer cannot tell an absent sensor from a
surfaced vehicle if absence is written as zero. The same rule holds on the board, which
suppresses values it cannot stand behind rather than sending a plausible number.

## The rest

| File | Purpose |
|---|---|
| `msg/TargetPose.msg` | the pose of a recognised prop |
| `msg/TargetContours.msg` | outlines from segmentation |
| `msg/TargetCorrespondences.msg` | image points matched to model points, for pose solving |
| `srv/Helm.srv` | an operator's browser to Batighor's helm: take, give or release the pilot token, send a verb, start or abort a mission. Not on the mission path: it ends in a `Move` goal like any other ([`mongla_batighor`](../mongla_batighor/README.md)) |
| `msg/FloorHeading.msg` | a heading read off the pool floor (tile grid or lane line), stamped with its camera frame so localization can replay it there (BUGS B-91) |

---

Related: [`mongla_manager`](../mongla_manager/README.md) (serves the action) ·
[`mongla_planner`](../mongla_planner/README.md) (sends the goals)
