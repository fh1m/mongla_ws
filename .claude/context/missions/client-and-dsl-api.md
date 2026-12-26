# Mission DSL and client API

Three layers, one action:

1. **`AratiMission`** — the mission language. What you call inside `def run(arati)`.
   [`arati_dsl.py`](../../../src/arati_planner/arati_planner/arati_dsl.py)
2. **`AratiClient`** — the blocking action client underneath it: deadlines, cancellation,
   typed failures. [`client.py`](../../../src/arati_planner/arati_planner/client.py)
3. **`Arati`** — the manager-side facade that *implements* the verbs. Mission code never
   instantiates it. [`arati.py`](../../../src/arati_control/arati_control/arati.py)

Every verb in [`command-reference.md`](command-reference.md) is reachable from all three.

---

## A mission

```python
from arati_planner.client import TaskAbandoned

def run(arati, log=None):
    arati.mission_reset()              # clear old state, re-zero depth at the surface
    arati.use_budget(900, reserve_s=45)

    try:
        arati.arm()
        arati.set_depth(-0.8)

        with arati.task('gate', deadline_s=120):
            if arati.vision.align('gate', yaw=0, lat=0, gain=30, duration=60):
                arati.vision.move('gate', fwd=None)     # drive through
    except TaskAbandoned:
        arati.note('gate', 'ran out of time', success=False)
    finally:
        arati.surface()
        arati.disarm()
```

Run it with `ros2 run arati_planner mission <name>`. The `finally` block is not optional
style: a mission that raises must still surface and disarm.

---

## Moving

```python
arati.arm(timeout=15.0)
arati.disarm(timeout=20.0)
arati.set_mode('STABILIZE')

arati.set_depth(-0.8, timeout=30)          # negative metres = below the surface
arati.move_forward(3.0, gain=40)           # seconds, and a thrust CAP
arati.move_left(2.0, gain=35)
arati.turn(90.0)                           # absolute heading; direction chosen for you
arati.yaw_right(45.0)                      # relative

arati.stop()                               # the board's MOVE_STOP brake
arati.pause(2.0)                           # hold station: the board's MOVE_HOLD
arati.fire(DROPPER_1_CHANNEL)              # a board channel, by name from competition_config
arati.surface()                            # the LAST motion: every verb above re-enters AUTO
```

**`gain` is a ceiling, not a target.** **Depth is negative.** Both are worth saying twice.

## Seeing

```python
arati.vision.align('gate', yaw=0, lat=0, gain=30, duration=30, fallback=creep)
arati.vision.move('gate', fwd=80, mode='area', gain=35)
arati.vision.through('gate')                 # one move of the board's, through its middle and 1 m on
arati.vision.touch('flare_red')              # the bow into it, 0.4 m on, and back off
arati.vision.over('drum_blue')               # find it ahead, end with the downward camera above it

arati.detected('gate')                 # seen within the last second?
arati.wait_for('gate', timeout=8)      # block until seen
arati.follow('warmup')                # a line drawn on the pool map, or points: [(3, 0), (5, 2)]
arati.search('gate', how='forward')    # look for it, 30 s at most; True when seen
arati.where('gate')                    # 'left' | 'center' | 'right' | 'unknown', and .known, .range_m, .bearing_deg
arati.can_see('gate')                  # ...and if not, why not
arati.side_on('fire', 'bin')           # which side of the structure the symbol is on
arati.outline('gate')                  # the largest contour, when segmentation is on
```

`detected()` asks about a **window**, not a single frame — a class that flickers out of
individual frames still counts as present for a second. An `if detected()` runs once; a
moving search needs a loop.

### Reading a vision result

Both verbs return a result that is truthy only when the target was actually reached, and that
carries what the camera last saw:

```python
res = arati.vision.align('hole', lat=0, duration=25)
res.status        # 'ALIGNED' | 'LOST' | 'TIMEOUT' | 'NO_CAMERA' | 'ABORTED' | 'DRIFTED' | 'FAILED'
                  # a pass-through move: 'ESTIMATED_CROSSING' | 'COMMIT_UNVERIFIED'
res.saw_target    # was it ever seen?
res.x_px, res.y_px  # signed pixels from centre at the last sighting; NaN if never seen
res.last_err_px   # residual from the goal
res.fill          # how much of the frame it filled (move)
res.fired         # the board's answer, when a shot was requested
res.elapsed_s
```

Check `saw_target` before reading `x_px` — `NaN < threshold` is silently False, so a
never-seen target slips straight through a naive guard.

## Measuring

```python
arati.range_to('gate')            # metres, with a sigma
arati.bearing_to('gate')          # degrees off the nose
arati.floor_range()               # to the point under the camera
arati.floor_height()              # height above the floor
arati.pose()                      # the filter's current estimate
arati.travel()                    # metres and speed by the downward camera alone; .since(earlier) is a leg
arati.motion()                    # is the hull actually moving?
arati.fix_from_prop('gate')       # a position fix from something we recognise
arati.place_prop('bucket')        # the inverse: where that prop really is
arati.standoff_for_prop('board')  # how far back to sit for this prop
arati.hfov_water_deg()            # this camera's real field of view, in water
```

Every one of these goes through the measured calibration and the flat-port refraction
correction. They return `None` rather than a guess when the inputs are not there. Before a
camera's CameraInfo arrives, range and bearing run the same port model on its measured
field of view, and a fix built from them carries the extra 1.264 deg of an unknown
principal point; `floor_range` refuses until the calibration is live.

## What stands around the hull

Everything a camera has seen since the arm is on one map, which the manager keeps and publishes on `/arati/around`:
where each thing stands, how sure that is, and what became of it. A mission reads it, so it can go back to a flare it
saw on the way to the gate:

```python
for thing in arati.around('flare_red'):       # nearest first; arati.around() is everything
    thing.range_m, thing.bearing_deg          # from the middle of the hull, + right of the bow
    thing.sd_m, thing.hits, thing.ago_s       # how well known, from how many pictures, how long ago
arati.mark(thing, 'done')                     # 'done', 'tried', 'avoid': left out of around() from now on
arati.held_heading()                          # the heading the board is holding, not the one it rocks through

```

`arati around` prints the same map. Places are metres on the downward camera's path from the arm, so with no path there
is no map, and a new arm begins a new one. `arati.search(name, how='last_seen')` turns to it. How far a place is off is in measured-bars 167.

`arati.go_to_seen(name, axes='turn,ahead', target=2.0, speed_mps=0.2, timeout=30)`, 2 m being what it stops short by, hands the flight to the board (firmware revision 27): it
keeps the place itself and closes on it at 500 Hz, through pictures that miss the thing. A target below zero goes that far past it (revision 29). `align`, `through`, `touch` and
`over` use it where the board has it, and steer from the Pi where it does not.

## Navigating to something known

```python
arati.use_course('sauvc26')       # load the venue's priors
arati.start_at()                  # on the start mark: (0, 0), facing bearing 0
arati.acquire('gate')             # search until it is in view
arati.goto_prop('drum')           # approach something at a known place
arati.anchor_on('gate')           # take an absolute heading from a known bearing
arati.absolute_heading()          # ...and read it back
```

Course files live in `arati_localization/courses/`, and your own copy in `~/arati/deck/courses`
wins over the packaged one — so a survey on competition day needs no rebuild. The full order is
`$ARATI_COURSE_DIR`, the deck, the legacy `~/.arati/courses`, then the package.

A course also carries the venue's floor, and `use_course` hands it to optical flow while the
mission runs, so the depth that scales every flow velocity comes from the venue file rather
than a launch argument:

```yaml
pool:
  depth_m: 1.6        # what flow assumes
  depth_min_m: 1.2    # where a sloping floor really lies; widens flow's sigma
  depth_max_m: 1.6
```

A course with no `depth_m` leaves flow on the `pool_depth_m` it was launched with, and the
log says so. Prop widths live in one other file, `target_geometry.yaml` (deck copy
`~/arati/deck/target_geometry.yaml`), keyed by class, and follow every target switch.

## Managing the run

```python
arati.use_budget(900, reserve_s=45)         # the clock starts on a successful arm

v = arati.worth_attempting('torpedo', points=300, worst_case_s=120,
                            fallback_s=25, fallback_points=100)
if v.mode == 'full':      ...
elif v.mode == 'fallback': ...                # e.g. fire blind, keep the points
                                              # v.mode == 'skip' → do not start

with arati.task('torpedo', deadline_s=90):   # cancels the goal in flight at the deadline
    ...

arati.note('navigation', 'unconfirmed: blind transit', success=False)
arati.countdown(10)                          # tether-removal banner
arati.log_scoreboard()                       # what happened, verb by verb
```

Without `use_budget()` nothing is rationed — every verdict is "attempt, full". That is the
opt-out: not calling it.

### A declared plan

For a run of several tasks, declare them and let the DSL fly the list:

```python
arati.use_budget(900, reserve_s=60)
arati.run_plan([
    arati.step('gate',   points=100, worst_case_s=120, run=gate,
                fallback=blind_transit, fallback_s=25, fallback_points=40),
    arati.step('bins',   points=200, worst_case_s=180, run=bins),
    arati.step('flares', points=50,  worst_case_s=90,  run=flares),
])
```

`run_plan` asks the budget for a verdict **between** steps, from the live clock — never once, up
front, because by the second task the clock has moved and the world has changed. Per step it:

| | |
|---|---|
| the verdict | runs the full body, the fallback, or nothing |
| the deadline | each body runs inside its own `task(...)`, so an overrun is cancelled in flight |
| `TaskAbandoned` | caught — **a task that cannot be finished must not cost the run** |

`run` and `fallback` are **callables**, never verb names: a mechanism that accepts a verb name can
be pointed at `disarm` by a config edit. `order='by_value'` sorts by points per second first — use
it to decide what to *drop*, not the order to swim, because it does not know where the props are.

It returns `[(name, outcome)]` with outcome one of `full`, `fallback`, `skipped`, `abandoned`.

`task()` is what turns a deadline into a *clean* abandonment: the in-flight goal is cancelled
(the vehicle brakes and neutralises as with any cancel) and `TaskAbandoned` is raised so the
mission takes its fallback. Nested tasks keep the earlier deadline, and the safety verbs are
never blocked by one.

## Configuring vision live

```python
arati.use_camera('downward')       # switch the sticky camera and the live detector
arati.set_model('sauvc_sim')
arati.set_classes('final_gate')
arati.set_conf(0.15)
arati.set_vision_param('lost_grace_s', 1.5)   # a manager tunable, for this mission
arati.pause_detector('forward')
arati.resume_detector('downward')
arati.save_evidence('forward', 'after_align')  # write the annotated frame beside the run
```

Setting a model or class aborts loudly if the detector node is not on the graph. That is
deliberate: the alternative is a mission that idles forever against a target nothing is
looking for.

## The escape hatch

Any name the DSL does not define is forwarded to the raw client, so a new verb works from a
mission before anyone writes a wrapper:

```python
arati.send('mission_reset')
arati.calibrate_depth()           # reaches the action server through the same path
```

---

## Underneath: `AratiClient`

```python
from arati_planner.client import AratiClient, MoveRejected, MoveFailed, TaskAbandoned

client = AratiClient(node)
client.wait_for_connection(timeout=15.0)
result = client.send('move_forward', duration=5.0, gain=60.0)
client.cancel_active()                 # from another thread, or a deadline
client.last_goal_id                    # the same 8 hex characters the manager logs
```

| Exception | When |
|---|---|
| `MoveRejected` | the server refused the goal |
| `MoveFailed` | it ran and reported failure — including a verb the manager does not know |
| `MoveTimeout` | no result inside the budget |
| `TaskAbandoned` | a task deadline passed; the goal was cancelled |

`MoveFailed` (and `MoveTimeout`, which is one) carries **how** it ended, as `exc.code` and
`exc.code_name`, the same values as `Move.Result.code`:

| code | means | what a mission usually does |
|---|---|---|
| `DENIED` | refused before it started: an unknown verb, a bad field | a bug in the mission; stop |
| `FAILED` | could not be done: a board failure or cancellation, or an exception | read the reason and `connect --watch`; surface |
| `TIMEOUT` | a deadline passed with no answer | retry once, or move on |
| `ABORTED` | cancelled, by the operator or an abort | stop; someone meant it |
| `PREEMPTED` | a newer goal took over | usually expected |

A cancelled SROT move includes the latest board warning received between its
request and terminal ACK, when available. Arati reports a newer move as the
reason only if it sent one before receiving the cancellation.

```python
try:
    arati.move_forward(4.0, gain=40)
except MoveFailed as exc:
    if exc.code == Move.Result.TIMEOUT:
        arati.move_forward(4.0, gain=40)        # one retry
    else:
        raise
```

The client blocks on purpose. A mission is a script, and a script that reads top to bottom is
one a tired person can debug at the poolside at midnight.

---

Related: [`command-reference.md`](command-reference.md) ·
[`vision-results.md`](vision-results.md) · [`mission-cookbook.md`](mission-cookbook.md) ·
[`packages/arati_planner`](../packages/arati_planner/README.md)
