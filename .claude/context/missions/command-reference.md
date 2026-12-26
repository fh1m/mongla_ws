# Command reference — every verb on `/arati/move`

One action, twenty-five verbs. This page says what each one does, what it takes, and — the part
that matters on this vehicle — **where it actually runs**.

The canonical list is the `COMMANDS` registry in
[`arati_control/commands.py`](../../../src/arati_control/arati_control/commands.py). If a verb
is in this document and not in that registry, the document is wrong.

---

## Three shapes, one goal

| Shape | How you call it |
|---|---|
| **CLI** | `ros2 run arati_planner arati <verb> --field value` |
| **Mission DSL** | `arati.<verb>(...)` inside `def run(arati)` |
| **Action** | a `Move` goal with `cmd='<verb>'`, from any ROS client |

All three end up as the same goal on `/arati/move`, served by `auv_manager_node`. The CLI is
generated from the registry, so a new verb appears in it with no extra code.

## Where a verb runs

```
   your verb ───────┬─ on the board  11 verbs — one primitive, run and braked at 500 Hz
                    └─ host          12 verbs — a loop here, or a single message
```

| Group | Verbs |
|---|---|
| **On the board** | `move_forward` `move_back` `move_left` `move_right` `yaw_left` `yaw_right` `turn` `set_depth` `stop` `pause` `style_roll` |
| **Host loop or single message** | `arm` `disarm` `set_mode` `head` `surface` `mission_reset` `calibrate_depth` `calc_distance` `fire` `motor_test` `vision_align` `vision_move` `locate` `start_at` `travel` `go_to` |

There is no third group. A verb the board cannot run does not exist: the manager answers
`Unknown command` and nothing reaches the wire. A missing low-level capability is a firmware
pull request ([`upstream/`](../upstream/README.md)), not a host emulation.

> **Warning: A board-side move can still be denied.** Every on-board primitive runs in the board's
> automatic mode, which holds depth, so an unhealthy barometer refuses all of them, the search a
> vision verb falls back on included. The mode held 0.2 m in water on 2026-12-15
> ([measured-bars](../measured-bars.md) §124). See
> [`srot-integration.md`](../platform/srot-integration.md).

---

## Quick reference

Required fields have no default.

| Verb | Fields → default | What it does |
|---|---|---|
| `arm` | `timeout`→15 s | thrusters live |
| `disarm` | `timeout`→20 s | safe shutdown |
| `set_mode` | `target_name`, `timeout`→8 s | STABILIZE · DEPTH_HOLD · SURFACE · MANUAL · ACRO |
| `head` | — | read the current heading into the result |
| `stop` | — | halt now: the board's `MOVE_STOP` brake |
| `pause` | `duration`→2 s | hold station for N seconds: the board's `MOVE_HOLD` |
| `mission_reset` | — | clear the abort flag, zero the demand; re-zero depth if disarmed at the surface |
| `calibrate_depth` | — | re-zero the barometer at the surface (disarmed only) |
| `calc_distance` | `phase`→`start` | bracket a move and measure how far it went, from the downward camera |
| `surface` | `timeout`→60 s | brake, then the board's SURFACE mode; works during a running mission |
| `move_forward` / `move_back` | `duration`, `gain`→80, `settle`→0 | timed drive |
| `move_left` / `move_right` | `duration`, `gain`→80, `settle`→0 | timed strafe |
| `yaw_left` / `yaw_right` | `target`, `timeout`→30 s, `settle` | relative turn, in degrees |
| `turn` | `target`, `timeout`→30 s, `settle` | absolute heading; direction chosen for you |
| `set_depth` | `target`, `timeout`→30 s, `settle` | hold a depth (negative metres) |
| `style_roll` | `flips`→1, `timeout`→20 s | N full rolls, run by the board |
| `fire` | `fire_channel` (board channel 1–16) | actuate a payload channel |
| `motor_test` | `target`→1 (board motor output 1–8), `gain`→20, `duration`→2 s | spin one thruster; requires ARMED |
| `vision_align` | see below | hold a target at a chosen pixel offset |
| `vision_move` | see below | drive toward or through a target |

### Two conventions that catch everyone

**`gain` is a speed *cap*, not a speed.** `gain=40` means "never exceed 40 % thrust". The loop
may use less.

**Depth is negative below the surface.** `set_depth --target -0.8` is 80 cm down. This holds on
the wire too: the board reports altitude, so a depth of 0.8 m arrives as −0.8.

---

## Power, mode and safety

```bash
ros2 run arati_planner arati arm
ros2 run arati_planner arati set_mode --target_name STABILIZE
ros2 run arati_planner arati surface
ros2 run arati_planner arati disarm
```

`arm` refuses on a board whose firmware is older than the host's floor — behaviour revision 10
inverted the yaw direction, so an older board would take every turn command backwards. It also
refuses while the board's depth controller is saturated, which is what a broken depth sensor
looks like from outside.

`stop`, `surface` and `disarm` bypass the "a command is already running" gate, so they work
during a mission. `stop` brakes and `pause` holds station; both are board primitives, so both
enter AUTO.

**Warning: `surface()` is the last motion.** Every board verb — `stop` included — is a `SROT_MOVE`,
and the host refuses one while the board is in SURFACE. Firmware from srot #129 denies it
too; a board flashed before that enters AUTO and re-dives. A cleanup that ends
`surface(); stop()` is wrong either way.

`mission_reset` belongs at the top of every mission: it clears the abort flag carried over
from a previous run and re-zeroes the barometer while the vehicle is still on the surface. Which is
also why a mission must never call another mission's `run()` mid-dive — see
[`sauvc_full`](../../../src/arati_planner/arati_planner/missions/sauvc_full.py).

## Moving

```bash
ros2 run arati_planner arati move_forward --duration 5 --gain 40
ros2 run arati_planner arati turn --target 90        # absolute heading
ros2 run arati_planner arati set_depth --target -0.8
```

On the srot board each of these becomes **one** command. The board runs the motion, brakes it
at the end, and reports back — the host is not in the loop, so a busy Pi cannot stretch a
3-second move into a 4-second one.

`--target head` is a magic value on any verb taking a heading: it resolves to the live heading
at the moment the command runs.

## Vision — the two closed-loop verbs

Both are proportional control on **pixel error**, read straight from the detector. No metric
model of the world is required.

```bash
# centre the gate on yaw and sideways
ros2 run arati_planner arati vision_align --camera forward --target_class gate \
    --axes yaw,lat --err_px 40 --gain 30 --duration 20

# drive until it fills 80 % of the frame
ros2 run arati_planner arati vision_move --camera forward --target_class gate \
    --fwd_fill 80 --mode area --gain 35 --duration 20
```

Both enter `POS_HOLD` themselves when the board takes our flow, so a current does not carry the
hull while they work, and `DEPTH_HOLD` when it does not. The log says which.

### Through a gate: `arati.vision.through`

```python
if not arati.vision.through('final_gate', search='look'):
    go_on(arati, 3.0)                    # arati_planner.swim: metres when they can be measured, the clock when not
```

One move of the board's: it slides until the gate is dead ahead, swims through its middle, and ends `beyond` (1 m) past it. It curves round what the
mission said must not be touched (`keep_clear.KeepClear`). The board keeps the gate's place itself, so a picture that misses it, or a gate too near to be
seen whole, does not stop it. With no floor speed the hull stands and asks again for 10 s, then steers on the picture (`move(fwd=None)`) and says so.
Simulated only: measured-bars 171. A board below revision 29 always steers on the picture.

### Along a curve: `move_distance(turn_deg=...)`

```python
arati.move_distance(target=2.0, turn_deg=90)     # 2 m along the arc, ending 1.27 m ahead, 1.27 m right
```

`arati move_distance --target 2 --turn_deg 90` from the shell. The board moves its held point along the arc
and keeps the hull on it with the downward camera, so it ends where it was asked in a current too. A
positive turn is to the right; a negative `target` flies the arc astern. Surge only, at most 360
degrees and 45 deg/s, and a board at rev 26 or later: an older one is refused. `move_arc` is the same shape on a clock, for when there
is no floor to see: it ends where the current leaves it.

### Into a pole: `arati.vision.touch`

```python
arati.set_depth(-1.23, timeout=20)                          # the bow under the pole's top
hit = arati.vision.touch('flare_red', search='last_seen')
arati.note('flare_red', 'felt' if hit.touched else 'gone into', success=bool(hit))
```

One move of the board's: the bow is kept on the pole, goes `push` (0.4 m) past where it stands, and backs off `back` (0.8 m). True when the hull went there and
the pole is not in front of the bow any more. `touched` is the board's: it felt the hull stopped. A pole on a light foot topples without that, so False proves
nothing, and whether a ball fell is not measured.

### Above something on the floor: `arati.vision.over`

```python
if arati.vision.over('drum_blue', search='look'):
    arati.use_camera('downward')
    arati.vision.align('drum_blue', camera='downward', lat=0, fwd=0, err=30)
```

The forward camera finds it, the board stops with the bottom camera above it, half a metre off as a rule (it needs revision 30). `align` with nothing but zeros
then centres in one move of the board's, on the place that camera gives it: a drum is wider than its picture, so it is placed by the edge in sight.

### Along a line: `arati.follow`

The board swims one smooth curve through the points by itself, closed on the bottom camera: a current does not bend it, and a hull that falls behind is waited for.

```python
arati.follow('warmup')                                # drawn on Batighor's pool map and kept by that name; 'drawn' is the last stroke
arati.follow([(3, 0), (5, 2), (8, 2)])                # metres ahead and to the right of where the hull is now
arati.follow([(3, 0, -1.5), (5, 2)], speed=0.2)       # with a depth, negative below the surface
if not arati.follow('round_the_flares', bow='hold', avoid=True, seconds=90): ...
```

| | |
|---|---|
| `speed=0.3` | m/s, 0.5 at most. It slows by itself in bends, on slopes and into the end |
| `seconds=120` | after that it stops and answers False |
| `depth=None` | the whole line at one depth. Left out: the depth it is at |
| `bow='along'` | the bow follows the line. `'hold'`: as it points now, the hull slides. `'points'`: as each point says |
| `avoid=False` | swum as drawn, whatever stands there. True: round what `keep_clear` names, 0.8 m from middle to middle, and back |

A point is `(ahead, right, depth, heading, speed)`; the last three may be left out. From a shell: `arati follow warmup`, `arati follow "3,0 5,2,-1.5 8,2@0.2"`.

It answers True when the line was swum to its end. False says why in the log: the camera saw no floor for longer than the board can go on by what it learnt of the hull (15 s at most; 1 s
when it has learnt nothing yet), or the time ran out. Needs firmware 32. How near it keeps: measured-bars 182 (simulated; not in water yet). Tape a tile or the pool's depth first: the camera's metre is most of the error.

### Looking for something: `arati.search`, `arati.until_seen`

A command never searches by itself. Say so, or search first:

| | |
|---|---|
| `arati.search('gate')` | on the spot: 60 degrees to both sides, then all the way round, in 21 s |
| `how='forward'` | swims ahead. `'left'` and `'right'` slide. `'last_seen'` turns to where it was last seen, or where the pool's map has it, swims to 2 m from there and looks round |
| `seconds=30` | after that it stops and answers False |
| at the edge | what the picture cuts off has no place yet: `'look'` and `'last_seen'` turn on until all of it is in, and so does a vision command that comes after any other way |
| `arati.vision.touch('flare_red', search='look')` | the same, inside a command that did not find its thing |

```python
with arati.until_seen('gate') as gate:   # your own moves: they stop the moment it is seen
    arati.move_left(5)
    arati.yaw_right(40)
if gate: ...
```

### What it remembers: `arati.where`

```python
flare = arati.where('flare_red')
flare                    # 'left' | 'center' | 'right' | 'unknown', in the picture now
flare.known              # seen at any time in this run
flare.range_m, flare.bearing_deg, flare.sure_m, flare.ago_s, flare.pictures
flare.board_m, flare.board_deg     # where the board itself keeps it
```

It answers at once and logs one `[WHERE]` line. The place is the best there is: the map of the run; else the board's own, for a thing seen from
so far that the map is not sure of it yet (five pictures or more); else the surer of where it was glimpsed and let go of (1 m of doubt at the least) and the
pool's map, and then `.told` says that nobody has seen it.
Before a flight to a thing the manager compares its map with the board's place and sets the board right.

### The never-fail contract

Neither verb raises, and neither aborts a mission. The server always returns `success=True`;
the real outcome is a code:

| Code | Meaning |
|---|---|
| `ALIGNED` (0) | every requested axis is centred, or the fill target was reached |
| `LOST` (1) | the target went missing for longer than the grace period |
| `TIMEOUT` (2) | the budget elapsed |
| `NO_CAMERA` (3) | the camera pipeline never came up |
| `ABORTED` (4) | the goal was cancelled |
| `DRIFTED` (5) | `align` centred while moving, then re-measured out of band once stopped |
| `ESTIMATED_CROSSING` (6) | a pass-through `move` lost the gate the way crossing loses it (it surrounded the camera axis and ran off the frame), then committed |
| `COMMIT_UNVERIFIED` (7) | a pass-through `move` committed after losing the gate some other way; not a pass |

"I could not see it" is a normal outcome for a mission to branch on, not an exception to crash
into. The DSL wraps the code in a result that also carries **where the target was** when the
verb ended — signed pixels from centre, `NaN` if it was never seen — so recovery is a decision
rather than a guess.

```python
res = arati.vision.align('gate', yaw=0, lat=0, gain=30, duration=20)
if not res and res.saw_target:
    arati.move_right(1.0) if res.x_px > 0 else arati.move_left(1.0)
```

Always check `saw_target` before reading a pixel position: `NaN < threshold` is quietly False.

### Axes, and what they mean on each camera

| Axis | Forward camera | Downward camera |
|---|---|---|
| `lat` | strafe sideways | strafe sideways |
| `yaw` | turn toward it | turn toward it (rarely useful top-down) |
| `fwd` | forward standoff, as a fill fraction — one-sided, never reverses | **drive fore/aft** on the image's vertical axis — two-sided, braked, signed by `surge_sign` |

On the wire the downward fore/aft axis is still called `depth` (it is image-Y); the DSL calls
it `fwd` so a mission names the *physical* axis it means.

**Warning: Depth is never a vision axis.** The board owns it: `set_depth` first, then align. The
forward camera's image-Y axis and a downward fill-driven descent both raise `ValueError`
before anything is sent.

### Search: `fallback`

When the target is lost, the DSL runs a mission-supplied search function and then re-enters the
loop — all inside the original budget.

```python
arati.vision.align('gate', yaw=0, lat=0, search='forward', duration=60)
```

`fallback=` takes a function of your own instead: it is given `arati` and makes one move. The first
sighting cancels the move under way, so a step can be long.

With **no** fallback the verb rides out the blackout instead: it drives neutral and keeps
waiting, which is usually right in turbid water.

### Firing at the end of a hold

`vision_align` can hold station and fire the payload mid-hold, so the shot happens while the
loop is still correcting rather than after it has drifted:

```python
arati.vision.align('hole', camera='forward', lat=0,
                    hold=6.0, fire=TORPEDO_1_CHANNEL, fire_t=3.0, brake=False)
```

The shot is gated on a **fresh** detection — a new live box, not a predicted or frozen one —
and on the vehicle being aligned. The board's answer (fired, refused, denied, no-ack) comes
back in the result.

## Payload

`fire` takes a **board channel number**, 1–16, exactly as the board's own configuration names
it (`SERVOn_ROLE`). There is no host-side map to get out of step. A channel configured as a
switch fires; a servo or unroled channel is refused, and so is `0` — what every payload
constant in `competition_config.py` is until the payload is wired.

```bash
ros2 run arati_manager connect      # lists which channels are fireable
ros2 run arati_planner arati fire --fire_channel 9
```

## Measuring a move without a DVL

```python
arati.calc_distance(phase='start')
arati.move_forward(3.0, gain=40)
travelled = arati.calc_distance(phase='stop').final_value
```

The downward camera accumulates distance over the floor while the move runs. Bench-measured
worst error **1.09 cm over 30 cm**. It works with the detectors paused, because it needs the
floor's texture rather than any detection.

---

## Where to look next

- [`client-and-dsl-api.md`](client-and-dsl-api.md) — the mission language around these verbs
- [`vision-results.md`](vision-results.md) — reading a vision result, and recovery patterns
- [`precision-alignment.md`](precision-alignment.md) — holding the hull still enough to fire
- [`packages/arati_control`](../packages/arati_control/README.md) — where each verb is implemented
- [Capability Map](../capability-map.md) — what is verified, and what is not
