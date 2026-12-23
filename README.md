<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/imgs/arati-banner.png">
  <source media="(prefers-color-scheme: light)" srcset="docs/imgs/arati-banner-light.png">
  <img alt="Arati, আরতি — an autonomy stack for autonomous underwater vehicles, set as the title of a nautical chart: depth contours and soundings, a dive track through the course from the gate to the octagon, and the hull at the end of it with its sonar open. Three measured numbers: a 500 Hz control loop, 99.0 detections a second on the chip, a 46.7 degree field of view in water, computed from the air calibration by Snell's law." src="docs/imgs/arati-banner-light.png">
</picture>

# Arati

**An autonomy stack for autonomous underwater vehicles — a control board we wrote the firmware
for, a neural accelerator that does nothing but see, and a rule that no number appears anywhere
in this repository without the measurement that produced it.**

<img src="docs/assets/compasless/compasless-icon-64.png" width="20" height="20" alt="The Compasless mark" align="left">&nbsp;A [Compasless](https://github.com/Compasless) project: the robotics company Fahim and Rakibul run, across aerial, marine and ground. *Find the problem. Solve it, anyhow.*

[![tests](https://img.shields.io/badge/tests-7%20805%20passing-brightgreen)](#the-tests-are-the-argument) [![control loop](https://img.shields.io/badge/control%20loop-500%20Hz-ff0000)](#1-a-control-loop-is-a-machine-that-asks-one-question) [![vision](https://img.shields.io/badge/vision-Hailo--8%20%C2%B7%2099.0%20Hz-004eff)](#4-a-neural-network-on-a-chip-that-only-does-that) [![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%C2%B7%20Humble-blue)](#run-it) [![water](https://img.shields.io/badge/water-RoboSub%202025%20%C2%B7%202026%20%7C%20this%20platform%3A%20SAUVC%20video%20untethered%202026--12--18-brightgreen)](docs/evidence/lineage.md) [![licence](https://img.shields.io/badge/licence-MIT-lightgrey)](LICENSE)

**Lineage.** The stack this repository began as competed at **RoboSub 2026** (8th of 58,
6 234 points) on the programme's Pixhawk vehicle, a year after the author's vision stack did
at **RoboSub 2025** (8th of 58, 4 083 points). The current platform, this stack on the SROT
board and Kutum in the Arati hull, was **first in water on 2026-12-14**, driven by hand, and
**ran its own missions untethered on 2026-12-15**, and on **2026-12-18 flew its SAUVC
qualification video untethered and submitted it**. That earlier stack is kept
whole at the tag `last-with-pixhawk-and-sim`. Each event, what ran and the evidence for it:
[the water lineage](docs/evidence/lineage.md).

**[The Shift](https://compasless.github.io/arati_ws/the-shift.html)** · **[Capability map](https://compasless.github.io/arati_ws/capability-map.html)** · **[The site](https://compasless.github.io/arati_ws/)** · [Run it](#run-it) · [Fundamentals](#the-fundamentals) · [Docs](#every-document-in-this-repository) · [Story](#three-acts)

## SAUVC 2027: submitted

<a href="https://compasless.github.io/arati_ws/#sauvc-video"><img src="docs/assets/video/sauvc-2027-prequal-preview.webp" alt="Arati in the SAUVC 2027 pre-qualification video: launched from the surface, turning 180 degrees clockwise underwater, and a diver turning the kill switch, with the mission, the control chain and the rules overlaid" width="100%"></a>

https://github.com/user-attachments/assets/cd1d2329-2eae-4112-be38-b2c8f800422b

**[Watch the whole video](https://compasless.github.io/arati_ws/#sauvc-video)** (44 s, plays in the
browser, with chapter marks) · [the file exactly as submitted](https://github.com/Compasless/arati_ws/releases/tag/sauvc-2027-prequal)
(1080p60; the web edition differs only in its captions, which carry the name Arati) · **[what the water taught us](https://compasless.github.io/arati_ws/sauvc-2027.html)** ·
**[the challenge, how we prepare and the goals](https://compasless.github.io/arati_ws/sauvc.html)**

**Team Compasless has submitted Arati's pre-qualification video to the Singapore AUV Challenge
2027. It is official; we are waiting for the judges.** Forty-four seconds and nobody at the
controls. A mission file on the Pi sends the commands and our own board flies them at 500 Hz:
dive, a straight leg, a 180 degree clockwise turn, the leg back, a second turn, a held depth.
Then a diver turns the kill switch underwater.

| the rulebook asks | the video shows |
|---|---|
| 40 to 45 s | 44.07 s, one run, two views (poolside and a swimmer underwater) |
| at least 20 s untethered: dive, straight, 180 degrees clockwise, back | 31.9 s untethered; each 180 is two board turns of 90 degrees, clockwise |
| a person operates the kill switch underwater, thrusters stop at once | a diver at 0:35; thruster power cut at once, the board disarmed 0.5 s later |

**The night behind it, 2026-12-18.** Five untethered runs of the route, five completed. Every
dive arrived within 1.5 cm, a 0.3 m hold read 1.1 cm sd with roll and pitch within about a
degree, and each 90 turned 88.4 to 90.0 degrees. Three more untethered missions flew the rest
of the board's moves: sway, back, absolute turns to 90.3 and 270.0 degrees, the arc and the
`drive` leg. **The control path, from mission command to thruster, has run
untethered in water.**

**What the pool taught us that the bench could not.** Seven faults, each fixed in the pool
or the same night, and each fix is merged:

| what the water did | why | the fix |
|---|---|---|
| a healthy vehicle refused to push | the ESP-NOW kill link is 2.4 GHz, and water absorbs it (ask a microwave); it died 15 cm down | live ESC telemetry witnesses thruster power (srot #214) |
| no dive ever "arrived" | stillness was judged on a differentiated barometer, which is never still | the fused vertical rate (srot #217) |
| roll and pitch shook in bursts | the depth loop buzzed at 1.7 Hz through four off-centre thrusters: a torque | `DEPTH_VEL_P` 2.0 to 1.0, slew 0.3: the buzz band 59 % to 6 % |
| thrusters flicked through zero | small opposite demands, 3 to 4 reversals a second | a reversal gate (srot #216): none |
| every leg leaned 2 to 4 degrees | the stern pusher's torque rolls the hull | roll integrator 0.015 to 0.05: 0.7 to 1.5 degrees |
| the hold kicked the depth | each re-sent pause re-entered `AUTO` | the hold sends nothing; the board holds |
| it disarmed underwater | the hull is heavier than water and never reached the old 20 cm float line | `SURFACED_M` 0.06, measured |

And the honest limits: the barometer drifted 16 cm by evening, so the real video depth was
nearer 0.35 m than 0.2 m. Each leg held its heading within 0.8 degrees but drifted sideways,
because nothing measures sideways drift until the downward camera does. Not yet in water:
vision, the position filter, moves by distance and the style roll.

**What it means.** Every layer that flew is ours. The firmware and the board (Hengla on SROT),
the companion and its build (Kutum), the autonomy stack (Arati), the ground station (Bondor),
the operator centre (Batighor) and the power and kill board. When the water showed a fault, we
fixed it at the layer where it lived: firmware for the kill witness and the reversal gate, the
depth loop's gains for the buzz, the mission runner for the hold. Nobody had to wait on a
vendor. Arati's software began as Duburi at BRAC University and placed 8th of 58 at RoboSub
2025 and 2026 on a bought flight controller (kept at the tag `last-with-pixhawk-and-sim`).
This is the first time the whole chain, from the board's firmware up, is our own and has swum.
[The night in order](.claude/context/platform/srot-integration.md) (*Third water*) ·
[the measurements](.claude/context/measured-bars.md) (sections 124 and 129)

### Why Arati · আরতি

In Satyajit Ray's [*Mahanagar*](https://satyajitray.org/mahanagar-the-big-city-2/), Arati carries a
resignation letter to work twice. The first time, someone else wants her to leave. The second time,
her colleague Edith has been wronged and her employer refuses to apologise. The words on the page
are the same. This time the decision is hers.

Rakibul and I knew what it meant to leave on principle. What we didn't know was whether we would get
to do the work we loved again. Four seconds into our submission film, a hand lets go of a little red
vehicle. I wish I could have sent those seconds back to us. We had to build the very thing that would
have given us the courage to begin.

> **যেটা দেখলে ভরসা হতো, সেটাই তো আমাদের বানাতে হতো।**

For Ma, who made it possible for me to begin again. And for the next two people who pull their chairs
together to build something.

<sub>The whole letter: [Why Arati](docs/why-arati.md). আরতি is also, in one attested Bangla sense,
hope ([dictionary](https://accessibledictionary.gov.bd/bengali-to-bengali/?alp=%E0%A6%86&page=36));
the film's story is from the [Criterion essay](https://www.criterion.com/current/posts/2871-the-big-city-a-woman-s-place).</sub>

---

## What is true today

Read this before anything else on the page. This project sorts every claim into one of the states
below and never blurs them, because the failure that ends competition runs is a vehicle that reports
success while doing nothing.

| state | what it means | how much of this repo |
|---|---|---|
| **RIG** | rig tested: the vehicle's own electronics (SROT board, Kutum, cameras) fixed together and moved by hand against a truth | the newest claims, [on the capability map](docs/capability-map.md) |
| **BENCH** | verified on hardware, on recorded footage, or against the live board | most of it |
| **BUILT** | implemented, covered by tests, never flown | a lot of it |
| **BLOCKED** | waiting on water, a firmware merge, or hardware | seven things, [listed](#what-stands-in-the-way) |
| **WATER** | verified with the current platform in water | **five rows**: holding level and heading, the seven-thruster mixing and the motor speed readings from driving it by hand on 2026-12-14, and the board's moves and its depth hold from Arati's own untethered missions on 2026-12-15. The earlier vehicles' runs are in the [water lineage](docs/evidence/lineage.md) |

> **The current platform has been in water three times: by hand on ropes on 2026-12-14, running its
> own missions, untethered, on 2026-12-15, and flying its SAUVC video and every board move,
> untethered, on 2026-12-18.** The board held depth and heading; Kutum ran the mission
> and recorded. Its predecessors were in water too, on another vehicle and another autopilot, and none of
> that validation carries over to code that has changed since
> ([lineage](docs/evidence/lineage.md)). Every other number in this README was measured on a bench,
> on real recorded footage, or on the live board over a cable. The board's depth loop
> held 0.2 m in the automatic mode every move uses, under every mission step. If you are here to
> judge whether it drives itself underwater: it does, on depth, heading and a clock. Whether it
> finds a gate with its cameras nobody knows yet, and this page will not pretend otherwise.

That is also why there is a [ledger of retractions](#the-ledger): 198 measurement entries, of
which 21 say in their own title that they took an earlier result back, and 10 more measured an idea
and concluded it should stay switched off.

---

## Who are you?

Five different people read a repository like this one, and they want five different doors.
Take yours.

| If you are… | Start here | Then |
|---|---|---|
| **judging this project** (a professor, a competition judge, a reviewer) | [What is true today](#what-is-true-today) · [Capability map](https://compasless.github.io/arati_ws/capability-map.html) — every capability with its evidence and an honest state | [The ledger](#the-ledger), including everything we got wrong |
| **taking the vehicle to the pool** | [Pool day: first command to last](#pool-day-first-command-to-last) | [When it says no](#when-it-says-no) |
| **thinking of contributing** | [Run it](#run-it) · [The eight packages](#the-eight-packages) | [Adding a verb](#adding-a-verb-is-two-edits) — it is two edits, and `.claude/context/` has a page per package |
| **an embedded / firmware engineer** | [What crosses the cable](#what-crosses-the-cable-44-bytes) · [The four repositories](#four-repositories-one-wire) | [`fc/srot_protocol.py`](src/arati_control/arati_control/fc/srot_protocol.py) — our single copy of the wire contract, and the [asks we have sent upstream](.claude/context/upstream/README.md) |
| **learning robotics** (you have never built one of these) | [The fundamentals](#the-fundamentals) — control loops, PID, state estimation, optical flow, detection, underwater optics, from first principles | the **[interactive explainers](https://compasless.github.io/arati_ws/machine.html#pid)** on the site, where you can turn the gains yourself and watch it fail |
| **here for the story** | [Three acts](#three-acts) | [Why keep going](#why-keep-going) |

---

## Run it

Most of it runs without the vehicle. The vision pipeline replays real footage or a recorded
bag, the missions run against the real DSL in the test suite, and only the verbs need the board.

```bash
# 1. build (mirrors ~/models and ~/missions in, then builds all eight packages)
./build_arati.sh && source install/setup.bash

# 2. no hardware: the full vision pipeline on recorded footage
ros2 launch arati_vision video.launch.py fwd_video:=/path/to/gate.mp4

# 3. the vehicle: the board on USB-C, then ask it something
ros2 launch arati_manager bringup.launch.py vision:=true
ros2 run arati_planner arati arm
ros2 run arati_planner arati move_forward --duration 3 --gain 40
ros2 run arati_planner arati --help          # all 30 verbs, generated from one table
```

With the board attached, these two answer the only two questions that matter before you put
propellers on anything:

```bash
ros2 run arati_manager connect --watch        # everything the board is saying, no ROS graph needed
ros2 run arati_manager bringup_check   # grades every subsystem, exits non-zero on a fault
```

The first **reports**. The second **grades and gates** — it is the one that refuses.

<details>
<summary><b>The whole thing, from a cold clone</b> (click)</summary>

```bash
git clone https://github.com/Compasless/arati_ws && cd arati_ws
./build_arati.sh                      # colcon build, eight packages
source install/setup.bash

# the tests (8 suites, 7 815 of them, ~5 minutes)
python3 -m pytest -q                   # all six; a full run rewrites docs/stats.json
```
</details>

---

## Pool day: first command to last

The whole day in order, with the board and the thrusters only: no camera is needed for any of
it. Each step starts when the one before it passed. Steps 1 to 3 are done from the pilot PC in
**Bondor**; from step 4 on everything is typed on **Kutum**, the vehicle's computer.

**State: RUNS TODAY, in water.** Arm, dive, forward, the turns and the held depth ran in
missions on 2026-12-15, four of them untethered (measured-bars §124). Back, strafe and `drive`
ran tethered for 1.5 s each (how far they moved was not measured). Stop, style, arc and the
surface command under power have not. **Keep a person on the kill switch.**

| step | where | what you get |
|---|---|---|
| [0. Before you leave](#0-before-you-leave) | dev PC | the code on the vehicle, batteries, a backup |
| [1. Power up and connect](#1-power-up-and-connect) | deck | the vehicle answers on the cable |
| [2. Check it dry, in Bondor](#2-check-it-dry-in-bondor) | pilot PC | sensors, kill switch, packs |
| [3. Check it wet, in Bondor, tether on](#3-check-it-wet-in-bondor-tether-on) | pilot PC | each motor pushes the right way, depth holds |
| [4. Start Arati](#4-start-arati) | Kutum | the manager running in tmux, and recording |
| [5. One command at a time](#5-one-command-at-a-time-tether-on) | Kutum | each verb seen working in water |
| [6. Write and check your mission](#6-write-and-check-your-mission) | Kutum | a file you edited, checked dry |
| [7. Run it with the tether on](#7-run-it-with-the-tether-on) | Kutum | the full route, recoverable |
| [8. Run it untethered](#8-run-it-untethered-with-the-countdown) | Kutum | the run for the video |
| [9. Stop, save, power off](#9-stop-save-power-off) | Kutum | the logs on your PC |

> [!IMPORTANT]
> **Two people, always:** one on the keyboard, one with a hand on the kill switch who watches
> the vehicle and not the screen. Software can be wrong. A hand on a magnet cannot.

<details open>
<summary><b>The deck card: everything a pool day types, on one screen</b></summary>

| | keys or command | what it does |
|---|---|---|
| **tmux** | <kbd>`</kbd> <kbd>1</kbd> .. <kbd>4</kbd> (or <kbd>Alt</kbd>+<kbd>1</kbd> .. <kbd>4</kbd>) | helm (dashboard and shell), raw manager output, the bag, a spare shell |
| | <kbd>`</kbd> <kbd>L</kbd> · <kbd>`</kbd> <kbd>X</kbd> · <kbd>`</kbd> <kbd>[</kbd> | the manager's log · the last blackbox · copy mode (<kbd>v</kbd>, <kbd>y</kbd>, or drag): it lands on your own clipboard, over ssh or in Batighor |
| | <kbd>`</kbd> <kbd>d</kbd> | leave it running; `arati-up` brings you back |
| | <kbd>`</kbd> <kbd>&#124;</kbd> · <kbd>`</kbd> <kbd>-</kbd> · <kbd>`</kbd> <kbd>z</kbd> | split beside, split below, zoom a pane |
| | <kbd>`</kbd> <kbd>C</kbd> · <kbd>`</kbd> <kbd>B</kbd> · <kbd>`</kbd> <kbd>M</kbd> · <kbd>`</kbd> <kbd>h</kbd> | popups over the helm: can it arm, the board raw, the missions, the key card. The bar shows ● REC while the bag records |
| | <kbd>`</kbd> <kbd>`</kbd> | a literal backtick |
| **stack** | `arati-up` · `arati-down` · `arati-restart` | start (or reopen) and record · stop · both, into a new run folder |
| | `arati-check` | can it arm: every subsystem graded, trial settings named |
| | `arati-board` | everything the board says, live |
| | `arati-runs` · `arati-log` · `arati-bb` · `arati-help` | every run and its size · follow the manager's log · blackbox runs · all of these on one card |
| **verbs** | `arati arm` · `arati disarm` | |
| | `arati set_depth --target -0.4` | 0.4 m down (depth is altitude: negative is under) |
| | `arati move_forward --duration 3 --gain 40` | 3 s at 40 %, heading and depth held by the board |
| | `arati yaw_right --target 90` | a quarter turn, braked on the board |
| | `arati stop` · `arati surface` | stay at depth · come up, and nothing after it |
| **missions** | `mission --list` · `mission --new my_route --from pool_route` | what exists · your own copy |
| | `mission my_route --dry-run` | every command it would send, nothing sent |
| | `mission my_route --countdown 0` | run it now (leave the flag off for the untethered countdown) |
| | `mission my_route --blackbox` · `echo my_route >> ~/arati/deck/blackbox` | this run, or every run of it, recorded alone with a verdict |
| | `tools/pool/blackbox.py` · `tools/pool/blackbox.py show latest` | every blackbox run · one run's verdict and timeline |
| **in a browser** | `http://kutum.local:8000/` | Batighor; its **Terminal** tab is this same tmux session, its **Recording** tab records and sets blackboxes |

</details>

### 0. Before you leave

On the dev PC, with Kutum on the network:

```bash
kutum/deploy.sh fh1m@kutum.local              # send the code, build it there, run the checks
kutum/backup.sh fh1m@kutum.local              # copy off what only the vehicle has
```

`deploy.sh` ends with the vehicle's own check and exits non-zero if it fails. Then tell the vehicle
about the pool, once per pool. It is one file on Kutum:

```bash
nano ~/arati/deck/courses/pool.yaml
```

```yaml
pool:
  depth_m: 1.5               # the real floor, metres below the surface
  shield_max_depth_m: 1.0    # the manager surfaces the vehicle if it stays deeper than this
```

No dive mission starts until `shield_max_depth_m` is set. Keep it well above the floor and deeper
than any depth your mission asks for, by 0.12 m or more: a dive overshoots by that much. The SAUVC
gate is passed at 1.0 m, so its missions need 1.12 m here and do not start with less.

### 1. Power up and connect

1. Kill switch **OFF**. Connect the batteries. Plug the Ethernet tether into the pilot PC.
2. Wait about 20 seconds. Kutum starts by itself, and so does the program that shares the board
   (`srot-router`). Nobody has to log in.
3. From the pilot PC:

```bash
ping 10.42.0.2
ssh fh1m@kutum.local          # or fh1m@10.42.0.2
```

| who connects | to | note |
|---|---|---|
| **Bondor** | **TCP**, host `10.42.0.2`, port `5760` | its default. Any number of programs can use this at once |
| your terminal | `ssh fh1m@kutum.local` | commands and missions |
| Arati's manager | the board, through `srot-router` | automatic |

Both can be connected together, but **only one of them commands at a time**.

### 2. Check it dry, in Bondor

Open Bondor, **Connect**, transport **TCP**. Wait for **Link OK** and **DISARMED**.

- **Setup > Health:** ICM and BNO healthy, all seven motor outputs present.
- **Dive:** tilt the vehicle by hand; the attitude follows the same way.
- **Kill switch:** turn it. It must read **CUT**, then **CLEAR**. `UNKNOWN` means the power board's
  radio link is down, and the board will refuse to arm.
- **Leak** reads dry. **PM2 (propulsion)** shows the thruster pack. The electronics pack reads near
  zero when the Pi is powered from outside; that is expected.
- **Setup > Sensors > Zero depth** with the vehicle at the surface. **Depth** then reads about zero.

A missing value shows `--`. Treat that as a fault to fix, never as zero.

### 3. Check it wet, in Bondor, tether on

Vehicle in the water and held, people and tether clear of the propellers.

- **Setup > Motors**, mode **Manual**, lowest level: **Arm**, then **M1** to **M7** one at a time.
  **Warning:** the board stays ARMED between tests and after the last one. Letting go stops that
  motor, nothing more. Click **Disarm** before anyone touches the vehicle. Use Manual and not
  Stabilize, where the other motors turn by themselves to level it.

| motor | where | a positive test must push the hull | the water jet goes |
|---|---|---|---|
| M1 | bow, vertical | up, the bow rises | down |
| M2 | bow, sideways | right, the bow turns right | left |
| M3 | stern, sideways | right, the stern goes right | left |
| M4 | stern, vertical | up, the stern rises | down |
| M5 | stern, along the hull | forward | backward |
| M6 | starboard | up, the starboard side rises | down |
| M7 | port | up, the port side rises | down |

  Right and left are as seen facing the bow. This is what the firmware's `FRAME_CLASS` 4 expects,
  from its source; the [full sheet](https://github.com/Compasless/srot-ground-station/blob/main/bondor/MOTOR_DIRECTIONS.md)
  adds which motors work for each movement.

  Driven this way in water on 2026-12-14 (`MOT_n_DIRECTION` `-1,1,1,-1,1,1,1,1`,
  `FRAME_REVERSE` 0). One pushing the wrong way: **Disarm**, **Setup > Motors > Thruster
  direction**, change that motor only, wait for **verified**, test again. Leave `FRAME_REVERSE`
  and Motor Detect alone. Stop here until all seven are right.
- **Dive:** mode **Stabilize**, then **Arm**. It should hold itself level. Then **Depth Hold** at
  about 0.3 m: it should settle and not bounce.
- **Disarm. Disconnect. Close Bondor.** It also sends commands, so it stays closed during a mission.

### 4. Start Arati

```bash
ssh fh1m@kutum.local
arati-up                     # start everything, in tmux, and open it
```

```bash
arati-check                  # can it arm? Fix every FAIL first (` C shows it in a popup)
```

| you see | what it is |
|---|---|
| window 1, top | `arati-dash`: armed, mode, depth, heading, the board's lines, **HULL AND POWER**, every node's log with repeats counted |
| window 1, bottom | your shell; it says `ready` when the board answers |
| `` ` 2 `` · `` ` 3 `` · `` ` 4 `` | the manager's raw output · the bag · a spare shell |
| **● REC** on the bar | the session bag is recording, into `~/arati/runs/<time>/` |
| `http://kutum.local:8000/` | Batighor (start with `arati-up batighor:=true`): its **Terminal** tab is this same session, typing there is typing here |

**Pulling the cable does not stop it.** `ssh` in again and `arati-up` reopens the same session;
`` ` d `` leaves it running.

**Batighor, from your laptop.** Kutum serves it; the Lichtblick desktop app shows it.

```bash
ssh fh1m@kutum.local arati-up batighor:=true   # on Kutum: the stack with Batighor (arati-down first if it runs without)
python3 tools/pool/batighor_desktop.py kutum.local              # the app: two screens where it finds two
python3 tools/pool/batighor_desktop.py kutum.local --one-screen # one window, the console
python3 tools/pool/batighor_desktop.py kutum.local --god        # god mode: cameras and keys above, Vitals and Hull below
```

| tab | for |
|---|---|
| **Helm** | take the helm (your name, **Request**), send a verb, pick a mission and **Start** |
| **Terminal** | the same tmux session as `ssh`: every command in this README, typed in the app (Ctrl+Shift+C/V copies) |
| **Health** | the board's grades, **Hull** (pressure inside, change since sealed, leak, kill, packs) and Kutum |
| **Recording** | what the session bag holds; tick a mission for the blackbox |
| **Mission** | watch a run: which step, how long, what refused |

God mode needs the Zenbook Duo's two screens and no Lichtblick already open; it refuses rather
than half do it. Nothing in the app is needed to fly: `arati-up` and the commands below are.

### 5. One command at a time, tether on

Each command prints its result. Look at the vehicle, not only at `OK`.

```bash
arati mission_reset                        # clear old stops, zero the depth at the surface
arati arm
arati set_depth --target -0.4              # go to 0.4 m. Negative is DOWN
arati pause --duration 5                   # hold still for 5 s
arati move_forward --duration 3 --gain 40  # 3 s at 40 % thrust
arati yaw_right --target 90                # turn 90 degrees clockwise
arati yaw_left --target 90
arati move_back --duration 3 --gain 40
arati move_left --duration 2 --gain 40
arati move_right --duration 2 --gain 40
arati surface                              # always the last movement
arati disarm
```

**To stop, from any terminal, even while something is running:**

| you want | type |
|---|---|
| stop moving, stay at depth | `arati stop` |
| come up | `arati surface` |
| motors off now | `arati disarm` |
| anything looks wrong | the **kill switch**: it cuts the thrusters' power and needs no computer |

Do not send `stop` after `surface`; any movement command would take it down again.
Every command and its options: `arati --help`, or the
[generated list](.claude/context/reference/commands.md).

The packaged missions do the same in order. Run these two before any route:

```bash
mission wet_depth --countdown 0             # 0.3 m then 0.5 m, 20 s at each
mission wet_verbs --countdown 0             # every movement once, at 0.5 m
```

### 6. Write and check your mission

`pool_route` is the route for the video:

> down to 0.4 m, hold 3 s, forward 3 s, turn right 90 degrees twice, forward 3 s along the same
> line, hold 5 s (the moment to show the kill switch), surface, disarm.

Make your own copy and edit it. There is nothing to build:

```bash
mission --list                              # every mission there is
mission --new my_route --from pool_route    # copies it to ~/arati/deck/missions/my_route.py
nano ~/arati/deck/missions/my_route.py     # Ctrl-O saves, Ctrl-X leaves
mission my_route --dry-run                  # print each command. Nothing is sent
```

The numbers to change are at the top of the file:

```python
TETHER_S     = 15       # countdown before arming
MAX_DEPTH_M  = 1.5      # refuse if the pool's depth floor is set deeper than this
DEPTH_M      = -0.4     # metres, negative is down
HOLD_START_S = 3.0
OUT_S        = 3.0      # forward, seconds
GAIN         = 40.0     # thrust, percent
HOLD_END_S   = 5.0      # the kill-switch window
```

<details>
<summary>Below them, the route itself: one command per line, the names of step 5</summary>

```python
def run(arati, log=None):
    arati.mission_reset()
    try:
        arati.countdown(TETHER_S)          # the untethered timer: BEFORE arm()
        arati.arm()
        arati.set_depth(DEPTH_M)
        arati.pause(HOLD_START_S)
        arati.move_forward(OUT_S, gain=GAIN)
        arati.yaw_right(90)
        arati.yaw_right(90)
        arati.move_forward(OUT_S, gain=GAIN)
        arati.pause(HOLD_END_S)
    finally:                                # runs even if a step above failed
        try:
            arati.surface()
        finally:
            arati.disarm()
```

</details>

Keep the `finally` block: it is what brings the vehicle up when a step fails. `--dry-run` fails on a
misspelt command, a move before `arm`, a move after `surface`, a positive depth, a depth past
`MAX_DEPTH_M`, and a mission that does not surface or disarm.

### 7. Run it with the tether on

```bash
mission my_route --countdown 0              # 0 = no countdown, the tether stays on
```

Ctrl-C ends it early: it surfaces, then disarms; a second Ctrl-C disarms at once.

**Or from Batighor:** the **Helm** tab, type your name, **Request**, pick the mission, **Start**
(**Abort** ends it the same way). The **Mission** tab then shows its text, intent and verbs.

### 8. Run it untethered, with the countdown

```bash
mission my_route                            # the countdown in the file, TETHER_S
mission my_route --countdown 30             # or your own, in seconds
mission my_route --blackbox                 # and keep this run alone, with a verdict
```

A blackbox run (the flag, or a tick in the Recording tab) leaves
`<run>/blackbox/my_route-<time>/`: its own bag of every topic and a `verdict.json` saying
how it ended and why. Tick it for every untethered run: nobody can watch one live.

1. Type it in your shell under the dashboard (`arati-up`, window 1), with the vehicle at the surface.
2. The countdown starts. **Unplug the tether at the vehicle** and close its connector.
3. At zero it arms and goes, alone. Nobody can send it a command now. The kill switch is the only stop.
4. During the last hold, turn the **kill switch**. The thrusters stop, the manager sees it, ends the
   mission and disarms. With no thrust the vehicle will not climb by itself unless it floats, so the
   diver brings it up.
5. Plug the tether back in, `ssh` in, `arati-up`: the session is still there with the result.

The countdown refuses to start if anything it depends on would stop with the cable. If it says so,
you are outside `arati-up`.

**If nobody touches it:** a step that fails ends in surface and disarm. If Kutum itself stops, the
board comes up on its own after 5 seconds of silence.

### 9. Stop, save, power off

```bash
arati-down                                 # stops the manager (it disarms first) and closes the log
sudo poweroff                               # then wait 10 s before pulling the batteries
```

Before `arati-down`, read what happened: `arati-bb show latest` prints the last blackbox's
verdict and timeline, and `arati-runs` lists every run folder with its size. Back on the dev
PC, `kutum/backup.sh fh1m@kutum.local --runs` copies the recordings.

### The files you may edit

All on Kutum, in `~/arati/deck/`. A deploy never touches them.

| file | what is in it | check it with |
|---|---|---|
| `courses/pool.yaml` | the pool: floor depth and the depth limit | `arati-check` |
| `missions/<name>.py` | your missions | `mission <name> --dry-run` |
| `no-hailo` | an empty file: the AI HAT was taken out on purpose. `touch` it, and `rm` it when the HAT is back | `kutum/doctor.sh` |
| `bringup.yaml` | the vehicle: switches and tuning. Nothing to change for this day | `arati-check` |

Motor directions, depth gains and everything else on the board are set in Bondor, then saved there.

### When it says no

| you see | it means | do |
|---|---|---|
| `arm` refused, kill switch `UNKNOWN` | the power board's radio link is down | power the power board, check again |
| `arm` refused, an ESC is missing | that thruster's ESC is silent | check the propulsion pack and its wire |
| it arms, but every move is refused | the depth sensor is not healthy | `arati-board`: depth must be a number, not `--` |
| `did not report an active ... shield_max_depth_m` | no `shield_max_depth_m` for this pool | step 0 |
| `shield_max_depth_m ... is deeper than this mission allows` | the pool's limit is past the mission's `MAX_DEPTH_M` | change the one that is wrong |
| `countdown refused` | you are outside tmux | `arati-up`, and run it in the shell under the dashboard |
| `the kill switch was engaged while armed ...` | the manager is still making it safe | switch back to CLEAR, `arati disarm`, then `arati mission_reset` |
| `the board was ARMED when this manager started` | a move from before may still be running | `arati disarm` |
| `no /dev/srot` | the board is off or its USB cable is out | plug it in; the link starts by itself |
| commands hang and find nothing | they started while the cable was out | `arati-restart` |

---

## Configure it: one file

Everything you can set on the vehicle lives in **one file**, `~/arati/deck/bringup.yaml`. On a pool
deck at the competition there is no time to remember which of three places a setting lives in,
so there is only one place.

```yaml
# ~/arati/deck/bringup.yaml
vision: true                 # top level: launch arguments, the capability switches
pool_depth_m: 1.6
nodes:                       # under nodes: every other parameter, by node name
  arati_manager:
    vision.kp_yaw: 80.0
  arati_tracker_forward:
    track_buffer: 120
launch:                      # under launch: the other launch files, by file name
  video:
    fwd_video: /footage/gate.mp4
```

Then a plain `ros2 launch arati_manager bringup.launch.py` uses it. Typing `name:=value` on the
command line still wins, for one run.

The file refuses the two mistakes ROS lets through without a word. A **misspelt key** stops the
launch and names the closest real one: ROS itself would ignore `kp_yaww` and run on the default.
A **parameter a launch argument already sets** stops it too, because the argument would
silently win over your value.

| you want to change… | put it… | it lasts… |
|---|---|---|
| a capability (`vision`, `localization`, `flow`…) | top level of `bringup.yaml` | every launch |
| any node parameter | `nodes:` in `bringup.yaml` | every launch |
| an argument of `vision_dual`, `video` or another launch file typed on its own | `launch: <file>:` in `bringup.yaml` | every launch of that file |
| a vision gain, for one test | `ros2 param set /arati_manager vision.kp_yaw 80.0` | until restart |
| a value for one call in a mission | the verb's own argument | that call |

Every capability is a switch with its own default, so you can bring the vehicle up bare and add
one switch at a time. Most are off by default; `localization` is on and `retrodict` is off. Each
default is in the generated list below. The template, with every key and its default, is
[`config/bringup.example.yaml`](src/arati_manager/config/bringup.example.yaml). It is generated
from the code, as is the [full list of switches, nodes and parameters](.claude/context/reference/commands.md).
Combinations worth knowing: [`launch-combinations.md`](.claude/context/platform/launch-combinations.md).

---

## Before anything spins

`bringup_check` is the program that is allowed to say no. It grades each subsystem and
exits non-zero on a fault, and it exists because every one of these gates has, at least once,
been the reason a run did not happen.

```mermaid
flowchart TB
    START(["bringup_check"]) --> LINK{"board answering<br/>on the cable?"}
    LINK -->|no| F1["FAIL — check the USB-C cable<br/>and that the board is powered"]
    LINK -->|yes| REV{"firmware behaviour<br/>revision ≥ the floor?"}
    REV -->|no| F2["REFUSE — rev 10 inverted yaw.<br/>An older board turns every corner backwards"]
    REV -->|yes| BARO{"barometer<br/>healthy?"}
    BARO -->|no| F3["FAIL — an unhealthy baro denies<br/>DEPTH_HOLD, AUTO and PATTERN,<br/>so every move verb is denied"]
    BARO -->|yes| KILL{"kill switch<br/>readable and live?"}
    KILL -->|no| F4["FAIL — KILL = 0 once meant two things.<br/>See measured-bars §26"]
    KILL -->|yes| BATT{"both packs<br/>above their floor?"}
    BATT -->|no| F5["FAIL — and they are separate packs:<br/>electronics ~1.35 V, thrusters ~14.7 V"]
    BATT -->|yes| OK(["ready to arm — propellers clear,<br/>human on the kill switch"])
```

**Caution: `VFR_HUD` is not gated on barometer health**, and it is where depth is read. Never infer
sensor health from the presence of a depth value — that is exactly how a broken sensor looks
healthy.

---

## How the whole thing fits together

> *"A complex system that works is invariably found to have evolved from a simple system that
> worked."* — John Gall, [*Systemantics*](https://en.wikiquote.org/wiki/John_Gall), 1975

Two computers, one cable, and a split that decides everything else: **reflexes on the board,
thinking on the Pi.** The split is a matter of clocks. A hull that tilts has to be caught within
milliseconds; a gate can take a tenth of a second to recognise. So the fast loops live where the
sensors are, and the slow ones where the compute is:

<p align="center"><img src="docs/imgs/layers-clock.svg" alt="Half a second of Arati, slowed tenfold: six rows of ticks appear as a cursor sweeps left to right. The board's attitude, depth and mixer loop ticks 250 times, its MAVLink link to the Pi 50 times, the forward camera 30, the Hailo-8 detector 27, localisation odometry 5, and the state message to the operator once." width="100%"></p>

<sub>Drawn by [`tools/site/fig_layers.py`](tools/site/fig_layers.py); each rate has its source in the script.</sub>

```mermaid
flowchart TB
    subgraph PI["Raspberry Pi 5 + Hailo-8 · the thinking half"]
        direction TB
        CLI["arati CLI<br/>30 verbs"] --> ACT
        MIS["mission scripts<br/>Python DSL"] --> ACT
        ACT["/arati/move<br/>one ROS action"] --> MGR
        MGR["auv_manager_node<br/>the ONLY node that talks to the board"]
        CAM["camera_node<br/>newest frame wins"] --> DET["detector_node<br/>Hailo-8 · 99.0 Hz on the chip"]
        DET --> LOCK["lock_node<br/>live box → coast → anchor"]
        LOCK --> MGR
        FLOW["downward camera<br/>optical flow = velocity"] --> EKF["right-invariant EKF<br/>late measurements replayed"]
        MGR --> EKF
        EKF --> ODOM["/arati/odom"]
    end
    subgraph BOARD["SROT board · firmware Hengla · the reflex half"]
        direction TB
        C1["core 1 — 500 Hz<br/>sensors · control · DShot"]
        C0["core 0<br/>MAVLink 100 Hz · LoRa/SD 20 Hz · display 30 Hz"]
        MIX["allocator → 7 thrusters<br/>bidirectional DShot"]
        C1 --> MIX
    end
    MGR <-->|"one USB-C cable<br/>MAVLink 2 · compid 191"| C0
    C0 --- C1
    MGR --> STATE["/arati/state<br/>armed · mode · yaw · depth · battery"]
```

Exactly one node touches the board. Everything else is a client of it — which is why a bug in
mission logic cannot, by construction, write a thruster command.

### Four repositories, one wire

Arati is the soul, not the body. The board, its firmware, the ground station and the ESC
flasher are **not ours** — they belong to the firmware team, and we reach them the same way
anyone else would.

```mermaid
flowchart LR
    M["<b>Arati</b><br/>arati_ws<br/><i>Muhammad Fahim Faisal</i>"]
    H["<b>Hengla</b><br/>srot-control-board<br/><i>Rakibul Islam</i>"]
    B["<b>Bondor</b><br/>srot-ground-station<br/><i>Rakibul Islam</i>"]
    F["srot-esc-flasher<br/><i>Rakibul Islam</i>"]
    M -->|"MAVLink 2 over USB-C"| H
    B -->|"TCP 5760 through Kutum · serial · LoRa 433 MHz"| H
    F -->|"4-way interface, on the bench"| H
    M -.->|"pull requests and issues only<br/>each with its evidence"| H
    H -.->|"never commits here"| M
```

**Warning: The same two people maintain both sides, so the checks hold them together, not the permissions.** A handful of constants
are shared — the custom command's number, the flight-mode integers, the fact that depth is
reported negative below the surface. Those are frozen on both sides, and
[`test_srot_protocol_drift.py`](src/arati_control/test/) reads the firmware's own headers to
prove ours have not drifted. A missing low-level feature is a pull request, not a workaround.

### What crosses the cable: 44 bytes

`arati move_forward 3 --gain 40` leaves the Pi as **one MAVLink 2 frame, 44 bytes long**. Ten
of them are the envelope. The part that means anything is three numbers and a tag:

<p align="center"><img src="docs/imgs/readme/wire-frame.webp" alt="The 44-byte MAVLink 2 frame for move_forward, one cell per real byte: red for the verb and its tag, blue for who is speaking and who is listening, and a lookup table of what each field means." width="100%"></p>

No thrust. No motor, no angle, no depth. Which thrusters spin, how hard, and how the hull holds
its heading for those three seconds is the board's business — the Pi only said what it wanted.
The [machine room](https://compasless.github.io/arati_ws/machine.html#shift) draws all 44 bytes, generated by
[`tools/site/wire_frame.py`](tools/site/wire_frame.py) from the project's own verb table and round-tripped
through pymavlink, so the figure cannot drift from the code.

### One verb, end to end

```mermaid
sequenceDiagram
    autonumber
    participant Op as operator / mission
    participant CLI as arati CLI
    participant AS as auv_manager_node
    participant FC as SrotFC
    participant BD as SROT board (500 Hz)
    Op->>CLI: arati move_forward 3 --gain 40
    CLI->>AS: /arati/move goal (verb + fields)
    AS->>AS: busy gate · abort flag · arm state
    AS->>FC: move('move_forward', duration=3, gain=40)
    FC->>FC: _build_params → p1..p5 (the one verb table)
    FC->>BD: COMMAND_LONG · CMD_SROT_MOVE · 44 bytes
    BD-->>FC: COMMAND_ACK — IN_PROGRESS
    loop every tick until a terminal ACK
        BD->>BD: run + brake the primitive on-board at 500 Hz
        FC-->>AS: progress
        AS-->>CLI: feedback
    end
    BD-->>FC: ACCEPTED / TEMPORARILY_REJECTED / DENIED / UNSUPPORTED
    FC-->>AS: MoveResult(SUCCEEDED | PREEMPTED | FAILED | DENIED | TIMEOUT | ABORTED)
    AS-->>Op: the outcome, and where it ended
```

The important part is the last line. A verb that cannot run **says so** — it never reports
success while the vehicle sits still.

### Photon to thrust

The other direction: light arrives, and a propeller turns. Every span up to the lock is
measured on the vehicle's own computer. The last hop is measured too, in water on 2026-12-14
and 15 (measured-bars §122, §126), but not through a vision verb: no vision loop has steered
the hull in water yet.

```mermaid
sequenceDiagram
    autonumber
    participant W as the water
    participant CAM as camera (30.18 Hz)
    participant MB as mailbox
    participant H as Hailo-8
    participant L as lock ladder
    participant V as vision verb (49.86 Hz)
    participant B as board (500 Hz)
    participant T as thrusters
    W->>CAM: photons, for a few ms
    CAM->>MB: a frame
    Note over MB: newest wins, surplus dropped<br/>16.9 ms stale, not 396 ms
    MB->>H: letterbox 0.65 ms
    H->>H: infer 9.54 ms (93.5 % of the budget)
    H->>L: decode 0.02 ms — NMS ran on-chip
    Note over CAM,L: frame → boxes on the chip: 10.05 ms median
    L->>V: a lock, or an honest LOST
    V->>B: MANUAL_CONTROL in DEPTH_HOLD, ≥ 10 Hz
    Note over B: the board has already corrected<br/>~25 times since the frame was taken
    B->>T: mixer → bidirectional DShot
    T-->>B: RPM comes back
    Note over T: in water 2026-12-14: 2 550 rpm median<br/>at full command on a tired pack
```


---

## The fundamentals

<p align="center"><img src="docs/imgs/banners/fundamentals.png" alt="Act one, the fundamentals: a 500 Hz comb at 2 ms a tick, and the critically damped step response of the loop it drives." width="100%"></p>

> *"The first principle is that you must not fool yourself — and you are the easiest person to
> fool."* — Richard Feynman, [Cargo Cult Science](https://calteches.library.caltech.edu/51/2/CargoCult.htm), 1974

Six ideas, each the same shape: the belief it corrects, **a figure with our real numbers**, a
worked example, the maths folded away, and a way to see it yourself.

### 1. A control loop is a machine that asks one question

**You would expect** a robot to be told where to go. It is told where to go *and* asked, five
hundred times a second, how far it still is — and a controller is the thing that turns that
distance into a push.

<p align="center"><img src="docs/imgs/readme/pid-lab.webp" alt="A simulated step response: the hull overshoots to 35 degrees, settles, then a current starts pushing at four seconds and the integral term pulls it back to 30." width="100%"></p>

**P** pushes in proportion to the error, and alone it overshoots — at the instant it points the
right way it is still turning. **D** pushes back against how fast the error is closing: the
brake. **I** remembers what is still missing, and is the only one that beats a steady current.
Above: a toy hull asked for 30°, with a current switched on at four seconds. PD alone would park
7.1° short for ever; adding I closes the gap, and costs 18 % overshoot to do it.

On the vehicle this loop runs **on the board at 500 Hz** — so the longest the hull is ever on
its own is 2 ms. Our old host loop ran at 20 Hz: 50 ms, twenty-five times longer for the water.

<details>
<summary><b>The maths, if you want it</b></summary>

```
u(t) = Kp·e(t)  +  Ki·∫e(τ)dτ  +  Kd·de/dt          e(t) = setpoint − measured
```

Run discretely at rate f, the controller only sees the world every 1/f seconds and holds its
output in between — which is why the rate changes behaviour even when the gains do not.
</details>

**What the pool taught the depth loop.** Theory says I beats a steady current. The pool showed
what else it does. A hull that floats needs a hard push to break the surface, and the integral
remembers that push. On 2026-12-15 every dive to 0.2 m carried it under and kept pushing:
**4.7 to 14.5 cm too deep**, at up to 0.29 m/s, then a slow climb back while the memory drained.
The cure is to stop asking the loop for depth and ask it for *speed*:

$$
v_{	ext{want}} = \operatorname{clamp}\left(-k_p\,(z - z_{	ext{target}}) + \dot z_{	ext{ramp}},\ \pm v_{\max}
ight),
\qquad u = 	ext{PI}\left(v_{	ext{want}} - \dot z
ight)
$$

A plunge now exceeds $v_{\max}$ (0.10 m/s) and is braked the tick it starts. When the hull is
fully under, the integral is *reseated* at the trim a still hold has taught it, so it forgets
the surface. On the firmware's own code, with a hull model built from that day's trace: **20.5 cm
of overshoot becomes 1.4 cm** at worst, with the trim 0.03 wrong either way, over 30 dives and
five noise draws ([measured-bars §128](.claude/context/measured-bars.md)).

<p align="center"><img src="docs/imgs/dive-plunge.svg" alt="Depth against time for a dive to 0.2 m: the board's target ramp, the hull in water on 2026-12-15 going deep past it, and the firmware's model of the same vehicle with the loop that swam and with the cascade." width="100%"></p>

<sub>Solid: measured in water on 2026-12-15 (`CTRL_TRACE`). Dashed: the firmware's own depth code on
its model of that hull. Drawn by [`tools/site/fig_dive.py`](tools/site/fig_dive.py).</sub>

> [!NOTE]
> That result is BUILT, NEVER FLOWN. The next water day dives three times with the cascade and
> three times without (`DEPTH_VEL_MAX` 0.10 against 0), and the review scores both.

**See it yourself:** [turn the knobs in the browser](https://compasless.github.io/arati_ws/machine.html#pid) ·
`ros2 run arati_manager connect --watch` streams the board's own attitude at 50 Hz.

### 2. Where am I, with no GPS?

**You would expect** one good sensor to answer that. There is no such sensor underwater: the IMU
is fast and drifts, depth is exact but in one axis, the camera sees the floor move, and the
compass inside an aluminium hull is a random number generator. Radio does not reach through
water, and we fly no DVL.

```mermaid
flowchart LR
    IMU["IMU · board<br/>fast, drifts"] -->|predict| EKF
    DEP["depth<br/>exact, 1 axis"] -->|correct| EKF
    FLOW["floor camera<br/>velocity"] -->|correct| EKF
    ZUPT["a second of stillness<br/>velocity is zero"] -->|correct| EKF
    HDG["heading: a prop's bearing,<br/>lane lines, floor tiles"] -->|correct| EKF
    FIX["a prop whose place<br/>was measured"] -->|"correct, gated"| EKF
    EKF["right-invariant EKF<br/>15 numbers"] --> STATE["/arati/localization/state<br/>usable, or why not"]
    EKF --> ODOM["/arati/odom"]
    STATE --> USE["go_to · the vision lock<br/>motion() · localization_check"]
```

So a filter predicts on the IMU and corrects with whatever arrived. It is **right-invariant**
(its error behaves the same whichever way the hull points, no Euler singularity), and with
`retrodict:=true` a late measurement is **replayed at the instant it describes** (off by default
until water measures what it buys).

<details>
<summary><b>The maths, if you want it</b></summary>

Predict `x̂⁻ = f(x̂, u)`, `P⁻ = F P Fᵀ + Q`; correct with gain `K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹`. The
invariant form defines the error on the group itself (`η = X̂·X⁻¹`), which makes the error
dynamics independent of the state for this class of system — the property Barrau & Bonnabel
prove, and the reason it converges where a textbook EKF can diverge. Each correction first
passes a chi-square gate: the squared miss over the doubt the two carry together, refused past
9.21 for two axes.
</details>

**One fix carries about 13 m.** Flow's 3.6 % scale error grows the doubt with every metre, past
`go_to`'s 0.5 m tolerance after ~13 m, where `go_to` stops rather than claim an arrival: **plan a
prop fix every ten metres or so.**

<details>
<summary><b>How it is reached, what lied to it, and how it was checked</b></summary>

**What it was, and what it is now.** Until 2026-11-20 the package was a filter with nothing
asking it anything. Node plumbing that vision and the manager needed lived inside it, two
vision nodes and two image readers lived inside it, and only one mission called it; nothing
could ask whether it was working. Now the plumbing is its own package (`arati_runtime`), the
image code is in `arati_vision`, localization imports no OpenCV, and it is reached the way
vision is: a state anyone can read, verbs that act on it, and a mission that checks it.

| Way in | What it does |
|---|---|
| `/arati/localization/state` | 10 Hz, whether or not anything feeds it: `usable`, and the reason when not, in the order an operator fixes them (no IMU, IMU silent, heading not anchored, position not placed or unaided), plus position, heading, sigma, the age of every input |
| `arati locate` | that state on one line; works disarmed |
| `arati travel` · `arati.travel()` | metres forward and right by the downward camera alone, how much of it was blind, and the speed now; needs no localization, works disarmed |
| `arati start_at` · `arati.start_at()` | where the hull was put down and which way it faces, so `go_to` works before any prop is seen |
| `go_to(x, y)` · `go_to_prop(prop)` | drive to a pool point, the board holding depth and heading; refused before any thrust unless the state is usable and the sigma within tolerance |
| `use_course` · `anchor_on` · `fix_from_prop` · `place_prop` | where each prop is, which way is north, a position from a prop, a prop from a position |
| the vision lock · `motion()` | where a lost target went, from how the hull moved; moving, or stuck |
| mission `localization_check` | the water test, in six stages, ending on a prop fix the filter did not make |
| Batighor | the localization view: usable and reason beside aiding and motion |

**The dangerous half is the confidence.** A filter carries a guess and how sure it is of the
guess. Wrong and unsure, it takes the next correction. Wrong and *sure*, it refuses it: the
gate that keeps a mislabelled prop out cannot tell a correct-but-surprising fix from a bad one.
Every row below was found against something whose answer was known, then fixed:

| What lied | Measured | Now |
|---|---|---|
| the accelerometer bias, assumed 17x smaller than this board's | a still hull walked **15.5 cm in 90 s** of the real bench recording | **0.94 cm** |
| flow's sigma, which grows like a square root while a scale error grows with distance | one fix in, the next correct fix **refused 3 times in 5** on a pool route with known truth | **0 in 15** |
| a refused fix, which only incremented a counter | a run could end 0.75 m off and say nothing | refused fixes are logged with the miss, and a streak warns |
| "aided" on a cold filter | 20 s of "aided" while the estimate ran 9 m | usable needs flow or a zero-velocity update in the last 2 s |
| stillness read from the accelerometer's *magnitude* | a sideways push of 0.4 m/s² changes it by 0.008, so a shoved hull read as still and its speed was zeroed | stillness is per axis, gravity removed; on the real recording it costs nothing (232 against 232 updates) |
| a zero quaternion from the board | fused as a level hull at 0.5° of certainty | no attitude, and the sample is skipped |

And the one that is not a lie: told "you are still" for a second whenever the thrusters rest,
the filter holds centimetres. Without it the same recording ran to **1665 m in 140 s**.

**How it was checked.** Every file read line by line, and every line executed: 99 % of the
package runs under its tests, the rest is the node's `main()`, which runs every time the stack
starts. The real node is built through ROS in a test, so a renamed topic cannot pass. Six
defects were found and fixed this way (`BUGS.md` B-133 and B-135 to B-139).

**What we checked it against.** Top teams carry a DVL; no DVL-free pool vehicle publishes
better than about 2-4 % of distance; visual-inertial odometry fails on bare pool floors; the
open-source OpenMantaClaus, a low-cost competition vehicle with no DVL, dead-reckons on its
thruster commands and calls that model its largest source of drift. So the design stays, and
each ranked candidate was tested, shipped or discarded
([the audit](.claude/context/packages/arati_localization/audit.md#every-candidate-and-what-happened-to-it)).
</details>

**State:** BUILT, NEVER FLOWN. What only water can settle is written down with its bar before
the run: flow scale against a taped target (2 % mean), the six stages of `localization_check`,
`go_to`'s speed ramp, the camera-to-IMU lag (needs the board on Kutum), and a floor-depth map
for a sloping pool.

**See it yourself:** `ros2 topic echo /arati/localization/state` with `localization:=true` ·
`ros2 run arati_planner arati locate` · [the chapter on the site](https://compasless.github.io/arati_ws/mind.html#where) ·
`python3 tools/studies/localization_candidates.py` (truth, before water) · the package page,
[`arati_localization`](.claude/context/packages/arati_localization/README.md).

### 3. The DVL we do not have

**You would expect** a velocity sensor to measure velocity. A downward camera measures *pixels
per second* — and the same pixel motion is a different speed at a different height.

<p align="center"><img src="docs/imgs/readme/flow-lab.webp" alt="The flow explainer: floor features sliding past the downward camera, with a 20 percent height error producing exactly a 20 percent speed error." width="100%"></p>

A Doppler velocity log costs more than this vehicle, so the floor camera stands in. Worked
example, with the bench rig's measured focal length: at **0.72 m** up, a floor moving at
**0.30 m/s** slides past at **214 px/s**. Be 20 % wrong about the height and every speed — and
every metre of dead reckoning built on it — is 20 % wrong in the same direction, for ever.

Against a tape, three real 30 cm slides:

| slide | measured | error | height it implies |
|---|---|---|---|
| lateral | 30.13 cm | +0.13 | 0.72 m |
| forward | 31.09 cm | **+1.09** | 0.69 m |
| back | 31.04 cm | +1.04 | 0.70 m |
| *the tape* | — | — | **0.72 m** |

Worst **3.6 %** (a low-cost DVL is ~1 %), an upper bound from a hand slide good to ±1 cm. Trust
the last column: each slide's recovered height lands on the tape's.

<details>
<summary><b>The maths, if you want it</b></summary>

```
v = (Δpixels / Δt) · h / f          214 px/s × 0.72 m ÷ 513.94 px = 0.2998 m/s
```

Features come from Shi–Tomasi corners and are tracked with pyramidal Lucas–Kanade. A turning
hull also makes the floor appear to move, so the obvious next step is to subtract the gyro's
rotation first — and it was measured three ways on the vehicle, and **left off**: the fitted
gains were refuted by their own A/B (`measured-bars.md` §19–21). It is a measured choice, not a
missing feature.
</details>

**See it yourself:** [the flow lab](https://compasless.github.io/arati_ws/mind.html#flow) ·
`ros2 run arati_planner arati calc_distance --help` — the verb that brackets a flow distance.

### 4. A neural network, on a chip that only does that

**You would expect** a faster detector to need a faster computer. Here the computer barely
takes part: the Hailo-8 does nothing but multiply the numbers a neural network is made of.

<p align="center"><img src="docs/imgs/readme/stop-chip.webp" alt="Where a frame goes on the Hailo-8: letterbox 0.65 ms, inference 9.54 ms (93.5 percent), decode 0.02 ms — 98.0 Hz against a 97.9 FPS hardware-only benchmark." width="100%"></p>

Worked example: one frame costs **10.20 ms** — 0.65 letterbox, 9.54 inference, 0.02 decode —
so **1000 ÷ 10.20 = 98.0 Hz**. The vendor's own benchmark of the bare chip says 97.9. There is
no software left to optimise; the chip is the ceiling. On the vehicle, with the colour input
fixed, it runs at **99.0 Hz**, and a frame is **10.05 ms** old when its boxes come out (median).
The rate through the whole ROS graph (53.9 Hz) and photon to detection (18.0 ms) are older runs
from before that fix and wait to be re-taken ([measured-bars §3](.claude/context/measured-bars.md)).

**Warning:** A model's `<stem>.yaml` sidecar must ship beside it. Without it the class allowlist is empty
and every frame returns a silent `[]` — with the pipeline looking perfectly healthy.

**See it yourself:** `python3 tools/bench/hailo_stages.py` on the Pi ·
[`hailo-vision.md`](.claude/context/perception/hailo-vision.md).

### 5. The detector blinks. The target does not.

**You would expect** a lost detection to mean a lost target. On real footage it usually means a
reflection, a bubble or a bad angle for a fraction of a second.

<p align="center"><img src="docs/imgs/readme/lock-ladder.webp" alt="Each rung of the lock ladder against 71 real detection gaps: coast_s covers 91.5 percent, track_buffer covers 100 percent." width="100%"></p>

So the lock climbs down a ladder — live box, then a tracker coasting on motion, then a feature
anchor matching the image itself — and each rung may be wrong for a *measured* length of time.
Over **71 real gaps** the median blink was 0.155 s and the p99 2.418 s; `coast_s = 0.80 s`
covers 91.5 % of them, and on one clip the anchor held **175 consecutive frames** the detector
had lost. At the bottom of the ladder it says `LOST`, and means it.

**See it yourself:** `python3 tools/studies/gap_distribution.py` ·
[`detection-continuity.md`](.claude/context/perception/detection-continuity.md).

### 6. Water is not air, and the camera is the first casualty

**You would expect** water to tint the picture. It does that — and it also bends the rays, which
quietly shrinks the camera's view.

<p align="center"><img src="docs/imgs/readme/colour-loss.webp" alt="Mean red, green and blue per venue over 119 real frames: red falls to 36 percent of the strongest channel at RoboSub and 44 percent at Mirpur." width="100%"></p>

Colour first: over 119 real frames red falls to **36 %** of the strongest channel at RoboSub and
**44 %** at Mirpur. Then geometry, which is the one worth checking by hand. We calibrated the
downward camera in air: **63.8°**, from 25 views, with the result checked against a tape
before it was trusted. Behind a flat port in water, Snell's law says the same lens sees

```
2 · asin( sin(63.8° / 2) / 1.333 )  =  46.7°
```

**Caution:** 46.7° is computed, not yet measured in water ([the pool list](.claude/context/platform/first-pool-verification.md)).
A search pattern using the air figure would believe it sweeps 37 % more course than it sees.

| the water does this | so this breaks | measured |
|---|---|---|
| absorbs red first | colour thresholds, contrast tricks | red at 36–44 % of the strongest channel |
| bends light at a flat port | any angle taken in air | 63.8° in air → **46.7°** by Snell (not yet checked in water) |
| blocks radio | telemetry, GPS, rescue | 2.4 GHz kill link dead 15 cm down (2026-12-18) |
| moves while you decide | dead reckoning | 0.12 m/s current → **1.374 m** of drift in 40 s |

**Warning: Image enhancement** — the first fix every underwater tutorial suggests — was measured
across 17 configurations, four props and three venues and was **never once positive**: on the
gate it took detection from 30.4 % of frames to **1.2 %**. It ships disabled, and a test keeps
it that way.

**See it yourself:** `ARATI_ARCHIVE=… python3 tools/studies/colour_loss.py` ·
[`underwater-vision.md`](.claude/context/perception/underwater-vision.md).

---

## The machine

<p align="center"><img src="docs/imgs/banners/machine.png" alt="Act two, the machine: the hull in profile, dimensioned 702.0 mm with its tunnel thrusters and the axial pusher at the stern, read off the CAD." width="100%"></p>

| part | what |
|---|---|
| flight controller | **SROT board**, firmware **Hengla** — ESP32 (dual core) + RP2350 |
| control loop | **500 Hz** on ESP32 core 1 (sensors, control, DShot). Core 0: MAVLink 100 Hz, LoRa/SD 20 Hz, display 30 Hz |
| companion | **Kutum**: Raspberry Pi 5 + Hailo-8 AI HAT — ROS 2 Jazzy on the vehicle, Humble on dev boxes |
| link | **one USB-C cable**, MAVLink 2 at 115200, compid **191** (`MAV_COMP_ID_ONBOARD_COMPUTER`) |
| sensors | IMU, depth, leak, kill switch, both battery packs, per-motor RPM — **all on the board**, one clock |
| thrusters | **7 on the final hull**, mixed by the board as `FRAME_CLASS` 4 and driven that way in water since 2026-12-14 |
| cameras | forward + downward USB; per-camera calibration measured in air, carried into water by Snell's law |
| velocity | the **downward camera**. No DVL is fitted, and none has ever been validated in water |

<p align="center"><img src="docs/imgs/readme/cores.webp" alt="The ESP32 two cores as orbits: core 1 runs sensors, control and DShot at 500 Hz; core 0 runs MAVLink, the display, LoRa and the SD card." width="46%"></p>

**The hull**, read from the CAD: **702.0 × 176.1 × 171.1 mm** body, fineness 4.04, and
409.6 mm across the foam shell of the next hull. Four ⌀84 mm tunnels (lateral pair 350.0 mm
apart, vertical pair 519.0 mm), one axial pusher, two roll thrusters 240.3 mm apart: **seven
thrusters, all six axes actuated.** The hull that swam had its roll pair 231.5 mm apart, and the
board still flies that geometry (`FRAME_CLASS` 4) until the shell is in the water.

> [!CAUTION]
> **A fresh board flies a different vehicle.** Its default `FRAME_CLASS` 0 is the old Dubomini's
> eight T200s; set `FRAME_CLASS` 4 (`arati`), the frame that swam on 2026-12-14 and 15. The CAD
> has no materials, so mass, buoyancy and drag are not quoted: a float test measures them.

**The next hull wears a shell.** In the CAD, the flown hull gains a black outer shell over each
side, filled with PU foam: 3.53 L of it, worth 3.5 kg of lift. Every rotor turns 1.21 to 1.26 mm
clear of its 78.8 mm bore, and the lateral motors finally sit on their tunnels' axes. Counting
the solids, the foam and the dry can, the CAD accounts for 9.6 L. A 14.5 kg vehicle needs 14.7 L
to float neutral, and only a float test can say where the other 5.1 L comes from. The board
keeps flying the hull that swam until the shell is built and its frame is rebuilt to match
([measured-bars §136](.claude/context/measured-bars.md)).

**[Turn the hull in your hand](docs/assets/cad/arati-hull.stl)** (GitHub opens it in 3D), or
[take it apart on the site](https://compasless.github.io/arati_ws/machine.html#body), 95 bodies on a fader.


### The computer inside: Kutum

The Pi and its Hailo are called **Kutum**, after Abanindranath Tagore's *Kutum Katam*:
figures made from branches other people threw away. The last companion computer burned at
RoboSub 2025 and took its setup with it, because the setup was never written down. This one
is a folder, [`kutum/`](kutum/README.md), and the machine can be rebuilt from it.

<p align="center"><img src="docs/imgs/readme/kutum-stack.webp" alt="Kutum, layer by layer: Arati, Python, ROS 2, the Hailo stack and Ubuntu, each owned by one file in kutum/, on a Raspberry Pi 5 and a Hailo-8 owned by a screwdriver." width="100%"></p>

```bash
kutum/deploy.sh fh1m@kutum.local      # sync, check the machine, clean build, gate the vehicle
kutum/backup.sh fh1m@kutum.local      # pull what only the vehicle has, before the card dies
ssh fh1m@kutum.local bash -s < kutum/doctor.sh   # is it still Kutum? read-only
```

What it is, what was wrong with it, and the eight steps from a blank SD card:
[the Kutum chapter](.claude/context/kutum/README.md).

**Why a Hailo, not NVIDIA.** The one part we did not design had to be one we could understand:
a chip that only multiplies, at about 2.5 W, behind a driver and runtime we build from source
(its compiler and firmware are closed, and we say so). We found no other open-source AUV stack
on a Hailo-8, so our numbers are written to be reused:
[the Hailo-8 frontier](.claude/context/perception/hailo-frontier.md).

---

## The eight packages

| package | what it owns | Python LOC | test files |
|---|---|---:|---:|
| [`arati_vision`](.claude/context/packages/arati_vision/README.md) | cameras, Hailo detection, the lock ladder, optical flow, optics | 29 332 | 203 |
| [`arati_control`](.claude/context/packages/arati_control/README.md) | the verbs and the board driver — a pure library, **zero entry points** | 13 668 | 98 |
| [`arati_planner`](.claude/context/packages/arati_planner/README.md) | the `arati` CLI, the mission DSL, the missions | 9 970 | 72 |
| [`arati_manager`](.claude/context/packages/arati_manager/README.md) | `auv_manager_node` — the one node that talks to the board | 11 134 | 110 |
| [`arati_localization`](.claude/context/packages/arati_localization/README.md) | the right-invariant EKF, retrodiction, course priors, heading anchor | 4 495 | 36 |
| [`arati_interfaces`](.claude/context/packages/arati_interfaces/README.md) | one action, one state topic — the entire ROS surface | IDL | — |
| [`arati_runtime`](.claude/context/packages/arati_runtime/README.md) | how every node runs: executor, clean Ctrl-C, `bringup.yaml`, restarts, realtime | 600 | 5 |
| [`arati_batighor`](.claude/context/packages/arati_batighor/README.md) | Batighor, the operator center: Lichtblick served from Kutum, on our layouts | 267 | 2 |

**519 test files against the source.** The ROS surface really is that small: one action
`/arati/move` carrying one verb per goal, and one topic `/arati/state` published twice a second,
where an absent value is `NaN` and never `0.0`.

### Adding a verb is two edits

```python
# 1. a row in src/arati_control/arati_control/commands.py
'move_forward': {
    'help':     'Drive forward for `duration` s at `gain` percent thrust.',
    'fields':   ['duration', 'gain', 'settle'],
    'defaults': {'gain': 80.0, 'settle': 0.0},
},
# 2. a method of the same name on the facade. That is all.
```

The CLI, the action server and the Python client all read that one table, so `--help`, argument
parsing and dispatch follow automatically. **30 verbs** today.

**Warning: There is no verb the board cannot run.** A host heading lock and distance-closed moves
existed for the old backend; the board holds heading itself
and there is no DVL to close a distance on, so they were deleted rather than refused. Faking one
host-side is how a mission comes to believe it moved a metre it never moved.

---

## Batighor: the lighthouse

Batighor (বাতিঘর) is a lighthouse: it watches the water and guides the vessel home. It is
the operator center, and it is a web page. Kutum serves [Lichtblick](https://github.com/Lichtblick-Suite/lichtblick)
on our layouts, so any browser that opens `http://kutum.local:8000/` is connected to the
vehicle, with nothing installed on the laptop. A second operator costs Kutum a few kilobytes.

<p align="center"><img src="docs/imgs/readme/batighor-vision.webp" alt="Batighor's vision view, animated: the forward camera on a gate with the lock drawn as a red box and the detections beside it, the downward camera on the 2026 bins, the lock ladder lighting its rungs, and the lock's authority plotted from 0 to 1." width="100%"></p>

<sub>The vision view. Recorded footage in place of the cameras (a bench, not the water),
the real board on the USB-C cable, every plot live. Detector 11 to 18 Hz through the ROS
graph on the bench; the lock rung is named on the picture, not buried in a log.</sub>

**To run it:**

```bash
# 1. from the dev box, after any change: put the code on Kutum
kutum/deploy.sh fh1m@kutum.local

# 2. on Kutum, in a shell opened after that deploy: the stack with Batighor
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true

# 3. on the operator's laptop, either
#    a browser at http://kutum.local:8000/          (nothing to install)
python3 tools/pool/batighor_desktop.py kutum.local   # the Lichtblick desktop app
```

**A pool day from one laptop.** Every step of [Pool day](#pool-day-first-command-to-last),
and where it is done:

| step | where | what you type or look at |
|---|---|---|
| link up | browser | `http://kutum.local:8000/`; the status strip reads the board |
| start the stack | **Terminal** tab | `arati-up` (once per boot; it reopens the same session) |
| can it arm? | **Terminal** | `arati-check`: every FAIL fixed, trial settings named |
| dry and wet checks | **Bondor** (TCP `10.42.0.2:5760`), then closed | health, kill CUT/CLEAR, motors one by one, zero depth |
| one verb at a time | **Helm** tab, or **Terminal** | `arati arm`, `arati set_depth --target -0.4` |
| watch it | **Cockpit**, **Health**, **Thrust** | depth, heading, packs, ESC speeds and temperatures |
| the mission | **Terminal** | `mission my_route --dry-run`, then `mission my_route --countdown 0` |
| stop | the pinned keys | STOP, SURFACE, DISARM, on every tab |
| finish | **Terminal** | `arati-down`; the run is in `~/arati/runs/<time>/` |

Both open the same console. Where `kutum.local` does not resolve, use Kutum's address in its
place. `--view <name>` opens the desktop app on one view, and `--one-screen` keeps it to one
window on a two-screen laptop. A browser tab left open takes a new layout on reload; the
desktop app takes it at its next start.

**What it is not.** Bondor, the board team's ground station, talks to the board: telemetry
over the cable and the LoRa bridge. Batighor talks to the stack on Kutum: what the cameras
see, what the lock holds, what the filter believes, what the planner is about to do. The two
answer different questions, and neither commits to the other's repository.

<p align="center"><img src="docs/imgs/readme/batighor-two-screens.webp" alt="Batighor on a two-screen laptop, animated: above, the pilot console with both cameras, the gate locked, the downward camera's flow points, the pool in 3D and the mission's verbs; below on the strip screen, STOP SURFACE DISARM, depth, compass, armed and AUTO, eight ESC speeds, attitude and the pool map with the vehicle on it. A banner reads for illustration." width="100%"></p>

<sub>For illustration only. The board is the test suite's fake board and the position is emulated, so the depth, heading, track and ESC speeds are made up; the pictures are recorded pool footage and every box, lock, flow point and verb was computed by the real stack on Kutum, which ran a scripted mission through the real manager and planner. Nothing here has been in water.</sub>

<p align="center"><img src="docs/imgs/readme/batighor-cockpit.webp" alt="Batighor's cockpit view: forward and downward cameras with detections and the lock drawn over them, the Control Center with STOP, SURFACE and DISARM pinned at the top, the vehicle's compass and depth gauge, the hull in 3D, and the Vision instrument showing each camera's lock ladder." width="100%"></p>

**One console, fifteen tabs**: Cockpit, Terminal (the `arati-up` tmux session, for work
at the shell), Recording (record any profile in any format, and tick which missions keep a
blackbox), Mission, Helm, Navigation, Vision, Flow, Thrust, Health, Link, Log, Files, Tune and
Inspect, with a status strip over all of them. Calibrate is in the layout menu.
With a second screen under the first, the pilot console keeps the pictures and the keys above
and the vehicle's vitals below. The helm takes a verb typed whole, in the `arati` CLI's
grammar. Mission shows what the vehicle is trying to do against where it is, Files shows the
missions and the deck as Kutum holds them (read only), and the pool, the props and the hull
are one 3D scene.

<details>
<summary><b>The decisions that were made for the person on the pool deck</b></summary>

- **STOP, SURFACE and DISARM are pinned.** Always one row of three keys, always on screen,
  each saying under its name what it does. A key that needs a scroll is not one press.
- **Absence is `--`, never `0.0`.** The board suppresses values it cannot stand behind; the
  screen does the same. An unwired battery input reads `--`, not a pack at 1.4 V (that one
  took two bug reports, B-148 and B-149, to get right).
- **Honest about where the vehicle is.** Before the filter is anchored on a prop, Arati is a
  hollow amber hull labelled "by its start"; it turns solid red with its sigma only when the
  filter has earned it. Props from a rulebook are dashed amber, `nominal`, until measured.
- **A plot keeps its range.** A steady lock authority of 1.0 once drew on a 0.94 to 1.06 axis
  and looked like a seizure. Bounded things are drawn on their bounds.
- **The first thing you see is the views.** The sidebar that Lichtblick opens by default,
  a fifth of the screen saying "Select a panel", is closed on a first visit.
- **Every number has a place to be wrong.** Each view is generated from one table
  (`views.py`), and a test fails if a topic the stack publishes shows up nowhere.

</details>

<details>
<summary><b>Some of the other views</b></summary>

<p align="center"><img src="docs/imgs/readme/batighor-map.webp" alt="The map view: a pool outline with the floor soundings, the gate, bin and flare as dashed amber nominal props, and Arati drawn hollow amber by its start." width="100%"></p>

**Map**: plan a run. The pool from the course file, north up, the props you have placed and
the ones you have not (listed, never put at the origin), and the hull on it.

<p align="center"><img src="docs/imgs/readme/batighor-chain.webp" alt="The chain view: both cameras beside a table of how old each stage's data is, frame to detect to track to lock, with p50 and p95 in milliseconds, and below it the frame-to-command plot, empty until a vision verb drives." width="100%"></p>

**Inspect** (the chain): photons to thrust, each stage's age as p50 and p95. It also lists
what the board does not send yet, each with the firmware ask that would fix it.

<p align="center"><img src="docs/imgs/readme/batighor-localization.webp" alt="The localization view: the map, usable and why not, aiding, position, sigma, velocity from flow against the filter, heading from each source, and floor height against depth." width="100%"></p>

**Localization**: whether the filter is usable, why not, and what is aiding it.

<p align="center"><img src="docs/imgs/readme/batighor-downward.webp" alt="The downward view: the downward camera at full height with its boxes and the tracked floor features, beside the velocity, scale, distance and height plots." width="100%"></p>

**Downward**: everything under the hull, the floor features the speed sensor is tracking
and the height it is trusting.

<p align="center"><img src="docs/imgs/readme/batighor-health.webp" alt="The health view: every subsystem graded, the board's and Kutum's, each row once, with warnings in amber." width="100%"></p>

**Health**: every subsystem graded. Red means look now, and only errors and an armed
vehicle get it.

Also **weak_link**, a layout for a slow connection.

</details>

**Previews are bench, not water.** These pictures are the real SROT board on Kutum with the
vision stack replaying recorded footage (forward: the 2025 gate at Mirpur with `gate_sharks`;
downward: the 2026 bins with `bin_fire_blood`) and an invented course. Nothing here has been in
the water on this platform. State: **RUNS TODAY** on the bench, **BUILT, NEVER FLOWN** in the
hull. Run it yourself: [`arati_batighor`](.claude/context/packages/arati_batighor/README.md).

---

## Asking it to do something

> *"There are two ways of constructing a software design: One way is to make it so simple that
> there are obviously no deficiencies, and the other way is to make it so complicated that there
> are no obvious deficiencies."* — C.A.R. Hoare, [ACM Turing Award Lecture](https://amturing.acm.org/award_recipient/hoare_4622167), 1980

A mission is a Python script, not a state machine you have to draw. The vision verbs are
pixel-native and **never raise** — they return where and how they finished, so a mission
branches on reality instead of on an exception.

```python
res = arati.vision.align(
    'hole', lat=0, yaw=0,      # centre it: signed pixels from frame centre
    fwd=62, fwd_mode='area',   # and hold this standoff
    hold=4.0, fire=[1, 2],     # two shots, each gated on a NEW frame
    lock_on=True, brake=False,
)

if not res.saw_target:         # never read x_px before this — NaN < n is silently False
    return search_pattern(arati)
if res.x_px > 0:               # it ended right of centre, so recover right
    arati.move_right(duration=0.6)
```

That comment on line 8 is the whole philosophy compressed: **a result that is absent must never
be mistaken for a result that is zero.** Outcomes are `ALIGNED`, `LOST`, `TIMEOUT`, `NO_CAMERA`,
`ABORTED`, `DRIFTED` (centred while driving, off centre once stopped and re-measured),
`ESTIMATED_CROSSING` and `COMMIT_UNVERIFIED` (a gate pass-through: losing the gate is
not seeing the hull cross it), `FAILED` — and `FAILED` is what a refused axis comes back as, rather than an
exception that would unwind a mission mid-dive.

### What a task actually looks like

Not a flowchart of boxes: the real shape of a gate run, with the places it is allowed to give up
marked as clearly as the places it succeeds.

```mermaid
stateDiagram-v2
    [*] --> ARM
    ARM --> SEARCH: armed, gates passed
    ARM --> [*]: refused — say why, do not retry blindly
    SEARCH --> DETECTED: detected('gate') inside a 1.0 s window
    SEARCH --> SEARCH: sweep — an `if` runs once, a search needs a loop
    SEARCH --> GIVE_UP: budget spent
    DETECTED --> ALIGN: vision.align on signed pixel offset
    ALIGN --> ALIGNED: centred within err_px
    ALIGN --> DETECTED: LOST — climb the ladder back down
    ALIGN --> GIVE_UP: TIMEOUT / NO_CAMERA / FAILED
    ALIGNED --> DRIVE: one SROT_MOVE, braked on the board
    DRIVE --> SCORED
    GIVE_UP --> NEXT_TASK: a task that cannot be done<br/>must not cost the run
    SCORED --> NEXT_TASK
    NEXT_TASK --> [*]
```

---

## A run, from the inside

The vehicle does not know where it is. It knows what it *believes*, and how sure it is — and
those are different things the moment the detector blinks.

A mission is not a list of waypoints executed. It is three things happening at once, on three
different clocks, and the interesting part is what happens when they disagree.

<p align="center"><img src="docs/imgs/readme/brain-run.webp" alt="Three panes on one clock: what Arati sees (the forward camera at 30.18 Hz, with a detection on the bins and the lock rung named), what it believes (the course as priors, truth against belief, with the certainty drawn as a growing circle), and what it does (the verb in flight, the three axis demands, and the run budget — 26 seconds of 60 spent, two tasks done)." width="100%"></p>

| the pane | the clock | what it is really showing |
|---|---|---|
| **what it sees** | 30.18 Hz — the camera's true capture rate, measured | the detector *blinks*. Across 71 recorded gaps the median blink is **0.155 s** and the worst is **4.00 s**, so the thing control follows is never the raw detection — it is a lock climbing a measured ladder: live box, tracker coast, geometric anchor, then a refusal said out loud |
| **what it believes** | corrected when a measurement arrives, not when it is convenient | there is no GPS and no DVL, so between sightings the belief is dead reckoning and it **drifts**. The circle is how sure it is, and it grows while the vehicle is blind. A prior for where a task should be is not a sighting of it |
| **what it does** | 50 Hz — the host's command rate into the board | one verb in flight at a time, with a budget. A verb that cannot finish **says so**: the run ends a task early on purpose, because that is what the budget did |

The rule the three panes exist to make visible: **a task that cannot be done must not cost the
run.** Refusing loudly and moving on scores more than a vehicle that spends sixty seconds
proving it cannot see a gate.

**See it yourself:** [ride along for a whole run](https://compasless.github.io/arati_ws/mind.html#brain) —
scrub to any task, change the speed, and watch the belief circle grow every time the detector
blinks.

---

## What keeps it from hurting someone

> *"For a successful technology, reality must take precedence over public relations, for nature
> cannot be fooled."* — Richard Feynman, Rogers Commission Report, [Appendix F](https://wist.info/feynman-richard/5360/), 1986

Six rules, and they are not negotiable. They are also the reason several features are *slower*
than they could be.

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> CHECKING: arm requested
    CHECKING --> DISARMED: firmware rev below the floor — REFUSED
    CHECKING --> DISARMED: barometer unhealthy — every automatic move denied
    CHECKING --> ARMED: all gates pass
    ARMED --> MOVING: a verb is dispatched
    MOVING --> ARMED: terminal ACK
    MOVING --> SURFACING: leak · battery sag · link silent 5 s · companion silent
    ARMED --> SURFACING: the same, at any time
    SURFACING --> DISARMED: surfaced and idle — auto-disarm
    ARMED --> DISARMED: Ctrl-C, stop, or disarm — these bypass the busy gate
    note left of SURFACING
        the board does this by itself,
        with or without the Pi
    end note
```

<details>
<summary><b>The six rules, in full</b></summary>

1. **Always have a disarm path.** Ctrl-C on the manager stops and disarms.
2. **Cooperative abort.** Every motion loop checks the abort flag once per tick; `disarm`,
   `stop` and `surface` bypass the busy gate so they always execute.
3. **The heartbeat keeps ticking.** Nothing in a callback may block long enough to break it —
   the board surfaces after 5 s of silence.
4. **Neutral on startup.** No axis is commanded until a verb asks for it.
5. **Propellers clear, and a human on the kill switch**, before anything arms.
6. **Never claim a verb worked without seeing the value it produced.** The recurring defect in
   this codebase is a plausible number standing in for an absent measurement.

</details>

### The chain, as it is configured today

<p align="center"><img src="docs/imgs/readme/safety-chain.webp" alt="The safety chain: eight links from the kill switch to 'absence is not zero', with the failure being traced to the link that catches it." width="100%"></p>

Eight links, each owned by a different part of the system. The figure is drawn from a **live
reading taken off the board on 2026-09-22** ([`docs/data/board.json`](docs/data/board.json), by
[`tools/site/board_snapshot.py`](tools/site/board_snapshot.py)), which settled two things prose had got wrong:

- **The leak link is armed again.** It was off on 2026-09-07 (`LEAK_EN = 0`, and the firmware gates
  both the pre-arm refusal and the surface failsafe on that one parameter). The live extended health
  word now reports `LEAK` present, enabled and healthy, reading dry.
  ([`srot-board-soul.md`](.claude/context/platform/srot-board-soul.md) §4 records the old state.)
- **Kill requires a live power-board measurement.** A scalar `KILL = 0` alone is not proof of
  power. The host cross-checks thruster battery instance 1, shows `UNKNOWN` without it, and
  `arm()` refuses both known CUT and, by default, UNKNOWN. The separate
  [SROT power subsystem](https://github.com/Compasless/srot_power_subsystem) supplies the existing
  ESP-NOW voltage/kill path with an A3144 Hall switch and local MOSFET. Its wiring, bench
  evidence and `/arati/thruster_pack` / `/arati/safety` integration are documented
  [here](.claude/context/platform/power-subsystem.md). This adds no host ESP-NOW listener.

The same reading prints the board's own configuration line, the sign chain above stated by the
board itself. On this hull it reads `FRAME_REVERSE = 0` with `MOT_n_DIRECTION`
`-1,1,1,-1,1,1,1,1`, as driven in water on 2026-12-14. `FRAME_REVERSE = 1` belonged to the old
Dubomini hull: change one motor at a time with `MOT_n_DIRECTION`, never by turning it back on.

The site lets you [pick a failure and watch which link takes it](https://compasless.github.io/arati_ws/machine.html#safety).

**Warning: Firmware revision is a hull-safety interlock**, checked at connect *and inside* `arm()`.
Revision 10 inverted yaw; a board below the floor takes every turn backwards. The floor lives in
`srot_protocol.py` and is deliberately not quoted here, because a number in a README is exactly
the kind of thing that goes stale — `test_doc_drift.py` fails any doc that states it.

---

## The ledger

<p align="center"><img src="docs/imgs/banners/ledger.png" alt="The ledger: one mark per entry — 18 struck through because they take an earlier result back, 7 amber because the measurement said no." width="100%"></p>

> *"It doesn't make any difference how beautiful your guess is… If it disagrees with experiment,
> it's wrong."* — Richard Feynman

[`measured-bars.md`](.claude/context/measured-bars.md) is the file this project is really built
on: **198 entries, 1,525 rows of numbers**, each with the method, the conditions and the bar it had
to clear. Tests read it. A constant that drifts from it fails CI.

**21 of those 198 entries say in their own title that they took an earlier result back.** 10
more measured an idea and concluded it should stay switched off. The retractions live in the
same file as the results that stand, in the middle rather than in an appendix:

<p align="center"><img src="docs/imgs/readme/ledger.webp" alt="The measurement ledger as a core sample: one column per entry in the order written, red for the 18 that took a result back." width="100%"></p>

<p align="center"><img src="docs/imgs/readme/retractions.webp" alt="Five retractions, each with the belief struck through and the measurement beneath it." width="100%"></p>

None of that is hidden, because a capability map that promotes bench results to flight results
is how a team finds out at the venue.

### The tests are the argument

<!-- stats:table:begin -->
```
arati_control        2 084 passed        the verbs, the wire, the refusals
arati_vision         2 076 passed        detection, the lock ladder, optics, flow
arati_manager        1 249 passed        the node, bring-up gates, the docs contract
arati_planner          726 passed        the CLI, the DSL, the missions
arati_localization     525 passed        the filter, retrodiction, course priors
arati_runtime           72 passed        how every node runs, restarts and stops
arati_batighor         380 passed        the operator center
test/ (repo-wide)      693 passed        nothing unreachable, the retired stack stays retired
                     ─────────────
                     7 805 passed, 0 failed
```
<!-- stats:table:end -->

> *"Computing science has very convincingly shown that simplicity is a necessary precondition for
> reliability."* — Edsger W. Dijkstra, [EWD1175](https://www.cs.utexas.edu/~EWD/transcriptions/EWD11xx/EWD1175.html)

The unusual ones are the guards: a doc that states a constant the code no longer holds fails,
and so does our wire copy drifting from the firmware's own headers:

```mermaid
flowchart LR
    DEV["a change"] --> HOOK["editor hooks<br/>py_compile + the matching test file<br/>+ the doc guards on a doc edit"]
    HOOK --> UNIT["8 suites · 7 805 tests"]
    UNIT --> GUARD["the drift guards"]
    GUARD --> G1["test_doc_drift<br/>docs vs code"]
    GUARD --> G2["test_srot_protocol_drift<br/>our wire copy vs THEIR headers"]
    GUARD --> G3["test_docs_contract<br/>published figures vs measurements<br/>every doc reachable from the book"]
    GUARD --> G4["test_the_retired_stack_stays_retired<br/>every tracked file vs the stack we left"]
    G1 --> REPLAY["recorded footage and bags<br/>the vision pipeline, no water needed"]
    G2 --> REPLAY
    G3 --> REPLAY
    G4 --> REPLAY
    REPLAY --> BENCH["the bench: the real board,<br/>armed, propellers off"]
    BENCH --> POOL["a pool day — four hours,<br/>and the only thing that settles it"]
    POOL -->|"2026-12-14 and 15"| WATER["WATER<br/>four missions untethered"]
```

And the rule behind them: **a test that has never failed against a real defect is not a guard.**
Break it deliberately, watch it fail, restore it. Several tests in this repo have a comment
recording the day they were injection-verified.

### When it does not come back

Every leaf is something we can read after a run. A mission run with `--blackbox` keeps its own
bag and a `verdict.json`; `arati-bb show latest` prints the run in order.

```mermaid
flowchart TB
    Q["the vehicle did not do what the mission said"] --> A["did it ever arm?"]
    Q --> B["did it see the target?"]
    Q --> C["did it move?"]
    A --> A1["/arati/state armed flag<br/>+ the refusal string from arm()"]
    B --> B1["detections topic empty?<br/>check the model's .yaml sidecar —<br/>a missing one yields a silent [ ]"]
    B --> B2["saw it, then lost it?<br/>the lock ladder logs which rung it ended on"]
    C --> C1["ACK was DENIED / UNSUPPORTED<br/>— the board refused, and said so"]
    C --> C2["ACK was ACCEPTED but nothing moved<br/>— ESC RPM is the witness;<br/>a count of frames is not"]
    C --> C3["still in AUTO after a cancelled move<br/>— MANUAL_CONTROL is discarded until the mode changes"]
    A1 --> LOG["the run folder: ARATI_RUN_DIR<br/>bag + board tlog + blackbox verdict"]
    B1 --> LOG
    B2 --> LOG
    C1 --> LOG
    C2 --> LOG
    C3 --> LOG
```

---

## What stands in the way

<p align="center"><img src="docs/imgs/banners/open.png" alt="Act three, open: it drove itself, it has not yet seen. Four missions untethered on 15 December 2026; the waterline with depth rungs at one, two and three metres and the vehicle under it. Nothing it sees has steered it yet." width="100%"></p>

> *"A ship in port is safe, but that is not what ships are built for."* — John A. Shedd, 1928;
> [a motto Grace Hopper lived by](https://quoteinvestigator.com/2013/12/09/safe-harbor/)

Eight things, from the first days in the water, and **none of them can be settled at a desk**:

<p align="center"><img src="docs/imgs/readme/blockers.webp" alt="Eight blockers, each keyed by what can clear it: water or hardware." width="100%"></p>

The live list is [`ROADMAP.md`](.claude/context/ROADMAP.md) — one status file, so it cannot
disagree with itself. The asks already sent upstream, each carrying the evidence that produced
it, are in [`.claude/context/upstream/`](.claude/context/upstream/README.md).

---

## Every document in this repository

This README is a map, not the territory. The documents below are the territory, and they are
kept beside the code they describe rather than pasted in here.

**The docs live in [the wiki](https://github.com/Compasless/arati_ws/wiki).** Read them there, organise
them there, and edit them there: the book is its sidebar, every page has its own short name, and
any page can be changed from the browser. Each page is also a file in this repository, and the two
are kept the same automatically ([`.github/workflows/wiki.yml`](.github/workflows/wiki.yml)):

- **a wiki edit** is turned back into its file, checked by the doc guards, and committed to `main`
  under the editor's name. An edit that breaks a guard becomes a pull request that says what failed;
- **a push to `main`** rebuilds the wiki from the files, so a code change and its documentation
  can still land in one commit.

The [site](https://compasless.github.io/arati_ws/) tells the story, with the interactive explainers.

What keeps them true: [`test_docs_contract.py`](src/arati_manager/test/test_docs_contract.py)
fails on a document the book does not reach or a link that does not resolve;
[`test_doc_drift.py`](src/arati_control/test/test_doc_drift.py) fails on a document that states a
constant the code no longer holds. The [command reference](.claude/context/reference/commands.md)
is generated from the code, and the test counts on this page and the site are rewritten by
every full test run ([`tools/ci/published_counts.py`](tools/ci/published_counts.py)).

Read them in order as **[the Arati book](.claude/context/README.md)** — 73 chapters in nine parts,
from why the vehicle exists to every number it has measured. Or dip in:

**Start here**

| document | what it gives you |
|---|---|
| [`the-shift.md`](docs/the-shift.md) · [(rendered)](https://compasless.github.io/arati_ws/the-shift.html) | the architecture from first principles: why reflexes live on the board and thinking on the Pi |
| [`capability-map.md`](docs/capability-map.md) · [(rendered)](https://compasless.github.io/arati_ws/capability-map.html) | every capability with its evidence and an honest verification state |
| [`ROADMAP.md`](.claude/context/ROADMAP.md) | **the one status file** — where we are, what is left, what is blocked |
| [`measured-bars.md`](.claude/context/measured-bars.md) | every shipped constant with the measurement behind it, retractions included |
| [`BUGS.md`](.claude/context/BUGS.md) | the single defect register |
| [`reference/commands.md`](.claude/context/reference/commands.md) | **generated from the code**: all 30 verbs with their fields and defaults, which ones run on the board, every executable, launch argument, node parameter and wire constant |

<details>
<summary>**The platform** — [`.claude/context/platform/`](.claude/context/platform/) · 15 documents</summary>

`srot-architecture` · `srot-integration` (the traps that cost us runs) · `srot-board-soul` · `cross-repo-contract` ·
`firmware-revisions` (what each board revision changed) · `vision-control-split` · `vehicle-spec` ·
`launch-combinations` · `first-pool-verification` · `first-swim` (the first route, control only, as a script) ·
`pool-day` · `pool-day-round-4a` · `foxglove-and-bags` · `ros2-conventions` · `system-harmony`

</details>

<details>
<summary>**Kutum, the compute module** — [`.claude/context/kutum/`](.claude/context/kutum/README.md) · 4 documents</summary>

`README` (the chapter: what it is, the home folder, when it burns) · `pi-hailo-vision-box` (the measurement that chose it) ·
`pi-and-env-traps` · `remote-access`

</details>

<details>
<summary>**Perception** — [`.claude/context/perception/`](.claude/context/perception/) · 16 documents</summary>

`hailo-vision` · `vision-architecture` · `vision-what-to-do-next` · `underwater-vision` ·
`camera-and-calibration` · `camera-colour-decision` · `camera-latency` · `detection-continuity` ·
`never-lose-the-target` · `ladder-register` · `depth-estimation` · `downward-camera` ·
`dual-camera-setup` · `pipeline-hardening` · `tau-plan` · `video-testing`

</details>

<details>
<summary>**Missions** — [`.claude/context/missions/`](.claude/context/missions/) · 7 documents</summary>

`command-reference` (all 30 verbs) · `client-and-dsl-api` · `mission-cookbook` · `detected-paradigm` ·
`precision-alignment` · `vision-results` · `verbs-srot-unlocks`

</details>

**Per package** — [`.claude/context/packages/`](.claude/context/packages/README.md) · one page each ·
**Upstream asks** — [`.claude/context/upstream/`](.claude/context/upstream/README.md) ·
**The earlier stack** (Pixhawk, Jetson, the simulator) — the tag `last-with-pixhawk-and-sim`

---

## Three acts

**Act I — the lab years.** Arati began as the autonomy software for a university AUV programme.
The programme had placed **2nd at RoboSub 2023** the year before the author arrived; he joined in
2024 as a junior member of the AI and machine-vision team, led that sub-team in 2025 (RoboSub:
8th of 58), and was engineering lead for the 2026 campaign (8th of 58 again, 4 083 → 6 234
points). A closed inner loop and a 20 Hz host loop steering a box we were not allowed inside.
It placed, and it had a ceiling.

**Act II — opening the box.** The ceiling was never the code; it was the boundary. So the
boundary moved. The firmware team built a board we could write the control loop for, a Pi with a chip
that does nothing but see took the thinking, and the vehicle became two computers. Our own loop
got *slower* — and the vehicle got steadier, because the fast loop moved to where it belongs:
**10 control corrections for every command we stream at 50 Hz**, and 1 500 for a 3-second
primitive sent once.

**Act III — open.** In September 2026 the author left the university, on principle, and Arati
continues independently. The vehicles, the team name and the university's materials stayed
there. What lives here is the software and its measurements.

### Why keep going

> *"I've always pursued my interests without much regard for final value or value to the world.
> I've spent lots of time on totally useless things."*
> — Claude Shannon, [IEEE Spectrum](https://spectrum.ieee.org/claude-shannon-tinkerer-prankster-and-father-of-information-theory)

Shannon is the role model here, and not for information theory. He built a machine whose only
function was to switch itself off, a mechanical mouse that learned a maze, and a computer that
did arithmetic in Roman numerals — and the rigour was never separable from the play. That is the
register this project aims for: serious engineering, done because the machine is interesting.

I left on principle, and I am building this on **hope rather than optimism**. Hope is the
decision to keep working on the better version of a thing while the current version is still
broken. Pushing a technical limit is the most concrete form of that I know: every measurement
that came back worse than expected is a small argument that the world is knowable, and that the
next version can be better than this one.

---

## How this project works

- **Measure, then ship.** Every shipped threshold is in `measured-bars.md` with its method and
  conditions — including the numbers we later retracted.
- **Injection-verify a guard.** A test that has never failed against a real defect is not a
  guard. Break it on purpose, watch it fail, restore it.
- **Truth tests, not agreement tests.** Comparing a new estimator against the incumbent measures
  agreement and cannot rank them. Construct a case where truth is known.
- **Refuse loudly.** A verb that reports success while the vehicle does nothing is the failure
  mode that ends competition runs.
- **One truth, two copies is the bug.** When two places state the same constant, make one read
  the other — or have a test compare them.
- **A missing low-level feature is a pull request, not a host workaround.**

---

## Authors

Two people. One writes the software; the other writes the firmware and builds the board. There
is no third category, and nothing here is owned by an institution.

<div>
  <img src="https://avatars.githubusercontent.com/u/132839265?v=4" width="180" height="180" align="left" alt="Muhammad Fahim Faisal"/>
  <strong>Muhammad Fahim Faisal</strong> — author<br>
  Autonomy: perception, localization, control integration, the mission language, the earlier
  simulator (kept at the tag `last-with-pixhawk-and-sim`), and this repository.<br><br>
  Previously engineering team lead for the RoboSub 2026 campaign, AI &amp; Machine Vision sub-team
  lead (2025), and a junior member of that team from 2024 — the year after the programme's
  2nd place at RoboSub 2023, which predates him. His vision stack flew at
  <strong>RoboSub 2025 (8th of 58)</strong>, and the campaign he led placed
  <strong>RoboSub 2026 (8th of 58)</strong> on 53&nbsp;% more points.<br><br>
  <em>"Machines that have to work when nobody is watching."</em><br><br>
  <a href="https://fh1m.github.io/">fh1m.github.io</a> ·
  <a href="https://github.com/fh1m">@fh1m</a> ·
  <a href="mailto:fh1m.dev@gmail.com">fh1m.dev@gmail.com</a>
</div>
<br clear="both">

---

<div>
  <img src="https://avatars.githubusercontent.com/u/181973271?v=4" width="180" height="180" align="right" alt="Rakibul Islam"/>
  <div align="right">
  <strong>Rakibul Islam</strong> — firmware and hardware lead<br>
  The <strong>SROT</strong> control board and its firmware <strong>Hengla</strong> — an ESP32
  running a 500 Hz flight loop beside an RP2350 that speaks bidirectional DShot. Also
  <strong>Bondor</strong>, the desktop ground station, and the ESC flashing tool. Each lives in
  his own repository, under his own authorship.<br><br>
  Arati does not vendor any of it. It talks across a documented wire protocol, and every change
  we need there is a pull request.<br><br>
  <a href="https://github.com/RakibulIslam1/srot-control-board">srot-control-board</a> ·
  <a href="https://github.com/RakibulIslam1/srot-ground-station">srot-ground-station</a> ·
  <a href="https://github.com/Compasless/srot_power_subsystem">srot_power_subsystem</a> ·
  <a href="https://github.com/RakibulIslam1">@RakibulIslam1</a>
  </div>
</div>
<br clear="both">

### The author, in his own log

Muhammad Fahim Faisal is a systems engineer in Dhaka, Bangladesh, working across robotics,
computer vision, embedded systems and control. The through-line of his
[log](https://fh1m.github.io/log/) is one question, asked since the first machine: *what is
actually happening underneath, and can I rebuild it from first principles?*

| year | phase | what it taught, in his words |
|---|---|---|
| 2022 | the first machine | machine learning from tutorials — *"loss went down"* without understanding why; the practice that stuck was to *"take the opaque thing apart and rebuild it from first principles"* |
| 2023 | experiments as apprenticeship | small vision projects, the comma.ai calibration challenge — calibration as *"the unglamorous core of any camera system"* |
| 2024 | learning the machine from inside | joins the AUV programme's AI and machine-vision sub-team: *"perception is a pipeline with budgets, not a model with an accuracy number"* |
| 2025 | from sub-team to engineering lead | *"engineering leadership is mostly making dependencies visible"* |
| 2026 | the stack becomes the product | ROS 2 control, the simulator, the test tooling: *"a vehicle is only as good as the tooling around it"* — then leaves on principle, and keeps building |

He thinks in five layers, from mission intent at the top, through control loops and
estimation, drivers and real-time scheduling, the boards and sensors, down to the water itself —
and works in one loop: **build, observe, fail, understand, rebuild.** Before this, rockets
(a hybrid rocket engine test with AERD) and the Mongol Tori team; the influences he names are George
Hotz, Andrej Karpathy and the comma.ai calibration mindset — and, above all of them, Claude
Shannon.

> *"The machine is still being built."* — the last line of his log, and the status of this
> repository

### History

Arati began as the autonomy software for an autonomous underwater vehicle programme at BRAC
University. The author joined that programme in 2024 — after its **2nd place at RoboSub 2023**,
which is the team's result and not this software's — and the vision stack he led flew at
**RoboSub 2025 (8th of 58, 4 083 points)**; the 2026 campaign he led as engineering lead
placed **RoboSub 2026 (8th of 58, 6 234 points)** on the same programme's vehicle — both read
from RoboNation's published score sheets into [`docs/data/robosub.json`](docs/data/robosub.json)
by `tools/site/robosub_record.py`, never typed from memory. In September 2026 the author left the university, on principle,
and Arati continues independently. The vehicles, the team name and the university's materials
remain with the university and are referred to here only in the past tense, as history. What
lives in this repository is the software and its measurements.

Full authorship: [AUTHORS.md](AUTHORS.md).

---

## Further reading

The resources below are the ones we would hand someone who wanted to understand this vehicle
from first principles. Every link was fetched and checked; where a host blocks automated
fetching, that is noted rather than hidden.

<details>
<summary><b>Control loops, PID and why 500 Hz matters</b></summary>

| | |
|---|---|
| [Understanding PID Control](https://www.mathworks.com/videos/series/understanding-pid-control.html) — MathWorks, 7-part video series | the plainest walk from "what is a PID controller" to anti-windup and tuning |
| [Control Bootcamp](https://www.youtube.com/playlist?list=PLMrJAkhIeNNR20Mz-VpzgfQs5zrYi085m) — Steve Brunton, U. Washington | state space, observers and Kalman filters from scratch |
| [Control System Lectures](https://www.youtube.com/user/ControlLectures) — Brian Douglas | the standard second stop: root locus, frequency response, state space |
| [*Feedback Systems*](https://www.cds.caltech.edu/~murray/books/AM08/pdf/am08-complete_22Feb09.pdf) — Åström & Murray (free PDF, 1st ed.) | the textbook, if you want the maths under all of the above |
| [PID Without a PhD](http://www.wescottdesign.com/articles/Sampling/pidwophd.html) — Tim Wescott | the practical embedded version, written for people shipping firmware |

</details>

<details>
<summary><b>State estimation — where the vehicle thinks it is</b></summary>

| | |
|---|---|
| [How a Kalman Filter Works, in Pictures](https://www.bzarg.com/p/how-a-kalman-filter-works-in-pictures/) — Tim Babb | start here; intuition before algebra |
| [Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508) — Joan Solà | the reference everyone implementing orientation estimation ends up reading |
| [The Invariant Extended Kalman Filter as a Stable Observer](https://arxiv.org/abs/1410.1465) — Barrau & Bonnabel | why our filter is *right-invariant* rather than a textbook EKF |
| [Contact-Aided Invariant EKF](https://arxiv.org/abs/1904.09251) — Hartley, Ghaffari, Eustice & Grizzle | the InEKF applied to a real legged robot, with the derivations spelled out |

</details>

<details>
<summary><b>Optical flow — the DVL we could not buy</b></summary>

| | |
|---|---|
| [An Iterative Image Registration Technique…](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/lucas_bruce_d_1981_2/lucas_bruce_d_1981_2.pdf) — Lucas & Kanade, IJCAI 1981 | the original sparse optical-flow algorithm |
| [Pyramidal Implementation of the Lucas Kanade Feature Tracker](https://robots.stanford.edu/cs223b04/algo_tracking.pdf) — Bouguet, Intel | what OpenCV's `calcOpticalFlowPyrLK` actually implements |
| [Good Features to Track](https://users.cs.duke.edu/~tomasi/papers/shi/TR_93-1399_Cornell.pdf) — Shi & Tomasi, 1993 | which pixels are worth tracking over a pool floor |
| [OpenCV: Optical Flow](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html) — OpenCV docs | the practical API entry point |
| [Visual Odometry, Part I](https://rpg.ifi.uzh.ch/docs/VO_Part_I_Scaramuzza.pdf) — Scaramuzza & Fraundorfer, IEEE RAM 2011 | the tutorial that frames the whole problem, drift included |

</details>

<details>
<summary><b>Detection, and running a network on a chip that only does that</b></summary>

| | |
|---|---|
| [You Only Look Once](https://arxiv.org/abs/1506.02640) — Redmon, Divvala, Girshick & Farhadi | the single-shot idea the whole YOLO family came from |
| [Ultralytics YOLO11 docs](https://docs.ultralytics.com/models/yolo11/) | the model family we train and export |
| [hailo-apps](https://github.com/hailo-ai/hailo-apps) — Hailo AI | the maintained pipelines for Pi 5 + Hailo-8 |
| [hailo-rpi5-examples](https://github.com/hailo-ai/hailo-rpi5-examples) — Hailo AI | older, but documents the Pi-specific pipeline pattern in more depth |
| [AI HATs](https://www.raspberrypi.com/documentation/accessories/ai-hat-plus.html) — Raspberry Pi | the hardware this runs on, from the people who made it |

</details>

<details>
<summary><b>Underwater optics — why land vision does not survive the swim</b></summary>

| | |
|---|---|
| [A Revised Underwater Image Formation Model](https://openaccess.thecvf.com/content_cvpr_2018/html/Akkaynak_A_Revised_Underwater_CVPR_2018_paper.html) — Akkaynak & Treibitz, CVPR 2018 | why the atmospheric haze model is simply wrong underwater |
| [Sea-thru](https://openaccess.thecvf.com/content_CVPR_2019/html/Akkaynak_Sea-Thru_A_Method_for_Removing_Water_From_Underwater_Images_CVPR_2019_paper.html) — Akkaynak & Treibitz, CVPR 2019 | the physically grounded way to take the water back out |
| [Flat Refractive Geometry](https://csms.haifa.ac.il/profiles/tTreibitz/webfiles/flat_refractive_geometry.pdf) — Treibitz, Schechner & Singh | what a flat port does to your camera model — the 63.8° → 46.7° story, which is Snell's law until a pool checks it |

</details>

<details>
<summary><b>The wire, the motors and the board</b></summary>

| | |
|---|---|
| [MAVLink serialization](https://mavlink.io/en/guide/serialization.html) | the frame format, including the v2 payload truncation our 44-byte frame relies on |
| [MAVLink common message set](https://mavlink.io/en/messages/common.html) · [common.xml](https://github.com/mavlink/mavlink/blob/master/message_definitions/v1.0/common.xml) | `COMMAND_LONG`, `MANUAL_CONTROL`, and every message we decode |
| [DShot — and bidirectional DShot](https://brushlesswhoop.com/dshot-and-bidirectional-dshot/) — Brushless Whoop | how a motor command becomes a signal, and how RPM comes back |
| [Bidirectional DShot and RPM filter](https://github.com/betaflight/betaflight/wiki/Bidirectional-DSHOT-and-RPM-Filter) — Betaflight wiki · [DShot RPM filtering](https://betaflight.com/docs/wiki/guides/current/DSHOT-RPM-Filtering) | the practical side, from the people who shipped it first |
| [FreeRTOS on ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/freertos_idf.html) · [ESP32 Technical Reference Manual](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf) — Espressif | how you pin a 500 Hz loop to one core and keep everything else off it |

</details>

<details>
<summary><b>The instrument we do not have, and the competition</b></summary>

| | |
|---|---|
| [Nortek DVL1000-300m](https://www.nortekgroup.com/products/dvl-1000-300m) | a survey-grade DVL's specification — ±0.1 % — against our camera's worst 3.6 % in air |
| [Teledyne Tasman DVL](https://www.teledynemarine.com/en-us/products/SiteAssets/RD%20Instruments/Tasman_DVL.pdf) · [PathFinder DVL Guide](https://www.teledynemarine.com/en-us/resources/Documents/Brand%20Support/RD%20INSTRUMENTS/Technical%20Resources/Manuals%20and%20Guides/Pathfinder/PathFinder%20DVL%20Guide_Apr22.pdf) | bottom tracking and the Janus beam geometry, explained by the manufacturer |
| [RoboSub](https://robosub.org/) · [2026 programme](https://robosub.org/programs/2026/) · [Team Handbook](https://robonation.org/app/uploads/sites/4/2026/07/RoboSub-2026_Team-Handbook_20260711-compressed.pdf) | the competition these tasks come from |

</details>

<details>
<summary><b>ROS 2, if it is new to you</b></summary>

| | |
|---|---|
| [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/index.html) | the distribution the vehicle runs |
| [Topics](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Topics.html) · [Actions](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Actions.html) · [Quality of Service](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html) | the three concepts this codebase actually uses |

</details>

<sub>Checked 2026-09-21. Two Teledyne/Nortek pages and the YouTube links are served behind bot
protection that blocks automated fetching; those were confirmed by status code and independent
search rather than by reading the page.</sub>

---

## Contributing

This is a two-person project that would be better with more people in it. The useful shapes of
help, in order:

1. **Run it and tell us what broke.** The vision pipeline runs on recorded footage with no
   hardware. A reproducible failure is worth more than a feature.
2. **Attack a measurement.** Every number in `measured-bars.md` names its method. If the method
   is wrong, that is the most valuable bug you can file — several entries in the ledger exist
   because someone did exactly that.
3. **Add a verb, a mission, or a test.** Adding a verb is [two edits](#adding-a-verb-is-two-edits).
4. **Improve the docs you had to read twice.** If a page confused you, it is wrong.

Before a pull request, with ROS sourced and the workspace built (`./build_arati.sh`, then
`source install/setup.bash`), `python3 -m pytest -q src/*/test test` should stay green, and anything that
ships a constant needs a row in `measured-bars.md` saying how it was measured.

**Warning: Do not send us firmware.** The board, its firmware and the ground station live in
[their own repositories](#four-repositories-one-wire) and belong to the firmware team. Ask there,
with evidence — that is what we do.

## Citing this

```bibtex
@software{faisal_arati,
  author  = {Faisal, Muhammad Fahim and Islam, Rakibul},
  title   = {Arati: an autonomy stack for autonomous underwater vehicles},
  year    = {2026},
  url     = {https://github.com/Compasless/arati_ws}
}
```

## Licence

MIT — see [LICENSE](LICENSE). The hull renders, the measurements and the documentation are part
of the same repository and the same licence.

---

<div align="center">

**[The site](https://compasless.github.io/arati_ws/)** · **[The Shift](https://compasless.github.io/arati_ws/the-shift.html)** · **[Capability map](https://compasless.github.io/arati_ws/capability-map.html)**

<sub>The current platform, this stack on the SROT board and Kutum in the Arati hull, has been in water: 3 recorded days and 12 untethered autonomous runs, the latest on 2026-12-18 (W-ARATI-SAUVC-VIDEO); autonomous, untethered missions and the whole board move set on the board's depth and heading; no vision, no localization and no position control has run in water; its predecessors have (<a href="docs/evidence/lineage.md">lineage</a>). Every number above says where it was taken.</sub>

</div>
