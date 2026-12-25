# Operator tooling — Foxglove, rosbag record/replay, scorecards

> **What this is:** pool-day debugging + practice quality-of-life. **Everything here is
> off the live mission path** — no node in `auv_manager_node` / `motion_vision/` /
> detector / camera / tracker / missions is touched. Foxglove and rosbag are opt-in;
> the scorecard already ran (this just gives it a home). Nothing here can slow or
> perturb a mission unless you explicitly turn it on.

One idea unifies all three: **one folder per pool session holds everything for a run.**
`ARATI_RUN_DIR` (default `~/arati_runs`) is where scorecards land and where
`pool_record.sh` writes bags — so after a session you grab one directory and have the
telemetry, the bag, and the per-verb scorecard together.

---

## 0. The per-run debug workflow (start here) — tested on-device 2026-07-10

Every run becomes fully reviewable: **live** in Foxglove while it happens, and **offline**
from one folder afterwards (MCAP bag + scorecard + node logs + `software.txt`). One helper —
`tools/pool/pool_session.sh` — pins that folder so you don't hand-juggle env vars, and writes
which software ran into `software.txt`: the Kutum release's `release.json`, or the commit
and whether it was dirty. A result is evidence only for the code that produced it.

**Pin the run folder in EVERY terminal** (same label = same folder):
```bash
cd ~/Ros_workspaces/arati_ws && source install/setup.bash
source tools/pool/pool_session.sh gate_am     # exports ARATI_RUN_DIR + ROS_LOG_DIR
```

**Terminal 1 — preflight + vehicle + telemetry + live viz** (the launch file is the
`ros2 run arati_manager start` equivalent that *also* wires vision + Foxglove; the same
`-p` params become `arg:=`, and an empty `mav_device` finds the board):
```bash
ros2 run arati_manager bringup_check  # graded preflight; fix any FAIL first
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true
```
> Prefer your existing `ros2 run arati_manager start …`? It has no Foxglove arg — start
> the bridge yourself in a spare terminal:
> `ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765 -p use_compression:=true -p include_hidden:=true`

**Terminal 2 — record the run** (MCAP, into the pinned folder):
```bash
tools/pool/pool_record.sh record gate_am         # Ctrl-C to stop + finalize the bag
```

**Terminal 3 — drive it** (mission OR CLI — scorecard auto-writes into the folder):
```bash
ros2 run arati_planner mission sauvc_qualification
#   or hand-fly:  ros2 run arati_planner arati arm ; ... ; arati disarm
```

**Topside laptop — watch live:** open `http://kutum.local:8000/` in any browser. Batighor
serves Lichtblick already connected to `ws://<the same host>:8765` and opened on
the console, `src/arati_batighor/layouts/batighor.json`: the status strip and a tab for every
view. `/?layout=board_health` opens one view alone.

**After the run — one folder has everything:**
```bash
tools/pool/pool_record.sh list                   # bags + recent scorecards
ls ~/arati_runs/gate_am/                      # bag_gate_am_<ts>/  <mission>_<ts>.json  logs/
```

**Offline replay-to-tune (bench, no pool time):**
```bash
source tools/pool/pool_session.sh gate_am
tools/pool/pool_record.sh replay ~/arati_runs/gate_am/bag_gate_am_<ts>
# other terminal: ros2 run arati_vision vision_display   (or drag the .mcap into Foxglove)
# then: ros2 param set /arati_detector_forward conf 0.45  and watch the effect
```

Sections 1–3 below detail each piece.

---

## 1. Batighor and Foxglove — live telemetry (`batighor:=true`)

BumblebeeAS's `controlkitv3` is Foxglove-based; the borrowable idea is **Foxglove
itself**, not their code. `foxglove_bridge` is a stock ROS 2 package — a C++
WebSocket server that auto-exposes every topic. Our vision topics are standard
`vision_msgs/Detection2DArray` + `sensor_msgs/Image`, which Foxglove renders natively
(2D boxes over the image); `/arati/state` (custom `AratiState`) shows in the
Raw-Messages panel; `/arati/move` action feedback (`err_x_px`/`err_y_px`) plots live.

The **Diagnostics** panel reads `/diagnostics`: the manager's health board, one row per
subsystem with its evidence, once a second. A subsystem that is not reporting shows as
stale, not as healthy. The same topic is in every recorded bag, so a run can be read
afterwards subsystem by subsystem.

**Install (once, on the Pi — ROS 2 Jazzy):**
```bash
sudo apt install ros-jazzy-foxglove-bridge ros-jazzy-rosbag2-storage-mcap
```
Both are declared as `exec_depend` in `arati_manager/package.xml`, so on a fresh
image `rosdep install --from-paths src` restores them — you only run the apt line
by hand if rosdep isn't set up. (`foxglove_bridge` = live telemetry;
`rosbag2_storage_mcap` = the MCAP bag format `pool_record.sh` writes, §2.)

**Run (opt-in launch arg, off by default):**
```bash
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true
# custom ports: batighor_port:=8001 foxglove_port:=8766
```
Then open **`http://kutum.local:8000/`** in any browser: `arati_batighor` serves the
Lichtblick web app (the pinned build in `LICHTBLICK.json`, installed once with
`ros2 run arati_batighor fetch`, which checks its hash), connected to the bridge and opened
on `src/arati_batighor/layouts/arati_layout.json`, so the whole team sees the same view.
A desktop app connects the same way: *Open connection → Foxglove WebSocket →*
`ws://kutum.local:8765`.
The bridge is launched with `include_hidden:=true` so the `/arati/move/_action/feedback`
plot (err_x_px/err_y_px) isn't silently empty. **The layout is a starting point** — its
panel-config schema is Foxglove-version-sensitive; if a panel loads blank, add it manually
(Image → `/arati/vision/forward/stream/compressed` with the annotations topic ticked, Plot →
the `_action/feedback` err fields) and re-save the JSON.

**The video is the camera's own JPEG.** Each camera already compresses every frame on the
USB wire; `camera_node` republishes those bytes unchanged, so Kutum never encodes a frame for
an operator and a viewer costs a message (0.062 ms a frame, `measured-bars` 84). The boxes are
drawn by the browser: Batighor's `overlay` node turns detections, track ids and the lock into
`foxglove_msgs/ImageAnnotations` on `<cam>/annotations`.

| topic | rate | for |
|---|---|---|
| `/arati/vision/<cam>/stream/compressed` | the camera's, capped at `stream_rate_hz` (30) | the tether: `arati_layout`, `bins_downward` |
| `/arati/vision/<cam>/preview/compressed` | `preview_rate_hz` (5) | a weak link: `/?layout=weak_link`, about 1.7 Mbit/s a camera at 640x360 |
| `/arati/vision/<cam>/annotations` | one per detector frame | drawn over either |

Pick by link, in the address: `http://kutum.local:8000/` on the tether,
`http://kutum.local:8000/?layout=weak_link` on anything slower. A topic nobody watches is
never built. `image_debug` (boxes burned in on Kutum) remains for a recorder that wants them.

### Gate A — prove FPS is unperturbed (mandatory before trusting it in-water)

Arati is **FPS-coupled** (the vision loop freshness-decays the translational command by
frame age). `foxglove_bridge` viewing raw images from two cameras over FathomX is real
tether bandwidth + serialization on the Pi — the classic "new bottleneck." So:

```bash
# baseline (bridge OFF):
ros2 topic hz /arati/vision/forward/detections
# repeat with batighor:=true AND an operator viewing images in Lichtblick.
# Detection Hz must be essentially unchanged.
```
Mitigations, in order: the bridge already sets `use_compression:=true`; **view one
camera at a time**; view `stream/compressed` (the camera's JPEG, 41 KB) or `preview`, never
`image_raw` (691 KB of pixels a frame); if Hz still drops,
un-check the image panels and keep only `detections` / `state` / `move` feedback — still
very useful, near-zero cost.

### Gate B — prove the OFFLINE path this week, not on run day

A team abroad on venue Wi-Fi cannot depend on a cloud login. We resolved this by
standardizing on **Lichtblick** (the offline-safe fork — see §4), which has no account
wall at all. **Still prove it before run day**, on the actual competition laptop: connect
to `ws://kutum.local:8765` with **internet OFF** and confirm it connects and the layout
loads. (If you instead use the official Foxglove desktop app, this gate is where its
login prompt would bite you — hence the Lichtblick choice.)

---

## 2. rosbag record / replay — `tools/pool/pool_record.sh`

`ros2 bag record` is built into Humble (zero code). The helper wraps it with a **topic
allowlist** (keeps bags small — off the raw-image firehose) and the shared run tree.
**Payoff for scarce pool time:** record every run, then replay it **offline, dry** to
tune detection conf / gains / mission timings without being in the water. The helper
records **MCAP** (`-s mcap`), Foxglove's native format — so you can either drag the
`.mcap` straight into the Foxglove desktop app (schemas travel with the bag, so the
custom `AratiState` renders), or `replay` it into a live `foxglove_bridge`; a recorded
run reviews exactly like a live one.

```bash
tools/pool/pool_record.sh record gate_run        # debug allowlist → ~/arati_runs/bag_gate_run_<ts>
tools/pool/pool_record.sh record --full gate_run  # + raw image_raw/camera_info (BIG; only if needed)
tools/pool/pool_record.sh replay ~/arati_runs/bag_gate_run_20260710_141530
tools/pool/pool_record.sh list                    # runs + sizes + recent scorecards
```
Default allowlist: `state`, `imu_rates`, `move` action feedback/status, and per-camera
`detections` / `tracks` / `image_debug` / `distance`. Ctrl-C stops and
finalizes the bag. Override the parent dir with `ARATI_RUN_DIR`.

**Replay-to-tune loop:** `replay` a bag → run `vision_display` or Foxglove against it →
`ros2 param set /arati_detector_forward conf 0.45` (or the settings in Batighor's **Detectors**
panel, closed while a mission runs) and watch the effect — all on the
bench, no pool. (The control loop needs the manager+MAVLink; **detection/vision tuning**
is what replays cleanly.)

### The blackbox: one mission, recorded alone, with a verdict

Opt-in per mission (owner, 2026-12-18): `mission NAME --blackbox`, or the name on a line of
`~/arati/deck/blackbox` for every run of it. `arati_planner/blackbox.py` starts a recorder
before the runner connects (a refused preflight is recorded too) and stops it after the
disarm, with SIGINT so the MCAP closes with its index. It records what `arati-up`'s bag
records: every topic, zstd, raw images left out (`RECORD_ARGS`; a test holds it equal to
`kutum/stack.sh`).

```
<run dir>/blackbox/<mission>-<YYYYmmdd-HHMMSS>/
    bag/           every topic, zstd MCAP
    verdict.json   outcome (ok | failed | aborted | no-disarm), exit code, the failure, duration, code
```

`tools/pool/blackbox.py` lists them; `show latest` prints the verdict and then the run in
order: each change of armed or mode, every warning and error on `/rosout`, the runner's own
lines. First read on the bench, 2026-12-18: a refused arm, the SURFACE fallback and its 60 s
wait were all there, in order. Deeper questions go to the bag (the `bag-dataframe` skill,
Lichtblick).

---

## 3. Mission scorecards — dedicated folder + traceability

Already emitted by `mission.py` on every exit (success, exception, or Ctrl-C) via
`AratiMission.log_scoreboard`. What changed: it now writes into **`ARATI_RUN_DIR`**
(default `~/arati_runs`) as `<mission>_<ts>.json` instead of littering the CWD, and the
JSON carries `mission`, ISO `timestamp`, and best-effort `git_sha` (which code ran this
run) alongside `total_s` / `success_count` / `fail_count` / per-verb `phases`. No mission
code changes — the runner passes the mission name it already knows.

```bash
ros2 run arati_planner mission sauvc_qualification   # → ~/arati_runs/sauvc_qualification_<ts>.json
# put a whole session in one place:
ARATI_RUN_DIR=~/arati_runs/2026-champs ros2 run arati_planner mission sauvc_qualification
```
`git_sha` is best-effort (2 s timeout, returns `''` if git/the repo is unavailable) — it
never raises on pool day.

### Unified per-run logs (both terminals, zero code)

rclpy/rcl already writes a per-process log tree; point it at the run folder so the
**manager** terminal (`[STATE]`/`[BOARD]` (Hengla's own STATUSTEXT)/`[RC ]`/`[ACT]` telemetry) **and** the mission
terminal both land in one place — more complete than an in-process tee (which would only
see the mission terminal). `tools/pool/pool_session.sh` sets both `ARATI_RUN_DIR` and
`ROS_LOG_DIR` for you; **source it (same label) in every terminal**:

```bash
source tools/pool/pool_session.sh 2026-champs     # → ARATI_RUN_DIR=~/arati_runs/2026-champs, ROS_LOG_DIR=.../logs
# terminal 1:
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true 2>&1 | tee $ARATI_RUN_DIR/manager_console.log
# terminal 2 (same `source pool_session.sh 2026-champs`):
ros2 run arati_planner mission sauvc_qualification  2>&1 | tee $ARATI_RUN_DIR/mission_console.log
```
Now `~/arati_runs/2026-champs/` holds the bag, the scorecard, the rcl logs, and both
console tees for that session. The `tee` is optional (rcl logs already persist); it just
gives you the exact colored terminal output too. (Manual equivalent, no helper:
`export ARATI_RUN_DIR=~/arati_runs/2026-champs; export ROS_LOG_DIR=$ARATI_RUN_DIR/logs`.)

---

## 4. Ground station (dev box) — the viewer + offline replay

> **How you reach the Pi at all** (the mosh + tmux terminal that a dropped tether cannot
> kill) is its own guide:
> [`remote-access.md`](../kutum/remote-access.md). This section is just the **viewer**.

The Pi runs the **bridge** (server); the dev box / operator laptop runs the **viewer**
(client) and **replays bags**. The viewer we standardized on is **Lichtblick** — BMW's
MPL-2.0 open-source fork of Foxglove Studio — chosen over the official Foxglove desktop app
precisely because it has **no account / no login wall** and is guaranteed to work fully
offline at the venue (Gate B). It loads the same layout and speaks the same
Foxglove-WebSocket protocol as the bridge.

**Dev-box install (once)** — all three, verified on the `auv-ros2` distrobox 2026-07-10:
```bash
# viewer (offline-safe): latest .deb from github.com/lichtblick-suite/lichtblick/releases
sudo apt install -y /path/to/lichtblick-<ver>-linux-amd64.deb   # provides `lichtblick`
# bridge (attach the viewer to a LOCAL replay for dry practice):
sudo apt install -y ros-humble-foxglove-bridge
# MCAP storage plugin -- REQUIRED for `pool_record.sh replay` / `ros2 bag play` here.
# Stock Humble desktop only has sqlite3, so without this an MCAP bag errors
# "invalid choice: 'mcap'". (The Pi gets it via package.xml; the dev box needs it too.)
sudo apt install -y ros-humble-rosbag2-storage-mcap
```

**Connect to the live AUV:** launch `lichtblick` → *Open connection → Foxglove WebSocket*
→ `ws://<pi-ip>:8765` (the Pi). Then *Layouts → Import* and pick
`src/arati_batighor/layouts/arati_layout.json`. This is pure WebSocket over the
tether/switch — it needs **no** matching `ROS_DOMAIN_ID` and **no** DDS discovery on the
dev box (that's why it's robust across the network).

> **Viewer-vs-bridge protocol version (real gotcha).** `foxglove_bridge` 3.4.x is the
> new Foxglove-SDK server and requires the WebSocket subprotocol **`foxglove.sdk.v1`**; the
> *classic* `foxglove.websocket.v1` gets a silent **HTTP 400 "handshake failed"**.
> **Lichtblick 1.27.0 speaks `foxglove.sdk.v1`** (verified — it negotiates and connects), so
> the standardized pairing is fine. But an **old** Foxglove Studio that only knows the
> classic token will fail to connect to this bridge — if a teammate's viewer won't connect,
> update it (or pin the bridge to a 0.7.x/`foxglove.websocket.v1` build). Diagnose from the
> bridge terminal: a good client logs a channel subscription; a version-mismatched one logs
> `Dropping client …: handshake failed`.

**Dry practice with NO AUV (a recorded run on the dev box):** the bridge runs here too, so
you can rehearse the whole Foxglove workflow against a real bag before pool day:
```bash
tools/pool/pool_record.sh replay ~/arati_runs/bag_<run>_<ts>      # terminal 1
ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765   # terminal 2
# then Lichtblick → ws://localhost:8765
```

**Pull a run off the Pi and replay it offline** (the highest-ROI loop — tune detection
without the pool). Bags live in `~/arati_runs` on the Pi; copy the whole run folder
so the bag, scorecard, and logs come together:
```bash
rsync -av fh1m@kutum.local:~/arati_runs/  ~/arati_runs/     # or scp -r
# replay locally (needs the MCAP plugin above + arati_interfaces built here):
tools/pool/pool_record.sh replay ~/arati_runs/bag_gate_run_<ts>
# then Lichtblick → ws://localhost:8765 sees the replayed topics.
```
**Two distinct replay paths — don't conflate them:**
- **`pool_record.sh replay` / `ros2 bag play`** re-publishes the bag onto live ROS topics →
  needs `ros-humble-rosbag2-storage-mcap` **and** `arati_interfaces` built. Use it when you
  also want `vision_display` or live `ros2 param set` against the replayed stream.
- **Open the `.mcap` file directly in Lichtblick** (*Open local file*) → needs **no ROS, no
  plugin, no `arati_interfaces`** (MCAP carries the schemas, so `AratiState` still renders).
  Best on a bare laptop.

> **Note — the dev box is a distrobox** (`auv-ros2`, Ubuntu 22.04, ROS Humble). Lichtblick
> is a GUI app; it launches fine with the container's `DISPLAY`/Wayland passthrough. If it
> won't open a window on the host, run it from the host instead — the connection is just a
> WebSocket, so where the viewer runs doesn't matter as long as it can reach the Pi's IP.

---

## Recording and reading runs: what we use, and what we looked at (2026-12-18)

**For training, choose `training` in the Recording tab**: every camera's own picture 5 times a second with all the vehicle felt and did, an eighth of `everything`
(12 MB/s in the simulator, which slowed the floor reader beside it to a third of a second). `training/from_run.py` turns it, or any other bag, into pictures.

**Recording is rosbag2, nothing else.** Jazzy's recorder on Kutum already has what was asked
for, so nothing was added: MCAP storage presets (`zstd_fast` for the session bag and the
blackbox; `zstd_small`, `fastwrite`, `none` from the Recording tab), `--exclude-topic-types`
to drop raw `Image` while the JPEG streams stay, `--max-bag-duration`/`--max-bag-size` and the
`~/split_bagfile` service to split, and `--snapshot-mode` with `--max-cache-size`, a ring
buffer in memory written only when `~/snapshot` is called. Measured on the bench: every topic
(41) at 14 to 19 KB/s, the board's raw link log (`*.tlog`) another 12 KB/s.

| tool | what it does | here |
|---|---|---|
| rosbag2 MCAP presets | zstd chunks, written by the recorder itself | **used**: `arati-up`, blackbox, Recording tab |
| rosbag2 snapshot mode | keep the last N MB in memory, write on demand | **not yet**: the session bag already holds the seconds before any mission; a pre-roll matters only for a blackbox run outside the stack |
| `mcap` CLI (`info`, `doctor`, `recover`, `filter`) | inspect, repair a bag cut by a power loss, cut a time window | **use by hand** (a recorder killed without SIGINT leaves no index: `mcap recover`) |
| `tools/pool/blackbox.py` | a run's verdict and its timeline | **ours**, first read 2026-12-18 |
| `bag-dataframe` skill (RosBag Resurrector, polars) | a topic as a table: counts, durations, fractions | **used** for table questions over a bag |
| bagel (MCP) | find events, cut windows, export to Rerun, PlotJuggler, Lichtblick | **used** for triage |
| Lichtblick desktop | the same panels on a recorded file as on the live vehicle | **used** |
| bagwatch (MIT, pure Python) | flags sensor freezes, stalls, clock drift; reads a bag with no footer | **worth trying** on the first water bag: it asks the questions we ask by hand |
| clockdoctor | timing of every channel, HTML report | **worth trying** for the rate questions in measured-bars |

Rejected: a second recorder framework or a database of runs. A run folder of MCAP plus a
`verdict.json` is what every tool above reads, and what can be handed to anyone, an agent
included, without a server. Sources: the rosbag2 Jazzy README and `rosbag2_storage_mcap`
README (presets, snapshot, split services); the Open Robotics Discourse threads for bagwatch,
RosBag Resurrector, bagel and clockdoctor.

## What we deliberately did NOT add

The rest of BumblebeeAS's robustness is a **metric-world paradigm** (`frames`
compile-time TF types, PnP `pose_estimator`, pose-clustering `filters`, UKF fusing
DVL+IMU+FOG). Arati is **pixel-native** by design and achieves target stability by other
means we already ship (OC-SORT + Kalman coast, `detected()` hysteresis,
`align_stable_frames`, freshness-decay, the mid-hold station-keep). Porting the metric
stack days before competition is a rewrite, not an add — recorded as a post-competition
R&D note. An inference-time image-enhancement node was also rejected: our YOLO11 models
were trained on raw frames, so a filter creates train/serve skew and *degrades* detection
— the right lever for murky water is conf tuning / a pool-frame fine-tune, not a filter.
Scouting detail lives in the plan; do not revisit these mid-competition.
