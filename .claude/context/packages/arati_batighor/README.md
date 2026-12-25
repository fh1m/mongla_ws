# arati_batighor — the lighthouse

**[`src/arati_batighor`](../../../../src/arati_batighor)**

Batighor (বাতিঘর) is a lighthouse: it watches the water and guides the vessel home. This
package is the operator center. Today it does two things: any browser that opens
`http://kutum.local:8000/` gets Lichtblick, the open-source fork of Foxglove Studio,
already connected to the vehicle's `foxglove_bridge` and opened on our layout. Nothing is
installed on a laptop, and a second operator costs Kutum only the bytes, because the app
renders in the browser; and it shows the cameras as they were sent, with what the vehicle
sees drawn over them.

```bash
ros2 run arati_batighor fetch      # once per machine: the pinned Lichtblick build, hash-checked
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true
# then open http://kutum.local:8000/            (our main layout)
#           http://kutum.local:8000/?layout=board_health
```

`kutum/setup.sh` runs `fetch` for you. On a bench with no board, the same center runs beside
any vision launch, cameras or recorded video:

```bash
ros2 launch arati_vision vision_dual.launch.py fwd_video:=/path/gate.mp4 dwn_video:=/path/bin.mp4
ros2 launch arati_batighor batighor.launch.py
```

`vision_dual` starts both detectors paused, as a mission expects: type your name on the **Drive** tab and choose a
camera to resume one, or add `paused:=false` for both.

To see every view filled with no board, run the whole stack against the test suite's fake
board with `bench_motion=True`: a bench tremor under the ZUPT's stillness bar, a healthy IMU at the board's
rate and both battery packs, so the rate, gyro and battery plots move. The tests use it at
rest, with none of that.

```bash
cd src/arati_manager/test && python3 -c "import fake_srot_board as f, time; \
  f.FakeSrotBoard(14555, bench_motion=True).start(); time.sleep(1e9)" &
ros2 launch arati_manager bringup.launch.py batighor:=true mav_device:=udpin:127.0.0.1:14555
```

To measure a camera, in air or in water, with the vision stack stopped (the calibration opens
the camera itself, at 1280x720):

```bash
ros2 launch arati_batighor calibrate.launch.py device_path:=/dev/arati_cam_downward applies_to:=pi_downward
# then open http://kutum.local:8000/?layout=calibrate
```

## How it is built

| piece | what it does |
|---|---|
| `LICHTBLICK.json` | the one Lichtblick version we serve: release URL and SHA-256. `fetch` refuses any other bytes |
| `fetch.py` | downloads (or takes `--from` a local tarball), checks the hash, leaves the source maps out (130 of 173 MB), and writes a gzip copy of every text asset |
| `serve.py` | a static server. `/` answers with a link to the app carrying `ds=foxglove-websocket`, the bridge address *as the browser reached Kutum* (tether or Wi-Fi alike), `workspace=arati` and the layout's name. Hashed assets are cached for good, `index.html` never. `/api/` answers the part of Lichtblick's workspace API the app reads, read only: our layouts as the organisation's, and our panels as its extensions. `/layouts/<name>.json` is the same layout as a file, for the desktop app. `/model/` serves the hull for the 3D scene from memory (`model.py`): a name is a key or it is not found. Lichtblick refuses a root path as a 3D layer's URL, so a layout keeps `/model/arati.urdf` and Kutum writes in the host the browser used; it folds that host into the layout's date, because Lichtblick replaces its copy only when the date differs, and a deck that reaches Kutum by another name would otherwise keep URLs on the old one A browser shows Kutum's copy of a layout until its operator rearranges it; then it keeps theirs, marked with a dot, until they choose Revert in the layout's menu. A layout changed on Kutum shows on a browser's second load: the app fetches the new copy after it has opened the one it holds. A browser's first visit opens the views full width: Lichtblick writes its settings sidebar open into a new profile's store on first load, so the page marks a profile with no store and closes that sidebar in the store just before the first visit's one reload; a sidebar an operator opened or closed is never touched |
| `panels.py`, `panels/` | our own Lichtblick panels, plain JavaScript with no build step, zipped into a `.foxe` as served. The release bundle names no API, so `panels.py` turns it on in the one line that does, and serve says `WARNING` and serves no panels if a new release moved that line. `panels/control` is the **Control Center** (the browser half of Drive): STOP/SURFACE/DISARM first and pinned to the top so no window size scrolls them away, always one row of three keys sized by the panel's width, each saying under its name what it does; then name, Request/Give/Release, Arm behind two ticks, any verb with its own fields (the list comes from `commands.py`) or typed whole on a `$` line in the `arati` CLI's grammar (`move_forward --duration 3`; Enter sends, the arrows recall, and a malformed line is refused in the panel with what is wrong, `arm` and the CLI's `head` among them, before `operate` checks it again), missions, and the log (the last 200 lines, latched as one message on `/arati/batighor/log_tail` so a late browser sees them, merged by time with every node's `/rosout` warnings and errors; a node that repeats itself, digits aside, keeps one line with a count `(x12)`, since the lock's "camera looks degraded" filled the whole card every second). The same code registers **Detectors**: the live camera and the detectors' settings with each detector's model registry offered for `active_model` (with the rest they needed 1042 px, and the Cockpit showed a third of it). `panels/instruments` is Arati's own gauges, one Lichtblick panel each from one table: **Vehicle** (armed, mode, a compass, a depth gauge and the numbers, all growing with the panel and centred in it, the board's own `/diagnostics` lines (link, leak, kill line, barometer, heading reference, safety latch) one word each with the sentence on hover, battery, the mission running by its beat, pilot, the flare order the board latched or `none latched`), **Vision** (each camera's lock ladder, the identity held, its authority as a bar, the model its detector runs and its epoch, the classes it emits beside the mission's filter (in red when the filter names a class the model never emits: `classesOf`), what it is seeing, and every perception stage lit when it runs and struck through when off, carrying the bringup switch that turns it on; the two cameras side by side once the panel is 440 px wide), **Navigation** (a north-up plan view of the filter's last two minutes of track with the prop fixes, aiding, motion, speed), **Thrust** (the demand sent to the board as centred bars 12 px tall, one bar per ESC the board reports, never a zero for an ESC it has not announced), **Link** (the line's use against capacity, drops, errors, and tables of the frames per second by message and the board's named channels), **Health** (every `/diagnostics` row but Kutum's, worst first) and **Kutum** (Kutum's own rows), **Map** (the pool from the course file, north up, shaped to the panel with its names 12 px at any size: outline, grid and scale, floor soundings, props solid when measured and dashed amber when a rulebook nominal, unplaced ones listed and never put at the origin, the `go_to` target at its tolerance, and Arati always on it: solid red with its sigma once the filter is anchored in the pool, hollow amber labelled "by its start" before that, placed by where it started on the course origin facing bearing 0, with an **At the start now** button to retake that), **Localization map** (the same pool read as the filter's: each prop fix with a line from where the filter was to where the fix put it, the filter's and the flow's velocity as two-second arrows, sigma, the flow's scale (`calibrated`, or why not, whole, where the flow view's state panel clips it), motion and input ages), **Intent** (the running verb's goal against where the vehicle is: depth, heading, distance to a point, worst-axis pixel error against the verb's own `err_px` or `tolerance_m`, or the board's own progress; whether the error closed over the last 3 s, with both numbers; and above them what stops it, from evidence only: no state, disarmed, an unhealthy barometer under a board verb, a lost or silent lock, a stale filter, a task past its deadline) and **Files** (the missions shelf the runner loads from and the deck, read only over `/files/`, `shelves.py`), **Track** (the flow path from `/arati/flow_path`: the track the downward camera and the board heading alone say the hull drove since it last armed, north up, with the distance from the start, the length driven, and any blind time and holes, and under it the board's velocity model from `/arati/board_velocity/status`: which source carries surge and sway (camera, the RPM model, the demand model, or none), its sigma, whether it is learnt, and a reversed thruster input in red; `not streaming` said in words for a board before firmware rev 21; in the Flow view), **Hold** (the last 20 s of the board's `CTRL_TRACE` scored against the water bars, from `/arati/hold_score`: depth sd, roll and pitch rms, thrust step sd, the heave output's share at 1 to 3 Hz and thruster reversals, each beside its bar and red past it, with the reversals per thruster; the same bars and code as `srot_replay.py --review` (`arati_control/hold_score.py`), and `no CTRL_TRACE` said in words rather than drawn as a passing zero; in the Thrust view), **Mission** (the mission by its beat, the task with its deadline and run budget counting down, the verb the manager runs with the fields it was given, and how each recent verb and task ended, refusals included). A control an instrument needs is built once above what it redraws, so a redraw never eats a click. A narrow panel wraps a long value instead of clipping it, and below 280 px the big numbers shrink. Each names only small topics, never an image or a detection stream, and redraws at most ten times a second. A new gauge is one entry in that table. `panels/calibrate` is a running calibration: the pose wanted and the one seen, blur, Max ERE against its bar, fx and the field of view, the solver's output, and the vehicle's saved calibrations with an apply button each. `panels/common.js` holds the helpers every panel shares (`el`, `num`, `mount`, `card`, the operator name), put above each panel as it is served. `test_panels.py` runs `node --check` on each panel as served, fails a panel that carries its own CSS or helpers, and fails an instrument that names a topic nothing publishes or a heavy one |
| `theme/batighor.css` | the site's look (`docs/assets/site.css`) on the operator's screen: its palette as `--mb-*` tokens, Zed Mono for every panel and Zed Sans for Lichtblick's own chrome, the font files served by Kutum from `/theme/fonts/` because the deck has no internet at the pool. `serve.py` links it into the app page, with Lichtblick's dark scheme as the default until an operator picks another, and the site's mark, the red diamond on its line (`theme/arati.svg`), as the tab icon and on the app menu button in place of Lichtblick's, with the tab named Batighor. A new panel takes the look by using the classes (`mb`, `section`, `row`, `kv`, `danger`...), with no CSS of its own; `test_panels.py` checks the tokens against the site's and that every font asked for is installed |
| `overlay.py` | what the vision stack sees, as `foxglove_msgs/ImageAnnotations` on `/arati/vision/<cam>/annotations`, with nothing left off and each thing saying what it is: every detection in its class's own colour (one per class, the same on every frame) with class, score and the one track following it (boxes and tracks pair one to one, best overlap first, so two boxes on one prop never both claim both tracks); a box below the detector's floor thin and faint with its class, score and `weak`; a track with nothing under it grey with `coasting` (the tracker predicting); every layer from the frame being drawn and no other, so a track or candidate from the frame before never sits beside a box; two lines of stats at the bottom left (camera, model, size; the detector's rate and how far its boxes are behind the frame; while the detector has said nothing for a second, as when it is paused until a mission asks, the overlay marks each frame itself on the camera's `camera_info` stamp and the second line says why, from the detector's own `paused` parameter (its parameter events, or one `get_parameters` call): `detector paused` while it waits for a mission, and in red capitals `DETECTOR SILENT ... NOT paused: stopped or stalled`, or `NO DETECTOR publishes ...` when no node publishes the camera's detections. So the Vision view, which shows a picture only with its annotations, still shows it, and a detector that died is never taken for one that waits); the contours a detector traced, the lock drawn thickest in its rung's colour (detection red, held amber, follow glass, anchor violet) with the identity it holds and its authority, and the anchor's matched features on the camera's pixels while they are fresh; and on `<cam>/flow_annotations` the flow node's tracked pairs, a segment from anchor to now, with their count just above the stats lines, clear of box labels pinned to the top edge; on `<cam>/floor_annotations` what the flow node read off the floor (`FloorRead`, from `arati_vision/flow/floor_read.py`): every grout line the tile grating puts on the picture, in pale glass, and the lane line's centreline in amber, with the tile spacing, the height it gives and the lane's angle and offset in words; and on `/arati/vision/calibration/annotations` a calibration's board corners, the cell its next pose belongs in and the point its fit is least sure of. The browser draws them over the camera's own JPEG. The overlay subscribes to a camera's streams only while a browser shows its annotations (`Watched`, polled twice a second), so no viewer costs the vehicle nothing. Once a second it also publishes `/arati/batighor/stages`: each perception stage of each camera (camera, detector, below floor, tracker, lock ladder, anchor (XFeat), contours, pose (PnP), overlay, and flow on the downward camera only), on while a node publishes its topic, with the bringup argument that turns it on (a test holds that bringup takes each one). Counted publishers, because the graph also lists a topic only a subscriber asked for. For the 3D scene, `/arati/demand` becomes `foxglove_msgs/SceneUpdate` on `/arati/batighor/scene` (`demand_scene`): one arrow from the body origin in `arati`, its length the demand's share of full force, and its words (`demand 72%`, `demand none`, `demand unknown` when the manager publishes NaN, as it does whenever the board owns the demand in AUTO) |
| `model.py` | the hull in the 3D scene. The site's CAD (`docs/assets/cad/hull.arti`, one copy, installed beside the layouts) becomes one binary STL per livery colour and a URDF whose link is `arati`, the body frame the localization publishes on `/tf`, with every measured thruster as a ring in its tunnel, read from `hull_geometry.yaml` itself (installed beside the hull), not from the allocator, which stays off the flight path until it is wired. Built and gzipped once at start, 0.15 s on Kutum, 4.2 MB of mesh sent as 1.4 MB. The CAD's glTF axes go to FRD as body = (z, -x, -y); `test_model.py` checks the extents (702 x 176 x 172 mm along x, y, z), the nose at +x and that the change is a rotation. The up sense rests on Onshape's Y-up export, as the site's viewer assumes; `hull_geometry.yaml` leaves signs to be checked against the vehicle |
| `chain.py` | the chain, photons to thrust, on `/arati/batighor/chain` twice a second, only while something subscribes to it (subscribed for good it cost 17 % of a Pi core with nobody looking): for each stage (each camera's frame, detections, tracks and lock, the demand, the board's IMU, the ESC rpm) the rate over 5 s and the age, seen minus stamp on the host wall clock, p50 and p95. The IMU's stamp is the board clock mapped to the host, so its age is latency above the fitted offset. A stage with no stamp (`esc_rpm`) has a rate and `--`, and what the board does not send at all (its loop jitter, the mixer's saturation, a camera trigger) is listed with the upstream ask that would produce it. One row in `stages()` per stage. **Frame to command** is its own row: each vision command is published on `/arati/command_frame` stamped with the capture time of the frame it acted on, and `x` is that frame's age at the instant the board driver sent it (`SrotFC.command_frame`), so the row's age and the plot under the table are frame-to-command, measured, not inferred from the demand's publish time. Empty until a vision verb commands. A camera's detect and track are idle, with the reason, while the overlay's caption on `<camera>/hud` says its detector is paused; silent with no fresh caption or any other state, they carry no reason and draw as the alarm (`idle_of`). The Chain instrument draws it as a diagram, two camera lanes meeting at frame-to-command and the board's half along the bottom, each box its rate and age, a silent stage red unless it has a reason, what the board does not send dashed with its ask, and the numbers under it. `test_chain.py` reads back a synthetic chain whose delays were chosen: 0.5 ms and 2 % on the meter, 5 ms through ROS |
| `views.py`, `layouts/` | every layout is generated from one table, `views.py` (`ros2 run arati_batighor views --write`); `test_views.py` fails when a committed layout is not what it generates, or when one was made by hand, and fails a topic the stack publishes that no view, panel or overlay layer shows, unless `NOT_SHOWN` in `views.py` names it with the reason (a command, a raw frame, a copy shown elsewhere). That scan reads the source; `test_every_topic_is_drawn.py` asks the same of a graph recorded on Kutum (`test/kutum_graph.txt`, every topic with a publisher), which also sees what a source scan cannot: a solver variant's topic (`target_pose_near`) and a topic one camera publishes that only the other camera's view drew. A camera added to `crew.CAMERAS` reaches every per-camera view, a sensor is one series in its aspect's view, an aspect is one function. Each aspect is its own layout in Lichtblick's layout menu: `arati_layout`, the cockpit, in three columns: both cameras with everything drawn over them, the column as wide as their 16:9 pictures; the Control Center at full height; Vehicle with the hull over Vision. `test_views.py` sizes every panel on the reference screen and fails a camera panel more than 15 % empty around the vehicle profiles' picture shape around its picture, a Control Center under 600 px, and a state strip that cannot show all its rows. `vision`: detection and tracking in depth, each camera synchronised so every frame shows with its own boxes (boxes come about two frames after the picture; the cockpit stays unsynchronised, because a synchronised picture stops when the detector does), the lock's history, the visibility range and its map when `depth_estimation` runs, each camera's rung over time and the live camera (what each holds and sees now is in the Vision instrument), lock authority, the fused target pose, the anchor's decomposition and the alignment error; the Detectors panel sits beside the ladder, so a setting is read against what the ladder does, and the lock's authority sits under the Vision panel. `flow`: the downward camera as a speed sensor, the floor with the pairs tracked, flow velocity against the filter's, distance, where its velocity scale came from, quality, tracks and height, and the board's turn rates flow subtracts as rotation (`/arati/imu_rates`). `localization`: navigation, the Localization map, Lichtblick's 3D scene following `arati` in `odom_ned` with the hull and its thrusters drawn on it and the demand as an arrow from its origin, the plan view, whether it is usable, why not and what aids it, sigma, position with the prop fixes, odometry against flow, heading from each source, floor height against depth. `map`: planning a run, the Map at three fifths (the pool is drawn to its own shape, so wider only added black), with the Vehicle instrument and the hull over the Mission instrument beside it. `mission`: the Map, the MissionText instrument (the running mission's file, with the line that sent the verb marked) and the decision layer, the Mission instrument over the surge and sway demand it sends. `thrust`: the chain's far end, the demand, each ESC's rpm, the pack voltage and the body rates. `board_health`: every subsystem graded, the board's and Kutum's, each row once. `board_link`: the line's use and drops plotted, every message rate and named channel in the Link instrument. `chain`: photons to thrust, both cameras beside the Chain instrument. `downward`: everything under the hull, the downward camera at full height with its boxes beside its ladder, alignment error, heights, the target's range and bearing from both solvers, and anchor. `forward`: the downward view's twin ahead, the forward camera synchronised at full height with its boxes, trails and aim, its ladder, the target's range and bearing from both solvers (the tight `target_pose` and the gate-opened `target_pose_near`, drawn together, never merged), its anchor, and this frame's detections as a Table. `vehicle`: Lichtblick's own instruments, lamps for armed, mode, leak, kill and the barometer (the tri-states the manager decodes onto `/arati/state`, never the board's raw channels: a baro code of 3 is "not initialised" and a kill of 0 is sent when the second-board link is lost), dials for depth and both packs, the link's share by message as a Pie, and the board's diagnostics summary and detail. `drive`: the Control Center beside Lichtblick's Teleop pad and the hull, and a Call Service panel with `Operate`'s request typed whole (prefilled with stop) for seeing exactly what `operate` answers. `tune`: a Variable Slider sets `$track`, a plot follows that track's centre on both cameras, and the User Scripts editor shows the layout's browser-side scripts (`views.USER_SCRIPTS`: detections per frame per camera, computed in the browser at no cost to Kutum). `calibrate`; `inspect`, the Chain instrument drawing photons to thrust stage by stage across the width over the source's topics and the raw message on any topic; `log`, every node's `/rosout` at info and above beside the Control Center; and `weak_link` for a slow connection. Every plot and every state strip follows the last minute (`PLOT_WINDOW_S`; a state strip by `xAxisRange`, without which it spans the whole connection and its last minute is a sliver), and every state strip is tall enough to show all its rows on a 1080 p screen: Lichtblick draws each row 64 px and scrolls the rest out of sight (`test_every_state_row_is_visible_without_scrolling`). `test_layouts.py` fails when one shows a topic nothing publishes, or plots a topic with no header (`std_msgs`) without `timestampMethod: receiveTime`: Lichtblick plots by header stamp otherwise, and the plot stays empty while the topic publishes |

`launch/batighor.launch.py` starts `foxglove_bridge` (port 8765), the server (port 8000), the
overlay and `batighor_operate`, each respawned like every other process; `batighor:=true` in
`bringup.launch.py` includes it. The deck is started by hand, in a terminal.

## Who drives: one pilot, everyone watches

Decided with the owner (bead `arati-102.25.3`). Each job gets the surface that suits it:

| surface | for | how |
|---|---|---|
| **GUI**, Lichtblick | what has to be seen: video and overlays, plots, the 3D scene, the planner | anyone who has typed a name drives, through one service |
| **TUI**, `ros2 run arati_batighor deck` | the person at the pool, over mosh: the vehicle, who is here, missions and the command log live; `s` stop, `u` surface, `d` disarm, `:` any verb | a terminal is trusted and sends to `/arati/move` itself |
| **CLI**, `ros2 run arati_planner arati <verb>` | one verb, scripted | unchanged, and trusted |

**Drive** (`operate.py`, rules in `crew.py`, the browser half the Control Center in `panels/control`) is the only
way a browser drives. It serves
`/arati/batighor/operate` (`arati_interfaces/srv/Operate`), because `foxglove_bridge` relays service
calls but not actions and cannot tell browsers apart, so each operator types a name and the
log trusts it.

- Everyone in the team drives (owner, 2026-12-24): one team runs the vehicle in its slot, so nobody
  claims, asks or gives. A typed name may send any verb, start a mission and choose the camera. Two
  verbs at once are the manager's to settle, as for two terminals.
- `disarm`, `stop` and `surface`, and aborting a mission, need no name.
- A name whose browser is silent for 3 s is away, and a verb it sent by hand that is still running is
  cancelled. Coming back does not make the old verb its own again. A mission is not stopped: a dropped
  laptop must not end a run the vehicle flies by itself.
- `arm` needs two ticks: propellers clear, kill switch manned.
- A verb is checked against `commands.py` (the verb exists, every field is its own and of the
  right type) before it is sent.
- The detectors' live settings (`conf`, `nms_floor`, `nms_iou`, `active_model`, `classes`, the
  table in `crew.py`) are closed while a mission runs: a run must see what it started with. Each
  value is read once a second and shown.
- Choosing a camera publishes `/arati/vision/active_camera`, pauses the
  other detector and resumes the chosen one, the way the DSL's `use_camera` does.
- A running calibration (`calibrate.launch.py`) takes its ops (skip, undo, reset, solve,
  apply, configure) by the same rule as the settings.
- Every request, and who comes and goes, is in `/arati/batighor/log` and
  `~/.arati/batighor/operate.log`; the deck adds its own commands, marked `term:<user>`.

**What a browser may do at all** is set in `batighor.launch.py` (`BRIDGE_LIMITS`), because
the bridge cannot tell one browser from another and by default lets each call any service,
set any parameter and publish anything. With hidden topics on, that reached the action's
own `send_goal` and the manager's `shield_max_depth_m`, past every rule above. Now a browser calls one
service, `operate`; sets no parameter itself; and publishes on one topic only,
`/arati/batighor/teleop`, Lichtblick's Teleop pad, which it turns into one short step
(`move_forward`/`move_back` for 1 s at 40 %, or a 15 degree yaw) for whoever
is here, between verbs and never under a mission (`operate._on_teleop`). The bridge cannot know when
a mission runs, so the detectors' live settings are changed through `operate`, which can.
Checked on Kutum against the real bridge: only that service offered, every parameter refused.
`test_the_bridge_only_lets_a_browser_drive_through_operate.py` holds it.
  `/arati/batighor/operate_state` (latched) says who is here, which mission runs,
  and the missions there are.

Seen on Kutum in November, with one pilot at a time: from Chrome through the bridge a verb was refused
with its reason, and a browser sending no heartbeat was gone after 3 s; the deck in
tmux showed the same lines and refused its own `stop` with "the manager is not answering
/arati/move", since no manager ran. The browser panel that carries the heartbeat comes with our
Lichtblick build: the release cannot load server panels (its `apiUrl` is unset).

The heartbeat belongs to the page, not to the Control Center: opening a view without it
unmounts the panel, and Lichtblick refuses a service call from an unmounted panel, so the
beat goes through whichever Batighor panel is mounted (`callAny` in `common.js`; the Status
strip is above the tabs in every view). Kept in the panel, it stopped on a tab switch, and
3 s later the operator's verb was stopped.

## Where things go on the screen

`views.py` places every panel by these rules. A view that breaks one says why in its docstring.

| rule | why | source |
|---|---|---|
| The picture is the largest thing, on the left; numbers and controls are on the right | the eye reads the scene first, and the hand goes to the controls beside it. QGroundControl's Fly View keeps the video large and puts its instrument panel at the right centre | [QGroundControl, Fly View](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/fly_view.html) |
| One aspect per view, chosen from the layout menu; nothing is crammed into one panel | a glance answers one question. Workload and situational awareness are the factors a mission-control display is judged on | [DLR, UX/UI for Columbus operations (SpaceOps 2025)](https://elib.dlr.de/220842/1/SpaceOps2025-Paper-Investigating%20UX-UI%20design%20for%20Columbus%20Operations_FIN1.pdf) |
| Show what moves, and quieten what does not: health worst first, absence as `--`, never a reassuring zero | mission-control displays are designed to cut the detail of what is unimportant and draw attention to dynamic data | [NASA/JPL, Mars Observer mission-control displays](https://ntrs.nasa.gov/api/citations/19940019415/downloads/19940019415.pdf) |
| STOP, SURFACE and DISARM in the same place in every view that drives, one press for anyone | an operator under load must not search for the way out | the owner's rule (bead 102.25.3) |
| Every operator gets the same panels, from one place | a team that published its Foxglove extensions so every member had the latest GUI | [Foxglove, Duke Robotics spotlight](https://foxglove.dev/blog/spotlight-duke-robotics-clubs-journey-to-underwater-autonomy) |
| Every published topic is shown somewhere, or named with the reason it is not | an operator cannot reason about what they cannot see | `test_views.py` |

## The console

`batighor`, the desktop app's default, is every view in one window: a status strip across the
top and one tab per view below it (`views.CONSOLE`, `build('batighor')`). Only the open tab's
panels mount, so fifteen tabs cost what one does (one per aspect, none repeating another:
`test_views.py`; the views left out stay layouts of their own in the layout menu). Each tab has its own glyph (`theme/batighor.css`).

The strip is the `Status` instrument (`statusOf`): vehicle, mode, depth, heading, battery,
mission, the verb running, each camera's lock rung, navigation, health and link. Health counts
errors, warnings and unknown rows apart, so a bench with no barometer reads "8 unknown", not
"8 faults". When the vehicle's state has not arrived for 2 s, its cell keeps the last word with
its age, in amber ("disarmed  3.6 s old"): a slow deck connection full of pictures starved the
small topics on 2026-11-23, and a calm "disarmed" would have hidden it. The same function marks the tabs: a dot on a tab says that view has something live
(sea), a warning (amber) or an error (red) in it. Red means look now, and only errors and an armed
vehicle use it.

**Do not rename a tab.** Clicking the tab that is already open starts Lichtblick's rename (its
title is selected). The glyph and the dot are found by the tab's title, so a renamed tab loses
both, and the edit marks the layout as the operator's, which stops it taking Kutum's. Escape
leaves the rename unchanged; Revert in the layout's menu undoes one that was made.

**The red alert in the top bar is not ours.** "Definition of schema 'sensor_msgs/msg/Range' has
changed during the server's runtime" appears on every connection to Kutum. Lichtblick 1.27
seeds its type table with its built-in Humble messages for any ROS 2 distro but foxy and
galactic, and Humble's `Range` has no `variance` field, which Jazzy's has; the first advertise
of `floor_height` then reads as a change. Every message is still decoded with the schema the
bridge sent, so the floor height is right; only the message-path completion lacks `variance`.

## Video, by link

### What it looks like

Captured 2026-11-22 from Kutum: the real SROT board on the cable, the vision stack replaying
recorded footage (the 2025 gate at Mirpur with `gate_sharks` forward, the 2026 bins with
`bin_fire_blood` downward) and an invented course. A bench, not the water; **RUNS TODAY** on the
bench, **BUILT, NEVER FLOWN** in the hull. Only curated recorded clips are ever shown here, never a
live camera.

![The cockpit: both cameras with the lock drawn over them, the Control Center with the emergency keys pinned, the vehicle, the hull in 3D and each camera's lock ladder](../../../../docs/imgs/readme/batighor-cockpit.webp)

![The vision view, animated: detections, the lock ladder lighting, and the lock's authority on its 0 to 1 axis](../../../../docs/imgs/readme/batighor-vision.webp)

![The map: the pool outline and soundings, nominal props dashed amber, Arati hollow amber by its start](../../../../docs/imgs/readme/batighor-map.webp)

![The chain: both cameras beside each stage's age, frame to detect to track to lock, and the frame-to-command plot](../../../../docs/imgs/readme/batighor-chain.webp)

![Localization: usable and why not, aiding, position, sigma, velocity and heading from each source](../../../../docs/imgs/readme/batighor-localization.webp)

![Downward: the camera at full height with its tracked floor features beside the speed, scale and height plots](../../../../docs/imgs/readme/batighor-downward.webp)

![Health: every subsystem graded, the board's and Kutum's](../../../../docs/imgs/readme/batighor-health.webp)

### The desktop app

`python3 tools/pool/batighor_desktop.py [host]` on the operator's machine installs Kutum's
panels, writes every view into `~/.lichtblick-suite/layouts/`, and starts the Lichtblick
desktop app connected, on the console as the browser does (`--view <name>` for another). `--god`, left out of `--help`, is the author's Zenbook Duo whole or nothing: the pilot console on the OLED and Vitals on the ScreenPad, both full screen, refused when either screen is missing or the app is already open. Lichtblick 1.27 imports a
folder layout once, by file name, and a layout opened from a link carries no file name, so the
next start imported the folder copy beside it; so no link names a layout, and the app selects
the view by name (`--defaultLayout`); the default is `batighor`, the console below.
In the tab, a tmux copy (copy mode `v`/`y`, or a drag) arrives as OSC 52 and goes to the
operator's clipboard; Shift+drag selects past tmux's mouse, Ctrl+Shift+C copies it and
Ctrl+Shift+V pastes. Plain Ctrl+C stays an interrupt.
The **Recording** tab, third, records any of Arati from the browser: a profile (everything,
telemetry, vision, or a typed topic regex) in a format (MCAP with zstd_fast, zstd_small,
fastwrite or none; or SQLite), through `operate`'s `op=record` (`recording.py`), into the run
folder; one at a time, beside the session bag `arati-up` keeps. It shows what records, its
size and age, the last recording and the free space, and ticks which missions keep a blackbox
(`~/arati/deck/blackbox`, read by `mission` however it starts). Calibrate gave it its place in
the bar and stays a layout in the menu.
The **Terminal** tab, second after the Cockpit, is Kutum's tmux session itself (`arati-up`'s
dashboard, raw output, bag and shell) in ttyd's browser terminal on Kutum port 7681, open to
the vehicle's network like the rest of Batighor; `arati-up` starts ttyd and `arati-down`
stops it. With no ttyd answering, the tab says how to start it and retries. The tab is a native
terminal, not a frame: it speaks ttyd's WebSocket protocol and draws with xterm.js 6.1, vendored
in `panels/instruments/` with its licence and wrapped in by `panels.py`. A frame cannot work in the
desktop app, which loads its page from `file://` under `default-src 'self'` and refuses to frame
ttyd (`net::ERR_BLOCKED_BY_CSP`, Lichtblick 1.31, 2026-12-18); its WebSocket connections are allowed.
The cockpit's Control Center has no verb card: a mission arms itself, and the operator types
on Kutum's terminals; the **Drive** tab keeps it, the one place a verb is typed.
`tools/bench/rehearse_board.py` is a board to rehearse a whole mission on, against
`mav_device:=udpin:127.0.0.1:14555`: dives and turns at a set rate, SIGUSR1 pulls the kill
switch (moves then refused, as Hengla does), SIGUSR2 restores it. With `--floor` it has a
floor and a downward camera too; `tools/bench/rehearse_run.sh` runs a whole measured mission on it.

**Two screens.** Under Hyprland the launcher looks for a screen under another that is at
least three times wider than tall: the Zenbook Duo's ScreenPad (3840 x 1100) under its
panel. Found, it opens two windows: `batighor_pilot` on the screen above, the console with
Pilot as its first tab (`views.PILOT_CONSOLE`: both cameras side by side across the top, the
Vision instrument, the one 3D view and the Mission under them; the 3D view is the pool from
the course (`course.pool_scene` on `/arati/batighor/pool_scene`, in `pool` once `map -> odom`
exists and in `odom_ned`, said so, before) with the hull's last three minutes of track
(`overlay.Track`); no Cockpit, Map, chain or single-camera tab, and the slim **Watch** strip
in place of the status strip: mission, verb, lock, the board's line and this screen's link to
Kutum, each link with four bars by its drops or lag. Either strip marks the tabs and reports the
screen's lag to `operate`, so a console without one would do neither), and
`vitals` below, in a profile of its own (`~/.config/Lichtblick-vitals`), because the app keeps
one window per profile and a second launch handed its link to the first. Vitals is the keys,
the **Vitals** instrument (an altimeter-style depth tape sliding a 1 m window past a boxed
reading, no marks above the surface, set_depth's target an amber bug and the vertical speed a
bar beside it; a heading-up compass whose ring and numerals turn, with the heading and turn rate
once under the fixed hull and turn's target a bug; the demand as water flowing past the hull;
a horizon with a roll scale and a labelled pitch ladder from `/arati/imu` (FRD: it tilts
against the roll and drops as the nose rises); one spinner per ESC by its rpm with its
temperature under it; arming, mode and the running verb; both packs as bars that turn amber
and red; 60 s trends of depth, heading and pack voltage; the filter's position, sigma and
whether navigation is usable; a pulled kill switch as a red banner across the hull; and the
board's six lines along the bottom, a bad one breathing; under it the **untether countdown**
from `/arati/mission/countdown`, which a mission's `countdown()` publishes once a second: a
full-width strip of one tick per second over a draining bar, calm, amber from 10 s, red and
beating for the last 3, then the time since T0 in sea blue. T0 is fixed by the screen's own
clock, so the count goes on after the pulled tether cuts the link, and says so) and **Intent**: the run as a strip of verbs, each as wide as it lasted
and coloured by how it ended, the running verb's goal, its clock if timed, and the hull from
above, north up, on a metre grid with its last two minutes of track and the filter's sigma
(the Map stood there and drew "no course" twice on a timed route), and every channel the
board sends as `NAMED_VALUE_FLOAT`, from `/arati/board_link`, with the link's rate and loss.
The hull's BME280 pressure from the power board is not among them: Hengla shows it only on its
OLED, so it appears here once the firmware streams it. Its window has no app
bar and no panel titles. The main window goes to workspace 5 of its screen (`--workspace`),
never the terminal's, and the screen is turned back to what it showed; the ScreenPad keeps
its own. Each window is made full
screen, and sent one Shift press: the app draws its own minimize, maximize and close over the
app bar until the page is full screen, and grants that only on a press (`common.js`). The
scale comes from Hyprland's own sizes (no xrandr there; the app drew at 1 on the Duo), with
Vitals half a step smaller, its panel being only 1100 px tall. Both windows open a DevTools
port on 127.0.0.1 (9222 the console, 9223 Vitals) so `tools/pool/batighor_look.py` can
screenshot exactly what the operator sees, and press a tab (`--click Mission`). `--one-screen` keeps one window; `--screen` and `--vitals` name
the screens. Animation in Vitals keeps its phase across redraws (a negative delay from the
clock) and stops under `prefers-reduced-motion`.

**Keeping the app in step with Kutum.** The app keeps its first copy of a layout, so the
instruments panel brings them up to date itself: at start, in the desktop app it asks
`http://<host>:8000/layouts/index.json` on the host it last connected to, fetches each layout,
and replaces every copy that came from one of Kutum's files and that nobody edited, then reloads
once (`syncLayouts`, the pure decision is `layoutUpdates`). "Edited" means a value the file
holds was changed; the defaults the app writes into a panel when it mounts, and the tab an
operator last chose, are not edits, and are kept under Kutum's values (the console never updated
while they counted). Where a 3D panel's camera looks is not an edit either: the panel writes it
back as it renders, so it takes Kutum's camera. A real edit is kept and named in the console log; Revert in the layout's
menu takes Kutum's. Every generated layout carries a revision stamp (`globalVariables.layoutRev`,
`views.py`), and "edited" holds only within a revision: a working copy made from another one, or
from none, is replaced in the browser and in the desktop app alike, with the open tab and the
watched selections kept and the dropped copy stored in the browser as
`arati.batighor.replaced.<name>` (`staleWorking`, B-152). `kutum/deploy.sh` runs the desktop step after a release when the app is
installed on the dev box and Batighor answers; with the stack down it says to run
`tools/pool/batighor_desktop.py kutum --no-launch` after bringup. On a dense screen the app is started at a scale read from
the screen's pixels and millimetres (`--force-device-scale-factor`, `--scale` to set it): a 4K
15-inch panel at scale 1 drew the panels' 12 px type 1 mm tall. On Linux, where the GPU in
use has its Vulkan driver, the app draws through Vulkan (`--use-angle=vulkan`;
`--no-vulkan` to refuse): through ANGLE's default OpenGL a tab switch blocked the page for
1.5-4.9 s while every WebGL panel compiled its shaders again, and on Vulkan 70-390 ms
(measured-bars 105). A blocked page holds back a STOP press too. If the app is already
open it keeps its view, and the tool says so.

Kutum does not re-encode a camera's frame for an operator. `camera_node` republishes the
JPEG the camera sent, unchanged, on `<cam>/stream/compressed` (the camera's rate, capped at
30) and `<cam>/preview/compressed` (5 a second), and builds neither while nobody watches;
the overlay is drawn by the browser. A source with no JPEG of its own (a recorded video, a
ROS topic, the OpenCV fallback a camera takes when its mailbox fails) is encoded once per
due frame, at quality 80, only while someone watches: before that it sent nothing, and a
camera that fell back showed the operator an empty panel. On Kutum's USB camera at 640x360 a frame is 41 KB and costs
0.062 ms to publish (`measured-bars` 84). Open `/` on the tether and `/?layout=weak_link` on
anything slower.

A slow link is also handled for you. foxglove_bridge sends a browser its messages in arrival
order, so when the pictures need more than the link carries, the vehicle's state waits
behind them. Each message still arrives, seconds old, so a gap between arrivals cannot see
it (three captures on 2026-11-23: about 1.5 MB/s of pictures against a 0.96 MB/s link).
The status strip's **to kutum** cell measures it honestly: `/arati/state`'s arrival in the
panel minus the time Kutum's bridge took it (Lichtblick's `receiveTime`), minus the least of
that over the last minute, so the clocks' offset cancels. An offset that moves by more than that
minute is a clock step (Kutum's clock corrected, a bag looping, the bridge put on a bag's clock),
not a queue, and starts the minute again: a replay once read 16687.7 s and Batighor cut every
screen's video to a quarter. Amber over 0.5 s, red over 2 s. Not
the state's header stamp: that is the board's capture time, data age rather than this
screen's lag, and it read a steady 0.56 s while a raw socket in the same page read 17 ms.
The panel falls back to that header stamp only when a message carries no `receiveTime`
(`extension.js`, `statusFold`), and then the cell includes the state's data age as well, so
the two readings are not interchangeable.
Measured on the dev box over Tailscale: 0.00 to 0.01 s. After its first 15 s on screen (a page that has just loaded lags while its panels
mount) and then every 2 s, the browser reports that lag to `operate`
(`op: link`, anyone, logged only when it changes something), and `link.py` sets the cameras'
`stream_rate_hz` the way a congested network does: halved at once while any browser lags
(held 2 s, so a full queue has time to drain), a quarter back after 10 s with no lag from
any of them, never above the camera's own rate or below 7.5 Hz of 30. Only the viewers'
copy slows. Detection reads `image_raw`, so a slow laptop never slows perception. `operate`
finds each camera node by who publishes its stream (the names differ per launch) and, while
the scale is below 1, says the rate again each second, so a camera that respawned does not
come back at full rate. The cell shows the scale beside the lag, `video x0.5`. On Kutum
(2026-11-23) one report of 1.4 s halved both clips' streams from 30 to 15 Hz; an open
console at 0.00 s of lag brought them back x0.25, x0.5, x0.75, x1 in 10 s steps, each change
in the log. One stream serves every screen (the bridge
cannot throttle one client), so the slowest screen sets it for all: a screen showing a stale
vehicle is worse than a 7.5 Hz picture on the others. The cost is that one weak laptop or
phone slows everyone's video, so each page reports with its own short id: the log says
`screen c3d4 reported 1.4 s of lag (close it if it is not needed)`, and every strip reads
`video x0.5 set by screen c3d4`, or `set by this screen` on the one that did it. **On the
day, if the pictures turn choppy, close the screen the strip names.**

## A recorded session, replayed

Every session `arati-up` records leaves a bag in `~/arati/runs/<time>/bag`. To watch one
again in every view, on Kutum with no manager running:

```bash
ros2 launch arati_batighor batighor.launch.py bag_clock:=true
ros2 bag play ~/arati/runs/<time>/bag --clock 50 --loop
```

`bag_clock` puts the bridge and Batighor's nodes on the bag's `/clock`. Without it the bridge
stamps each message with today's wall clock while its header still says when it was recorded,
and every plot that follows the last minute by header stamp stays empty: so it was for the
2026-12-15 missions, replayed the next day, until this switch. With it the header clock reads the
session's own time and the Mission view walks through each mission file line by line. No manager
runs, so a command sent from the browser reaches nothing.

## Decided, and what comes next

The owner's decisions (2026-11-11) are recorded on bead `arati-102.25`: Lichtblick plus
our own panels; video switchable by link (the camera's JPEG passed through on the tether, a
lighter stream on a weak link); one pilot token with everyone watching, and disarm, stop and
surface from any operator; a mission planner with the pool map and the mission text side by
side (the `mission` view); a three.js scene with the hull CAD (the demand drawn on it; camera frusta and detections wait for the camera offsets and image-to-body signs, which are unmeasured); the Arati look; and the five older tools ported and
then deleted. Each is a bead under it. The guided calibration page is one of them: it is
`calibrate.launch.py`, the `calibrate` layout and panel, and `operate`'s `calibrate` op. The mission web console is the first deleted: its camera
switch and detector settings are `operate`'s, its video is the browser's, and its per-detection
table is the Forward view's Table panel on `/arati/vision/forward/detections`.

## Every module

<!-- modules:begin -->
Generated from each module's docstring by `tools/ci/gen_reference.py`; a module
with no summary line shows as *(no summary)* until it gets one.

| module | what it is |
|---|---|
| `chain.py` | The chain, photons to thrust: every stage's rate and age, measured where it is seen. |
| `course.py` | The course on Batighor's map: the deck's file, as the vehicle would read it. |
| `crew.py` | Who is at a browser, and what each of them may do: rules with no ROS in them. |
| `deck.py` | The deck: Batighor in a terminal, for the person standing at the pool. |
| `fetch.py` | Put the pinned Lichtblick web build on this machine. |
| `link.py` | How fast the viewers' video runs, set by the slowest browser's lag. |
| `model.py` | The hull in Lichtblick's 3D scene: the site's CAD, in the body frame, with its thrusters. |
| `operate.py` | How a browser drives the vehicle, and the log of who did what. |
| `overlay.py` | What the vision stack sees, drawn by the browser over the camera's own picture. |
| `panels.py` | Our panels, served to Lichtblick as a workspace's extensions. |
| `pin.py` | The Lichtblick build Batighor serves: one pinned version, one hash. |
| `recording.py` | Recordings started from Batighor's Recording tab, and the missions that keep a blackbox. |
| `serve.py` | Serve Lichtblick and our layouts to every operator's browser. |
| `shelves.py` | The vehicle's own files, read only: the missions and the deck. |
| `views.py` | Every Batighor view, from one table: `layouts/*.json` are generated here. |
<!-- modules:end -->
