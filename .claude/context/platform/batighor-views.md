# Batighor, view by view — what the operator sees

Batighor is the operator center: Kutum serves Lichtblick with our panels, our theme
and one view per aspect of the vehicle, to any browser on the deck
(`http://kutum.local:8000/`) or to the desktop app
(`python3 tools/pool/batighor_desktop.py`). This page walks the views as an operator
meets them. Every picture is the desktop app at its working scale, on Kutum, with the
stack running against the bench's fake board and two recorded pool clips played
through the real cameras, detectors, tracker and flow node. The board, the depth and
the motion in them are the fake board's; the pictures and the boxes are real. They were
recorded in November 2026; the project's name in the panel text was redrawn as Arati in
December, and nothing else in them was changed.

**State: RUNS TODAY on the bench.** Nothing here has seen water. What water must
decide about it is in [First pool day](first-pool-verification.md).

## How to run it

```bash
# 1. from the dev box, after any change: put the code on Kutum
kutum/deploy.sh fh1m@kutum.local

# 2. on Kutum, in a shell opened after that deploy: the stack with Batighor
ros2 launch arati_manager bringup.launch.py vision:=true batighor:=true

# 3. on the operator's laptop, either
#    a browser at http://kutum.local:8000/          (nothing to install)
python3 tools/pool/batighor_desktop.py kutum.local   # the Lichtblick desktop app
```

Both open the same fourteen-tab console. Where `kutum.local` does not resolve, use Kutum's
address in its place. Ctrl-C on the launch stops and disarms. A second launch while one is
running is a second owner of the board: stop the first.

The rules every view keeps:

- **Nothing is left off.** A detection, a box below the detector's floor, a track the
  tracker is only predicting: each is drawn and each says what it is.
- **Absence is said, not drawn as zero.** A missing number reads `--`; a stage that is
  not running is struck through with the switch that turns it on; a panel with no
  source names the node it is waiting for.
- **One unit per plot, and a title on each.** A plot has one axis; two units on it
  flatten the smaller one. The title says what the plot is, so a legend label names
  only its line and fits (`test_views.py` fails a view that breaks either).
- **No label covers another.** Each box's label takes the first free place above,
  below or inside its box, and none leaves the picture (`test_overlay.py`).
- **The picture and its boxes are the same frame.** The camera's own JPEG, with the
  annotations drawn by the browser from the frame they were computed on.

## Two screens: Pilot above, Vitals below

On a laptop with a second screen under its panel (the Zenbook Duo's ScreenPad), the desktop
app opens two windows by itself (`tools/pool/batighor_desktop.py`, `--one-screen` for one).
Above, the **pilot** console: the tab bar is the index to every view, and its first tab,
Pilot, gives the pictures the screen: both cameras side by side across the top, each with
a one-line caption under it (state, rate, lateness, model), and under them what holds the
target, the one 3D view (the pool from the course file with Arati and its recent track in
it, the pool drawn by its start until the filter is anchored) and the mission. Below,
**Vitals**: the three keys, and the vehicle drawn to be read from the corner of an eye,
depth, heading, thrust, ESCs, arming, mode, packs, position, attitude as a horizon, the
last minute of depth with its rate, and the board's lines, beside the map. Nothing is on both
screens: the keys, the vehicle's state and the map live below, so the
pilot console has no Cockpit tab, and its strip (Watch) keeps only the mission, the verb, the
lock and the two links, each link as four bars that fall as its drops or its lag grow, the
last bar breathing.

## The cockpit (`arati_layout`)

![The cockpit: the forward camera on the gate with its box and a track, the downward camera on the bins with the flow node's tracked points, the Control Center with STOP, SURFACE and DISARM, the Vehicle gauges, the hull in 3D, and the Vision panel with each camera's lock ladder and perception stages.](../../../docs/imgs/batighor/arati_layout.webp)

The console's first tab (`/` opens the console, `batighor`: the status strip over a tab per
view), in three columns read left to right: the two cameras,
each column as wide as its 16:9 pictures (the vehicle profiles' 640x360, read from `cameras.yaml` by the test); the Control Center at full height; and the
vehicle's numbers and attitude over the Vision panel and the lock authority it holds with.

- **Control Center**: STOP, SURFACE and DISARM first and pinned, for anyone, one press,
  one row of three keys sized by the panel's width, each saying under its name what
  it does (hold here; go up, stay up; motors off). Below them the helm (a name, then
  Request, Give, Release), arming behind two ticks, every verb with its own fields or typed
  as the CLI takes it (`$ move_forward --duration 3`),
  missions, and the log: every press at the helm (the last 200 lines, kept on Kutum and
  sent whole to a browser that joins late) merged by time with every node's warnings and
  errors from `/rosout` (a node that repeats itself, digits aside, keeps one line with a
  count, `(x12)`). The live camera and the detectors' settings are the
  **Detectors** panel, on the Vision and Downward views: together they needed
  1042 px and showed a third of it.
- **Vehicle**: armed and mode, a compass, a depth gauge, the numbers, the mission
  running (by its beat on `/arati/mission_alive`) and who holds the helm, centred in its
  panel; under them the board's own lines from `/diagnostics` (link, leak, kill line,
  barometer, heading reference, safety latch), one word each (ok, warn, fail, stale) with
  the full sentence on hover.
- **Vision**: per camera, the lock ladder's rungs (detection, held, follow, anchor,
  lost) lit in the rung's colour, the identity held and its authority, the model and
  its epoch, the classes the model emits beside the mission's filter (in red when the
  filter names a class the model never emits, which would otherwise read as an empty
  frame every frame), and every perception stage: lit when a node publishes it, struck through
  when not, with the bringup switch beside it (`lock:=true`).
- **Over each camera**: every box in its class's colour with its score and track,
  the stats at the bottom left (camera, model, size; the detector's rate and how far
  its boxes are behind the frame), and on the downward camera the flow node's tracked
  points, anchor to now, with their count.

## The plan beside the pool (`mission`)

![The mission view during a bench run of demo_square: the pool map from the course file with its props and Arati, the mission's text with line 37, the move_forward that is running, marked, and the Mission panel with the verb, its fields and the verbs before it.](../../../docs/imgs/batighor/mission.webp)

Read left to right: where, what the plan says, what the vehicle is doing about it.

- **Map**: the pool from the course file, its floor soundings and props (measured
  solid, nominal dashed amber, unplaced named below), and Arati: solid once anchored
  in the pool, a hollow hull "by its start" before.
- **Mission text**: the running mission's file as its runner published it
  (`/arati/mission/source`), numbered, and the line that sent the verb running now
  marked and scrolled to (`/arati/mission/line`). A run that stopped stays on the
  line it stopped at, marked "ended", for as long as the panel is open. A helper the
  mission calls in another file reads as the mission's line that called it.
- **Mission**: the task and its clock, the verb with what it was asked, and every
  recent verb with how it ended, refusals in red with their reason.

A panel shows what a topic last said even when it opens after the message:
Lichtblick hands a panel only what arrives after it mounts, so the instruments keep
the last message of each topic, with when it came, and give it to a panel that opens
later. An old message keeps its age.

## Vision (`vision`)

![The vision view: both cameras with their boxes, the Vision panel with both cameras side by side, the lock ladder's history, and plots of authority, target range, bearing and yaw, the anchor and the alignment error.](../../../docs/imgs/batighor/vision.webp)

Detection and tracking in depth. The two pictures are drawn synchronised: each frame
waits for its own annotations, so a box never sits on the wrong frame. While a
detector is silent (paused until a mission asks), the overlay marks each frame
itself and says so, so the picture still shows. Beside them two columns: the Vision
panel over the ladder's history, every row in view; and the Detectors panel (the
live camera and each detector's settings) over one plot per quantity, each titled with what it
is: the lock's authority, the target's range in metres, its bearing and yaw in
degrees, the anchor's rotation and scale, and the pixel errors (a vision verb's
alignment and the solver's reprojection). Bearing and reprojection come from both
solvers, the tight one and the near one whose gate is opened for a board that fills
the frame, drawn together and never merged: where they disagree is the evidence.

## Flow (`flow`)

![The flow view: the downward camera on the bin with more than a hundred tracked points, each a segment from where it was to where it is, beside plots of flow and filter velocity, distance travelled, the velocity calibration state, flow quality and heights, and the track count.](../../../docs/imgs/batighor/flow.webp)

The downward camera as a speed sensor. Each tracked point is a segment from where it
was on the anchor frame to where it is now; the plots are the flow's velocity beside
the filter's, the distance travelled, where the velocity scale came from (here
`uncalibrated`, said in words), the quality with the heights, and the number of
tracks on an axis of its own. Under them, the board's turn rates that flow subtracts
as rotation: a turn that leaks into the speed shows there first.

## Localization (`localization`)

![The localization view: the hull in 3D, the Navigation plan view, the filter's aiding state, and plots of position, velocity, heading and height.](../../../docs/imgs/batighor/localization.webp)

Where the filter puts the vehicle, in 3D and as a north-up plan, and why: which
sources aid it (`aided (flow uncalibrated)` here), its position, its velocity beside
the flow's, the board's heading beside the one given, and the floor's height against
the depth.

On the hull in 3D, an arrow from its origin is the demand: where the board is told
to push and what share of full force, with the words under it. While the board runs
a move in AUTO it owns the demand and reports none here, so the scene says
`demand unknown` and draws no arrow. The cameras' frusta and the detections are not
in the scene: both need where each camera sits on the hull and which way its
picture points, and neither is measured yet (`frames.yaml`).

## Thrust (`thrust`)

![The thrust view: the Thrust panel with the surge and sway demand as centred bars and a note that the board has not announced its ESCs, beside plots of the thruster pack, the demand and the body rates.](../../../docs/imgs/batighor/thrust.webp)

The cost is the thruster pack (PM2, `/arati/thruster_pack`, a `sensor_msgs/BatteryState`), not the
electronics rail the Health view plots beside it. The demand sent to the board, centred bars from -1 to 1, and one bar per ESC the
board reports. The bench board announces no ESCs, so the panel says so instead of
drawing zeros.

## Board health and link (`board_health`, `board_link`)

![The board health view: depth and battery each on its own plot, the gyro, the manager's health board worst first, and Kutum's own rows: clock, disk, the Hailo chip, power and temperature.](../../../docs/imgs/batighor/board_health.webp)

Every subsystem graded by the manager, worst first, each with its level in words (ok, warn,
fail, unknown) and its evidence; Kutum's
rows below (its clock and RTC cell, disk, the Hailo's temperature and clock, power
and temperature). `UNKNOWN` is a state, not a failure: on the bench there is no
second board, so the kill switch is unseen, and the panel says that.

The link view's drops plot carries both directions: the board's receive side
(`SYS_STATUS` drop rate and errors) and ours (`host lost %`, frames the board
sent that never parsed here, and `host bad/s`). A gap in `/arati/imu` with no
host loss is the board not sending; with it, the line or this end lost them.

![The board link view: bytes per second against the line's capacity, drops and errors, the share of the line in use, and tables of frames per second by message and the board's named channels.](../../../docs/imgs/batighor/board_link.webp)

The one USB-C line: its use against capacity, the board's drops and errors, the
frames per second of each message and the board's named channels with their age.

## The small views

![The weak-link view: the two cameras' small previews with their boxes, the Vehicle panel and the Control Center.](../../../docs/imgs/batighor/weak_link.webp)

`weak_link` is the one to open over a poor connection: the cameras' small previews,
the Vehicle panel and the Control Center, and nothing heavy. Any view also slows its own
video when the link cannot keep up. The status strip's **to kutum** cell shows this
screen's lag behind the vehicle, measured from the state's own stamp, and the helm halves
the cameras' viewer stream while any screen lags. Detection is never slowed; the package
page has the rule.

![The downward view: the downward camera at full height with its boxes and lock, and beside it the Vision panel, the downward lock ladder, the alignment error, the heights and the anchor.](../../../docs/imgs/batighor/downward.webp)

`downward` is everything under the hull, for the bins, the floor markers and any
target below: the downward camera across the top at its 16:9 shape, synchronised with its boxes, the alignment error under it, and
beside it the Vision panel, the downward camera's ladder and which camera is live, a
vision verb's pixel error, the floor height against depth, the target's range and its
bearing from both solvers, and the anchor's rotation and scale.

![The calibrate view: two empty camera panels for the raw and undistorted calibration pictures, and the Calibrate panel saying no calibration is running, with the command that starts one.](../../../docs/imgs/batighor/calibrate.webp)

`calibrate` runs a camera calibration from the browser. With none running it says so
and gives the command that starts one.

## Inspect and Log

`inspect` is for a question no view was built for: the chain from photons to thrust
drawn stage by stage across the whole width (each box its rate and age; a silent stage
red unless it has a reason, such as a detector paused until a mission asks; what the
board does not send dashed, with its ask), and under it the source's topics with their
rates beside the raw message on any topic, `/arati/state` first. Lichtblick's topic
graph was here and put about 90 nodes and topics in one unreadable band.

`log` is the whole record at full height: every node's `/rosout` at info and above, in
Lichtblick's own log panel with its level and text filters, beside the Control Center,
whose log keeps only the helm and the warnings.

## Files (`files`)

The missions and the deck as Kutum holds them, read only, beside the mission running now
line by line: what a run will execute and start with, without a shell on the vehicle. The
missions shelf is the directory the mission runner loads from (its own rule, asked of it),
the deck is `~/arati/deck`. Only text files are listed, newest first, nothing whose path
has a name starting with `.`, nothing over 256 KB, and a path that resolves outside its
shelf is refused with that reason (`shelves.py`). Nothing is ever written. Batighor has no
login, so whatever a shelf holds is visible to the network Kutum is on.

## What the pictures do not show

- **The downward detections are filtered for these pictures.** The development model
  boxes the whole frame as `shark` on the bin clip, on either camera (measured, and
  a bead), so the docs shoot ran the downward detector without that class. On the
  vehicle Batighor draws whatever the model says, which is the truth about the model.
- **No lock, no pose, no anchor.** The bench ran without `lock:=true`, which is why
  those stages are struck through and their plots are empty.
- **The bench board, not the hull.** Depth, heading, battery and rates are the fake
  board's; the ESC panel is empty because it announces none.

Code: [`arati_batighor`](../packages/arati_batighor/README.md). Running it on a
pool day: [Operator tooling](foxglove-and-bags.md).
