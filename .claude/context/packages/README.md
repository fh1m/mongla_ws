# The packages

Eight ROS 2 packages under [`src/`](../../../src). One page each, written so someone who has
never seen this codebase can find where a thing lives and how to run it.

![Package map](../../../docs/assets/diagrams/package-map.svg)

| Package | Lines | Tests | What it is |
|---|---|---|---|
| [`mongla_control`](mongla_control/README.md) | 9.9k | 888 | Every verb's implementation, and the boundary between us and the board. A library — it owns no ROS nodes. |
| [`mongla_manager`](mongla_manager/README.md) | 7.5k | 438 | The one node that talks to the board: the link, the action server, the state topic, the operator tools. |
| [`mongla_vision`](mongla_vision/README.md) | 27k | 1219 | Cameras, the Hailo detector, tracking and the visual lock, optical flow, optics and calibration, the mission console. |
| [`mongla_localization`](mongla_localization/README.md) | 4.5k | 348 | Where the vehicle is: the invariant filter, replay of late measurements, course priors, the heading anchor and prop fixes. |
| [`mongla_planner`](mongla_planner/README.md) | 7.3k | 338 | The mission language, the CLI, the missions and the state machines. |
| [`mongla_interfaces`](mongla_interfaces/README.md) | — | — | The messages. Every command is one action (`Move`) and the vehicle's state one topic (`MonglaState`); the other messages carry safety, localization, perception and link telemetry, and `Helm.srv` is the operator center's helm. The list is `src/mongla_interfaces/CMakeLists.txt`. |
| [`mongla_runtime`](mongla_runtime/README.md) | 0.6k | — | How every node runs: executor and clean Ctrl-C, dying with the launch, `bringup.yaml` parameters and launch defaults, restarts, realtime priority. Imports nothing from Mongla. |
| [`mongla_batighor`](mongla_batighor/README.md) | 0.3k | 15 | Batighor, the lighthouse: the operator center. Serves Lichtblick from Kutum, connected to the vehicle and opened on our layouts. |

Counts are non-test Python lines and `def test_` functions, measured 2026-11-06 (a
parametrized test counts once here; `pytest --collect-only` counts it per case).

## How to read these

Start with **`mongla_manager`** if you want to know what happens when you type a command, or
**`mongla_vision`** if you want to know what happens to a camera frame. `mongla_control` is
where the two meet.

Two documents give the context these pages assume:

- [The Shift](../the-shift.md) — why the system is split between a board and a Pi.
- [Capability Map](../capability-map.md) — what the whole thing can do, with evidence.
