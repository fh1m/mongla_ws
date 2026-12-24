# The Arati book

Every chapter of Arati's documentation, in the order a newcomer should read it. It starts
with why the vehicle is built the way it is, then goes through the machine, how it sees, how it
decides and how to run it, and ends with the record of what we measured and got wrong. New
here? Read [the front page](wiki/Home.md) first; it covers the whole thing in pictures.

Two rules hold throughout. The code beats the docs, and a measurement beats both, so every
threshold the code ships with is in [the ledger](measured-bars.md), with how it was measured.
Each chapter's name here is its own first heading, so this page cannot describe a chapter as
something it is not.

**Read and edit it in [the wiki](https://github.com/Compasless/arati_ws/wiki).** An edit made there
is committed back to the file here, where the doc tests run ([how](reference/how-the-docs-stay-true.md)).
A new page written in the wiki lands in `wiki/`. Add it to this contents page, or the tests
fail on a page nobody can reach.

The earlier stack (Pixhawk / ArduSub, the Jetson, the simulator) is not documented here. It
lives, whole, at the tag `last-with-pixhawk-and-sim`.

## Part I — Why this exists

[Why Arati · আরতি](../../docs/why-arati.md) comes before the book: the name, and the two
engineers who began again.

1. [The Shift](../../docs/the-shift.md)
2. [Capability Map](../../docs/capability-map.md)
3. [What owning the whole chain lets us do that nobody else can](the-whole-chain.md)
4. [ROADMAP — the one place for where Arati is headed and what is left](ROADMAP.md)

## Part II — The machine

5. [Vehicle spec — what is actually fitted](platform/vehicle-spec.md)
6. [The srot board / Hengla firmware — architecture, why it is built this way, and where we disagree](platform/srot-architecture.md)
7. [The SROT board, read end to end — and what it means for `arati_ws`](platform/srot-board-soul.md)
8. [SROT board integration — how the host drives Hengla](platform/srot-integration.md)
   - [SROT power subsystem — Hall switch and battery telemetry](platform/power-subsystem.md)
9. [Firmware revisions — what each Hengla behaviour revision changed for this host](platform/firmware-revisions.md)
10. [Cross-repo contract — arati_ws ↔ SROT ↔ Bondor](platform/cross-repo-contract.md)
11. [The Pi↔SROT vision/control split](platform/vision-control-split.md)
12. [System harmony — the four rules, the timing budget, and the settled negatives](platform/system-harmony.md)
13. [Kutum — the compute module](kutum/README.md)
14. [The Pi + AI HAT+ vision box — the measurement that chose the companion](kutum/pi-hailo-vision-box.md)

## Part III — Seeing

15. [Vision Architecture (`arati_vision`)](perception/vision-architecture.md)
16. [The Hailo-8 pipeline, measured — the CUDA-equivalent reference we never wrote](perception/hailo-vision.md)
17. [The Hailo-8 frontier — what is left in the chip, and what we owe the people who use it next](perception/hailo-frontier.md)
18. [The model pipeline, from footage to the chip](perception/model-pipeline.md)
18a. [The data library: every pool since 2023, and how to reach it](perception/data-library.md)
19. [Underwater computer vision, from 55 GB of our own data](perception/underwater-vision.md)
20. [Cameras and calibration — what the field knows, and what we measured](perception/camera-and-calibration.md)
21. [Monochrome vs colour — the camera decision, settled on pixels](perception/camera-colour-decision.md)
22. [Camera latency: the queue, and why the standard fix does not work](perception/camera-latency.md)
23. [Never losing the lock: what was measured, and what it changed](perception/detection-continuity.md)
24. [Never losing the target — the research arsenal](perception/never-lose-the-target.md)
25. [The ladder register — everything built, and whether it actually runs](perception/ladder-register.md)
26. [Downward camera — the axis flip, explained once and for all](perception/downward-camera.md)
26a. [Bottom tracking: the downward camera as Arati's distance and path sensor](perception/bottom-tracking.md)
27. [tau = scale ÷ expansion rate — the plan](perception/tau-plan.md)
28. [Two cameras on one vehicle](perception/dual-camera-setup.md)
29. [Four cameras on Kutum: the DECXIN manuals, the wiring and the load](perception/four-cameras.md)
30. [The vision→control pipeline: what is verified, and what could still bite](perception/pipeline-hardening.md)
31. [Video-File Testing Guide](perception/video-testing.md)
32. [The vision subsystem — what to add, what to fix, what to stop](perception/vision-what-to-do-next.md)
33. [The machine-vision pipeline — raw video to a model on the vehicle, and every control over it during a run](perception/vision-pipeline.md)

## Part IV — Deciding

34. [Command reference — every verb on `/arati/move`](missions/command-reference.md)
35. [Mission DSL and client API](missions/client-and-dsl-api.md)
36. [Vision verb results, mid-hold fire & live feedback](missions/vision-results.md)
37. [Precision terminal alignment — hold steady & don't miss the hole](missions/precision-alignment.md)
38. [`arati.detected()` paradigm — complete reference](missions/detected-paradigm.md)
39. [Arati Mission Cookbook](missions/mission-cookbook.md)
40. [The course file — the venue in one place](missions/course-file.md)
41. [The verbs the board could give us, and has not yet](missions/verbs-srot-unlocks.md)
42. [SAUVC controls ledger — each leg, its call, and what proves it](missions/sauvc-controls-ledger.md)

## Part V — Running it

43. [The operator runbook — every command, verified](platform/launch-combinations.md)
44. [First pool day — what to verify, in order](platform/first-pool-verification.md)
   - [The water-test loop — how a pool day becomes bars, defaults and the next plan](platform/water-test-loop.md)
45. [Pool day](platform/pool-day.md)
46. [The first swim — control only, as a script](platform/first-swim.md)
47. [Round 4a — the identification pool day, as a script](platform/pool-day-round-4a.md)
48. [Environment traps — dependency pitfalls that take down the vision launch](kutum/pi-and-env-traps.md)
49. [Ground-station remote access — drive the Pi without a remote desktop](kutum/remote-access.md)
50. [Operator tooling — Foxglove, rosbag record/replay, scorecards](platform/foxglove-and-bags.md)
51. [Batighor, view by view — what the operator sees](platform/batighor-views.md)
52. [ROS 2 conventions — the surface and the coding standards](platform/ros2-conventions.md)

## Part VI — Reference

53. [Command reference — generated from the code](reference/commands.md)
54. [The packages](packages/README.md)
55. [How the docs stay true — the wiki, the files, and the guards](reference/how-the-docs-stay-true.md)

## Part VII — The record

56. [Measured bars — every number the stack ships, and what measured it](measured-bars.md)
57. [Bug register — every defect in arati_ws, open and fixed](BUGS.md)
58. [Upstream asks — `arati_ws` → `srot-control-board`](upstream/README.md)
59. [Read coverage of the SROT / Hengla / Bondor repos](upstream/COVERAGE.md)

## Part VIII — Against the world

60. [The verdict — Arati against the world, in one document](sota/VERDICT.md)
61. [Against the world — how Arati compares to the best work there is](sota/README.md)
62. [Control, against the world](sota/control.md)
63. [Vision, against the world](sota/vision.md)
64. [Localization, against the world](sota/localization.md)
65. [Planning, the DSL and the mission executive, against the world](sota/planning.md)
66. [The gap ledger — every move, ranked](sota/SOTA-GAPS.md)

## Part IX — The workbench

67. [The workbench — what is being measured, and what it said](workbench/README.md)
68. [Bench — everything provable without water](workbench/BENCH.md)
69. [Pool — one section per session, agenda written before travel](workbench/POOL.md)
70. [Research owed — the questions the sweeps could not answer](workbench/RESEARCH-OWED.md)

## Appendix — Elsewhere

71. [RoboSub Team Intelligence — Arati Vision Roadmap](scouting/README.md)
72. [Bumblebee — RoboSub 2025 (1st Place)](scouting/bumblebee-2025.md)
73. [Future TODO -- shrink `commands.py` registry](future/future-registry-shrinkage.md)
