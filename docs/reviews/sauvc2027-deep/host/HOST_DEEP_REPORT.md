# ROS graph, runtime contracts and capture-to-decision audit

## Outcome and reviewed revisions

This pass moved beyond documentation review and offline stand-ins: it built all eight packages with real ROSIDL/Jazzy, exercised actual DDS messages and ROS action servers, launched the manager and localization processes through their ordinary launch file, and reproduced capture-clock failures before correcting them. It also retained two failures of the broader integration attempt: incomplete local full-suite dependencies and an actual repeated-SIGINT shutdown defect.

Baseline main was `b112893ee5ae35587038a8e892e27bb26b6c735c`. Recovered PR508 was `c4cbaedd6c83fc40a18930dd1d037e498afb4bef`, with exact original recovered tree `a38ed723261542c89f9d6f08df7b2faa0244a690`. The tested follow-up runtime tree is `ccc6c8af9a584f174fbd1aa177573ca92c417fb2`, published in [PR508](https://github.com/fh1m/mongla_ws/pull/508) as `e351810fd7a332986f1d11a4d394185a89798591`. The parent subsequently published only an exact foreign-patch classification fix at `77a2026437a19891aec795f12444c0ddb17cf013`.

No result here says the final two front DECXIN AR0234 cameras, untriggered downward GXVISION camera, Srot trigger hardware, Kutum Hailo workload or final seven-thruster vehicle has been tested. Their accepted architecture and task plans remain in the earlier SAUVC2027 package and [issues515–522](https://github.com/fh1m/mongla_ws/issues/515). The current implementation still launches the existing forward/downward pipeline. It does not already contain the proposed synchronized stereo graph.

## 1. What the original real CI established

The exact downloaded GitHub logs are retained in `evidence/pr508_humble.log`, `pr508_jazzy.log`, and `pr508_integrity.log`.

| Original PR508 check | Actual result |
|---|---|
| Humble colcon build | Eight packages built; the build itself succeeded |
| Jazzy colcon build | Eight packages built; the build itself succeeded |
| Full suite, each distro | 6072 passed, 109 failed, 78 skipped, 10 errors |
| Source integrity | Five failed, 404 passed |

These failures were not evidence that ROSIDL could not generate the new interfaces. Most were stale fixtures and integration contracts around the new `DetectionFrame`, `HeadingAnchor`, model generations, capture stamps, explicit goal fields, and behavior revision 15. Several failures were real missing wiring or misleading numerical claims. They had to be distinguished rather than all being “fixed” by weakening expectations.

The follow-up repairs the fixtures to speak the actual contracts, restores useful diagnostic wiring, and keeps the full Humble/Jazzy CI command. The parent reported a subsequent integrity failure only for retired tokens quoted inside the byte-identical foreign firmware patch; the exact-path classification was then corrected. No full post-repair Ubuntu suite pass is asserted by this package snapshot.

## 2. Runtime corrections, with before-and-after evidence

### Invalid capture timestamps no longer gain fresh authority

`capture_monotonic()` returns a diagnostic arrival-time fallback and a nonempty reason for absent/zero timestamps, stamps older than 5 s, or stamps more than 0.5 s ahead of local wall time. The existing manager `VisionState` already refused that reason in the recovery. The ladder and pose fusion did not consistently do so.

`LockFramesMixin._on_det()` and `PoseFuseNode._on_pose()` admitted the fallback while also advancing their stream watermark. An old frame could receive arrival-time authority; a future frame could prevent a valid subsequent frame from recovering the stream. The adjacent `_on_state()` path admitted invalid-clock hull yaw to the capture-time history used for mirror-branch resolution.

The follow-up checks the conversion result before changing stream identity, watermark, ladder state, pose support, or hull-yaw history. It preserves the existing producer/generation contract and ladder behavior for valid evidence. It does not substitute a new arrival stamp or silently alter the camera clock.

| Reproduction | Before | After |
|---|---|---|
| ±10s detection/pose timestamp error | Four failing cases: target box accepted or derived pose emitted | Timestamp/fusion age group 17 passed |
| Old/future/zero hull-yaw stamp | Three failing cases: invalid yaw replaced current yaw/history | Combined capture, yaw-at-capture and mirror truth group 46 passed |

Negative logs are retained. `invalid_capture_after_fix.log` is an unchanged-code rerun after an edit-path mistake and still contains four failures; only `invalid_capture_after_fix_v2.log` is the successful narrow correction. This distinction prevents a misleading before/after narrative.

The shared open contract is [issue529](https://github.com/fh1m/mongla_ws/issues/529). Unsupported kernel clock semantics and exposure provenance at the camera intake remain open. The 0.5 s clock-skew tolerance and 5 s invalid-clock ceiling are not a mission freshness budget. Valid but delayed observations still require the existing tighter consumer age gates. A plausible wall timestamp alone does not establish exposure time or stereo simultaneity.

Source: [clock conversion](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_vision/mongla_vision/stamps.py), [ladder intake](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_vision/mongla_vision/lock_frames.py), [pose fusion](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_vision/mongla_vision/pose_fuse_node.py), [stream ordering](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_vision/mongla_vision/detection/stream.py).

### Model confirmation preserves observed-frame authority

The `/vision_info` publisher lacked an actual reader, violating the repository's live-wiring invariant. `_confirm_model()` now subscribes to it while waiting and includes the last announcement in a timeout diagnostic. It still requires an observed `DetectionFrame` with matching producer/generation/model evidence. A latched configuration announcement is not an inference, an empty reset is not a completed empty inference, and neither warms a detection cache.

An actual DDS test publishes only configuration information and verifies that confirmation times out. Existing DDS tests verify confirmation after a real observed envelope, producer restart, generation reset, and already-observed model reuse. Source: [DSL detector confirmation](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_planner/mongla_planner/dsl_detector.py).

### Other CI repairs preserve the behavioral oracles

- Removed an unused production `_CommandGate.owns()` accessor; sticky cancellation/revocation and command ownership remain tested. The method had no runtime caller.
- Used existing `FireOutcome.no_retry` and `may_have_fired` in the actual DSL outcome/logging path, preserving uncertainty semantics rather than adding an exemption for unreachable APIs.
- Moved `patch_object_points` into test support because it was only a Euclidean synthetic-grid helper. It is not deployed target geometry.
- Moved the vision-bench lifecycle tests into the collected test tree and fixed their relative root; seven tests actually executed.
- Updated fixtures to carry producer identity, generation, observed/reset state and genuine capture stamps. The heading fixtures now carry both absolute and board yaw from one observation. Explicitly set action fields stay explicit.
- Preserved off-axis geometry expectations by stating horizontal radial range as `hypot(Z,X)`, rather than comparing it with optical depth. No camera accuracy claim was relaxed.
- Corrected a delayed-floor-heading fixture to evaluate its prescribed piecewise trajectory at capture time. The first delayed frames precede the turn and therefore still have 30° board yaw; extrapolating 27/28° had fabricated motion. The independent final expected heading remained −40° ±0.5°.
- Counted a newly late flow event relative to the existing replay count because a capture-stamped heading anchor can itself already be late. This did not alter the filter's expected physical output.

Generated references were regenerated with the repository's original tools. Runtime source was independently reviewed by the firmware agent for authority regressions; no such regression was found in the changed paths. That bounded review is not a complete independent audit of every source file.

## 3. Source graph and deployment surface

`graph/graph_manifest.json` is generated from 279 production Python files, excluding tests. It records source paths/line numbers, exact expressions, package dependencies, SHA256 hashes and the 16 message/service/action definitions. It parsed all listed files without syntax errors. This is a source-site catalog, not semantic review of all 279 files and not a resolved simultaneous graph.

The catalog finds 74 publisher sites, 84 subscription sites, 3 explicit service sites, 15 client sites, one action server, four action clients, 27 timers, 178 launch-argument sites and five launch includes. Dynamic names and optional branches remain explicit expressions. Python APIs called through aliases or dynamically created endpoints can evade a simple syntactic inventory; parameter/action internals also add live endpoints.

| Package/path | Role and integration constraints |
|---|---|
| `mongla_interfaces` | Generated `Move`, `DetectionFrame`, `HeadingAnchor`, target and localization schemas. Mixed old/new schemas are not a supported deployed graph. |
| `mongla_manager` | One live MAVLink owner, `/mongla/move` action server, command gate, telemetry/health and on-demand vision state. Uses a multithreaded executor because motion callbacks block. |
| `mongla_control` | Host policy, controller/verb implementations and Srot wire contract. It is not an independent second board owner. |
| `mongla_localization` | Board/IMU, flow, depth, heading and fix inputs; odometry and aiding diagnostics. Retrodiction is optional, and its event state matters when anchors change the reference. |
| `mongla_vision` | Camera sources, latest-frame detector intake, tracker/ladder, target pose/fusion, downward flow and calibration. Existing vehicle launch remains forward/downward. |
| `mongla_planner` | Mission DSL, model/camera selection, readiness, evidence consumers and action client. Model switching must preserve the ladder/consumer evidence lifecycle. |
| `mongla_runtime` | Shared executor, launch/defaults/respawn and shutdown utilities. Non-manager nodes select EventsExecutor when available and otherwise their classic executor. |
| `mongla_batighor` | Operator observation/UI and optional Foxglove transport. It is not proof that a vision/control endpoint is producing usable data. |

No `LifecycleNode` subclass was found by the source inventory. The existing stack uses ordinary nodes, explicit startup logic, node parameters and launch respawn. A future lifecycle design must be implemented and exercised; it cannot be assumed from a successful launch description.

The existing [vision QoS table](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_vision/mongla_vision/qos.py) declares images/debug images best effort, volatile, depth 1; camera information and announcements reliable/transient-local/depth 1; detections reliable/depth 10. This is actual source policy. The live RMW endpoint introspector reported history `UNKNOWN` and depth 0 for many endpoints, so the live JSON retains those values instead of replacing them with the intended source depth.

## 4. Real launch graph: what arrived, what did not

`tools/graph_probe.py` launches the ordinary manager bringup with a loopback MAVLink connection and `vision:=false`. It never requests arm. It inspects node publishers/subscriptions, services/clients, action servers and endpoint QoS, and records each observed header/receipt timestamp. It uses the existing `FakeSrotBoard` deliberately as a simulated wire peer, not as real behavior15 firmware or an emulation of the full board.

| Run | Actual observations | Interpretation |
|---|---|---|
| Default peer, no synthetic IMU | Manager and localizer discovered ; 24 Mongla topics ; 107 state receipts ; 0 odometry receipts; probe exit 1 | A publisher endpoint exists even when there is no measurement to publish. This is expected absent IMU stimulus, not evidence of a dead estimator. |
| Existing `bench_motion=True` peer | Same two nodes ; 24 topics ; 107 state and 17 odometry receipts; probe exit 0 | Actual cross-process DDS delivery through manager/localizer with synthetic IMU input. Total probe 9.05 s, including about 4.03 s to readiness and 5 s observation. |
| Teardown, both runs | Top-level launch exit 0; manager child exits −2 during disarm polling | The parent exit status alone is not a clean-shutdown oracle. See issue533. |

The discovered manager exposes `/mongla/move` with the generated `mongla_interfaces/action/Move`. The live localizer has eight publisher endpoints, nine subscriptions and seven services; the manager has 17 publisher endpoints, three subscriptions and 10 services. These totals include ROS infrastructure endpoints and are specific to `vision:=false` with no running mission. On-demand vision consumers and the proposed camera graph are absent by construction.

The retained existing launched-graph/opt-in-consumer tests passed 22 tests. Their graph check checks that publishers exist or names an external source; it does not independently prove every subscription receives useful data. The new raw live runs make that limitation visible. Existing manager end-to-end tests, included in the affected-file rerun, exercise actual action goal acceptance, busy rejection, stop/cancel, loopback MAVLink ACKs and telemetry under a multithreaded executor.

### Repeated Ctrl-C is a separate open defect

The initial process-group SIGINT begins emergency stop. `ros2 launch` then forwards SIGINT, which can arrive during disarm polling and raise another `KeyboardInterrupt`. The manager has not invoked the shared `deaf_to_ctrl_c()` helper used elsewhere before cleanup. Both raw logs reproduce the same traceback. Abort/brake/neutral steps had reported OK; this evidence establishes interrupted confirmation/teardown, not a physical armed vehicle continuing to thrust.

[Issue533](https://github.com/fh1m/mongla_ws/issues/533) retains the repro, deduplication against related vision/client fixes and acceptance for repeated signal, delayed/failed disarm and forced termination. It remains planned, outside the frozen PR508 runtime changes.

## 5. Capture to mission decision: retained contracts and remaining gaps

The current path is source capture/header → camera decode/publication or composed reference handoff → latest-only detector mailbox → inference with model epoch → `DetectionFrame` → ladder/pose/mission consumers → manager action/policy → Srot command. Each boundary has a different kind of evidence; a single age statistic cannot prove the whole path.

The detector's single-slot queue prevents an unbounded inference backlog. A direct handoff carries both pixels and their header. Inference captures the active model epoch, then publication checks that epoch under the swap lock, so an old model's in-flight result cannot become the new model's evidence. `StreamGate` adds producer lifetime, generation, model identity and capture ordering. It distinguishes observed empty inference from reset.

The ladder retains a short image history and requires an exact integer `(sec,nanosec)` match before snapping a detection to its image. A stamped box is not permission to bind it to the newest unrelated frame. The downstream manager uses capture age and identity for detections, ladder fallback and pose. The DSL's observed-model cache and confirmation must preserve those same boundaries when switching cameras/models or retrying a task.

The clock fix closes demonstrated invalid-clock admission at three callbacks. It does not establish a camera exposure timestamp, synchronized left/right acquisition, a trigger-to-frame association, camera calibration validity, correspondence quality, covariance consistency or a consumer-to-board applied timestamp. Those remain explicit implementation/measurement work in [issue529](https://github.com/fh1m/mongla_ws/issues/529), [issue522](https://github.com/fh1m/mongla_ws/issues/522) and the earlier camera/stereo issues.

The two-front-camera design should preserve a virtual `forward` mission observation stream while carrying physical left/right frame IDs, trigger/session counters, calibration identity and pair quality underneath it. Adding another image topic without that pairing and failure policy would not supply the DSL with trustworthy metric target range. The downward monocular camera's FPS does not make optical flow metric: altitude/scale, calibration, attitude/rotation compensation, timestamp interval and lever arm remain necessary. No report here interprets 210 fps as distance traveled.

Under the proposed concurrent workload, the unresolved tests include sustainable three-camera USB modes, decode copies/queues, Hailo scheduling, DDS backpressure, model-switch flushes, inference/ladder starvation, logging load and CPU thermal throttling. Detection depth 10 and latest-frame depth 1 are different queue policies; their interaction must be measured with consumer evidence IDs. No local p99 receipt result has been presented as exposure-to-thrust latency.

## 6. Environment and validation limits

The local runtime is RoboStack Jazzy on Debian 13 x86_64 with Python 3.12, not the target Raspberry Pi 5/Ubuntu 24.04/Hailo installation. ROSIDL generated the real interfaces and colcon built all eight packages in 25.2 s. Initial build failure came from incompatible setuptools 84 `develop --editable`; the successful build used setuptools 68.1.2 and CMake compatibility minimum 3.5. Later CPU Torch installation changed setuptools again, so build and later Python-test dependency snapshots are distinguished in the retained logs/BOM.

The sandbox emitted `getifaddrs: Operation not permitted`, and real-time priority was unavailable. Actual localhost DDS messages still arrived. These warnings and the lack of target scheduling privileges are reasons not to extrapolate latency to Kutum.

The attempted full local suite stopped during collection: two Foxglove-message imports were absent at that moment, and two tracker modules skipped because an undeclared `deprecate` import was absent. A real Foxglove package was subsequently acquired, but no completed whole-suite pass is claimed. Optional environment provisioning was stopped to freeze the reviewable evidence and let the required Ubuntu CI jobs run.

A separately bounded apt guard failed because this environment's network proxy reports connection failure where the guard expects a DNS-resolution message. Its intended lax-versus-strict behavior was visible, but the assertion still failed and is retained. A prior focused run explicitly deselected that one environment probe; this is reported as one deselection and never inserted into CI.

All counts are exact run results in `VALIDATION_STATUS.json`; overlapping groups are not additive. The candidate firmware provenance and two withdrawn numerical assertions are detailed in `PAIRED_FIRMWARE_CI.md`.

Still unperformed: a complete local whole-suite pass; local Humble build; target ARM64/Hailo execution; actual model-weight inference (checkout model files are LFS pointers here); camera mode/electrical verification; trigger/exposure skew; underwater calibration and stereo range truth; complete three-camera mission graph; physical ESC/thruster dynamics; final seven-thruster control qualification; wet SAUVC tasks. The authoritative post-repair Ubuntu CI outcomes should be appended with their exact commit IDs when they finish.
