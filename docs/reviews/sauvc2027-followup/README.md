# SAUVC 2027 follow-up audit evidence

Record date: 1 December 2026, Bangladesh time. The manifest records the collection cutoff in UTC. This report records a selected-path follow-up to the earlier geometric and system audits. It does not certify the assembled vehicle or claim that the ecosystem has no remaining defects.

The follow-up reproduced ten bounded defects in capture admission, detector installation, estimator replay, parameter replies, command timing, host flare telemetry and recording shutdown. Each repair has a failing-before control and a passing-after check. Three further defects have concrete reproductions and remain open for implementation: two capture metadata/settings gaps and an odometry admission gap on disabled uplink paths. Publication and CI status must be reconciled before treating any candidate below as integrated.

## Frozen source and coverage

| Repository | Audited base | Relationship to concurrent work |
| --- | --- | --- |
| [Mongla](https://github.com/fh1m/mongla_ws) | `dbc61f00834e5c7dd194dc7eceac61355689df18` | The fetched head of PR #542; includes the earlier #508, #536 and #542 work. All Mongla candidates below descend from this base. |
| [Srot control board](https://github.com/Compasless/srot-control-board) | `dece2dee484a228ece4954220fc2f16bcddeb5ca` | Reviewed after the other agent's [#87 merge](https://github.com/Compasless/srot-control-board/pull/87). That agent reported a revision 15 bench result; this audit did not independently read or measure the installed board. |
| [Bondor and radio bridge](https://github.com/Compasless/srot-ground-station) | `8a61ecf8d3c4f7b0359a957b7f800069e82f3c59` | Reviewed after the other agent's [#18 merge](https://github.com/Compasless/srot-ground-station/pull/18). Its merged fixes are part of this base; they are not new physical validation by this audit. |

Complete-file coverage is counted at those frozen bases, before the repairs. Test execution does not imply a complete source read of every executed test or its dependencies.

| Area | Complete runtime/helper files | Baseline lines | Exact file record and limits |
| --- | ---: | ---: | --- |
| Capture, detector loading and immediate helpers | 28 | 7,116 | [Capture coverage](capture/coverage.json): 20 primary files plus eight complete helper reads. Camera factory dispatch, selected YOLO settings methods and recovery tests were partial reads. Full YOLO internals, segmentation decoding and stereo geometry are outside this complete-file claim. |
| Localization input, state, frames, output and replay | 8 | 2,897 | [Navigation coverage](navigation/coverage.json). Localization callbacks, filter operations and output frame/covariance construction were followed through these files. |
| Parameter request/reply ownership | 1 | 296 | `srot_params.py` is included in the navigation record. Constructor fields, reader routing and payload/preflight consumers were followed at relevant callsites; their containing files were not all read completely. |
| Board command ingress, dispatch and flare latch | 11 | 1,647 | [Command coverage](commands/validation-and-coverage.json), including base-source hashes. Flare publication in `mav_stream.cpp` and uplink handoff in `task_lora_sd.cpp` were partial caller reads. |
| Bondor connection and radio bridge | 6 | 1,212 | The same command record lists the complete files. Host flare sender, manager publication and mission DSL were targeted caller reads. |
| Parent manager/control and latency tool review, with overlap | 12 | 2,513 | [Parent coverage](control/coverage.json), using its explicit complete-file list. `srot_params.py` and `stamps.py` also occur above; these rows must not be summed as unique-file coverage. |

The additional [recorder review](recorder/coverage-and-validation.json) completely read the 184-line baseline `srot_recorder.py`, already included in the parent row, plus selected setup/emergency callers. It does not increase the unique-file count.

The parent also read targeted callsites and changed sections in `srot_fc.py` and `srot_health.py`; neither whole file is claimed as a complete read. Generated source snapshots, dependency listings and executed tests do not increase the complete-file counts. Reading the trigger-pairing helper is not evidence that an operational, physically validated pairing path exists.

## Reproduced repairs and local results

Test counts in different rows overlap. They must not be added into a purported independent system-test total. Candidate hashes identify the local authoring commits; publication may create a different commit containing the same change.

| Defect and repair | Failing control | Passing check and boundary | Publication at cutoff |
| --- | --- | --- | --- |
| A failed new or replayed estimator callback could leave partially changed filter state and history. Restore the filter snapshot, event history and replay counters, then propagate the exception. | [Three failures](navigation/rollback-before.log) against #542. | The rollback-only retro suite passed 12 tests; the later combined suite passes 22. External callback I/O and other node state are outside this transaction. | [Mongla #544](https://github.com/fh1m/mongla_ws/pull/544), candidate `a9a222444dbd1b802d0db5135f2b733836e8a8b6`; existing issue #418 owns the finding. |
| Measurements delivered before the IMU interval containing their source times were applied on a different schedule from the opposite arrival order. Split the incoming propagation around admitted measurements; refuse overlapping IMU intervals. | [Seven failures, three passes](navigation/span-before.log) against the rollback-only candidate. | [22 retro tests](navigation/span-after.log); [72 filter/retro/Jacobian/NIS tests](navigation/filter-broad-after.log). [360 legal delivery permutations](navigation/interval_permutations.json) match an independent chronological reference, with maximum absolute state/covariance difference `1.2576745200831851e-17`. | [Mongla #548](https://github.com/fh1m/mongla_ws/pull/548), candidate `71b2570c3080e8326cc0094cebbc26fa98b83256`; depends on #544; issue [#547](https://github.com/fh1m/mongla_ws/issues/547). |
| A parameter caller established its receipt boundary and timeout before waiting for the transmit lock. A prior writer's echo could confirm a request not yet sent, or the response budget could expire before send. Move the boundary and fallback-cache clear under the existing transmit lock. | [Eight failures](navigation/parameter-before.log), covering read/set and reader-table/fallback-cache paths. | [Eight focused passes](navigation/parameter-after.log); [177 parameter, TX-lock, SrotFC and safety tests](navigation/parameter-broad-after.log). Actual Python driver with fake wire and deterministic clock/lock interleavings. | [Mongla #550](https://github.com/fh1m/mongla_ws/pull/550), candidate `03846d32808e43459a156afbdc1afd2609576b1b`; issue [#549](https://github.com/fh1m/mongla_ws/issues/549); all three recorded CI gates passed. |
| ROS topic capture could replace source time with arrival time, or let duplicate/reordered headers replace a newer pending frame. Refuse unusable stamps and require increasing admitted source headers within one source lifetime. | [Nine failures, two passes](capture/ros-topic-before.log). | [14 topic/video tests](capture/ros-topic-after.log). The existing two-second admission window is unchanged. ROS boundary stand-ins were used locally. | [Mongla #546](https://github.com/fh1m/mongla_ws/pull/546), candidate `14ec96bd2652162d46d9dc5dcb3ec95ef8bd1d8c`. |
| V4L2 health/reopen handling allowed pixels from an unsupported timestamp clock through before recovery. Refuse each such buffer before decoding or exposing pixels. | [Four failures](capture/v4l-clock-before.log). | [38 V4L2 and capture-provenance tests](capture/v4l-clock-after.log). Real reader with substituted driver slots and ioctls; no camera. A later valid buffer resumes admission. | [Mongla #551](https://github.com/fh1m/mongla_ws/pull/551), candidate `74b9491fbba8489f91830a17c60f61ed62391ae9`; all three recorded CI gates passed. |
| A class filter accepted at the final asynchronous detector-install boundary could be lost. Apply the latest pending filter under the existing installation lock before publishing ready state. | [One failure, one positive control](capture/filter-load-before.log). | [16 load-handoff/topic/video tests](capture/filter-load-after.log). Model construction remains outside the short installation lock; the stopping loader still closes an uninstalled model. | [Mongla #553](https://github.com/fh1m/mongla_ws/pull/553), candidate `2efe86eab5346a9643c9d70224d4719cb6a6100f`; issue [#552](https://github.com/fh1m/mongla_ws/issues/552); based on #551; CI pending. |
| Identical flare-order retries renewed board latch age; dispatch also used processing time rather than retained receipt time. Preserve the first receipt time for the same digits/nonce tuple while continuing to acknowledge valid retries. | [Five failing assertions, four passes](commands/flare-before.log); the [repeat negative control](commands/flare-baseline-control.log) still fails. | [Nine repaired assertions and all 11 native regression families](commands/flare-all-after.log). Complete real latch implementation and production command case, vendored MAVLink, substituted clock/I/O. | Board change `73ccb7aa569616276f346ff7ec77a750a2fae53f`, initial CI addition `37c0faae952ce4fdade2c209427d80dd1aee49f0`. Final source is carried by [#558](https://github.com/fh1m/mongla_ws/pull/558) and passed both board target builds; canonical PR remains unsubmitted. |
| The bridge sampled its decision time before draining USB. A tick during parsing made unsigned command age underflow, so a newly received DISARM could miss an available radio slot. Sample the decision clock after USB drain. | [Two failures, three passes](commands/bridge-before.log); [repeat negative control](commands/bridge-baseline-control.log) retained. | [Five schedules pass](commands/bridge-after.log), including wrap and exact expiry. The fixture runs complete production bridge `main.cpp`, real MAVLink encoding/parsing and decodes actual bytes sent to the substituted radio. | Bridge change `487d0b591e2e4ddbf6fee7584f9c4bc4536487de`, initial CI addition `a91261def78852c5432fff0507bf30df7cce9508`. Final source is carried by [#558](https://github.com/fh1m/mongla_ws/pull/558) and passed the bridge target build; canonical PR remains unsubmitted. |
| Host flare state could mix scalar telemetry cohorts, renew an old order's apparent age or retain pre-reboot state. Add coherent cohort admission, finite/ranged fields, sticky ambiguity, immutable duplicate receipt time and reboot clearing; preserve the existing general named-value drain ownership. | [Final 23-case suite: 18 failures, five passes](control/flare-host-final-before.log). [Initial 15-case control](control/flare-host-before.log) is retained separately. | [186 passing checks, three skipped](control/flare-host-final-after.log), including the 23 snapshot cases; skips are existing external-firmware-header checks. Three independently added cohort challenges also [passed](commands/host-flare-skeptic-current.log). | [Mongla #557](https://github.com/fh1m/mongla_ws/pull/557), issue [#556](https://github.com/fh1m/mongla_ws/issues/556), local candidate `66955bcbbc0f2986e6a50c1d726c005dad6695e4`. Public head/tree are in the publication ledger; CI pending. Do not count as integrated. |
| Recorder `stop()` could exceed its existing join grace by flushing/closing a file still owned by a blocked writer, race finalization, and report cleanup complete. Keep final I/O with the writer, end admission atomically, return incomplete after the existing grace, reject same-instance restart, and continue observer cleanup honestly. | [Six failures, one positive-control pass](recorder/before-fix.log). [Original observation](recorder/observed.log) retains the real three-second wait and asserts unfixed behavior. | [18 recorder tests](recorder/after-fix.log), [33 guards](recorder/guards.log). Real buffered writer with controlled I/O events; emergency caller body executed from production AST with substituted cleanup callbacks. | [Mongla #560](https://github.com/fh1m/mongla_ws/pull/560), issue [#559](https://github.com/fh1m/mongla_ws/issues/559), candidate `9d9a670dee7f2203fae0c71ac0eebad31587e1a5`; ROS/integrity pending at the recorded cutoff. |

The recorder repair affects observer cleanup after the initial brake, neutral and disarm attempts. It is not evidence that those initial commands were delayed by this bug, nor a measured vehicle stop improvement. A successful `stop()` means final I/O attempts finished; queue losses, I/O errors and lack of `fsync` durability remain explicit. If the writer is still blocked, it retains the handle and pending bounded data while cleanup continues.

The estimator ordering result is numerical consistency, not an accuracy measurement. In a synthetic 50 Hz stream, changing only delivery order had produced an 8.60 mm x difference and 6.99 mm y difference over two seconds. Neither that example nor the permutation result measures vehicle position error. Retrodiction remains disabled by default.

Parameter replies still have a protocol limit: MAVLink `PARAM_VALUE` has no request identifier. A delayed same-name reply from an older request that arrives after a newer send remains ambiguous. The transmit-lock repair does not claim to remove that ambiguity.

The manager publication check [executes the production method body extracted by AST](control/flare-manager-publication.json) with a substituted ROS boundary. Repeated publication previously shifted the apparent latch time from `9998.0` to `10000.0`; the repaired path retains `9990.0` in both calls. This checks that source body and its output contract, not a ROS executor. The corresponding full ROS test is committed for CI.

The flare changes likewise do not authenticate mission intent. A different nonce can replace the current board latch, ACKs do not echo that nonce, and the legacy host latch-time estimate does not bound the first delivery's transport delay. No radio delivery, synchronized mission-clock or physical mission outcome is inferred from the native tests.

## Reproduced defects still awaiting implementation

### Accepted detector scalar settings can disappear during construction

The actual asynchronous loader and parameter callback accepted `conf=0.8, max_det=3` during construction, then installed `conf=0.45, max_det=100`. The identical callback applies the requested values after installation, which is the positive control. The class-filter repair above does not repair this separate scalar handoff.

[Mongla #554](https://github.com/fh1m/mongla_ws/issues/554) tracks the defect. The preserved [issue draft](open-findings/detector-scalar-handoff.md) contains source anchors, a deterministic desired-contract regression and acceptance criteria. [Observed output](capture/loader-scalars-observed.log) preserves the acknowledged and installed values. Its one passing observation test asserts the current defective behavior; it is not a repair pass. Per-model precedence and recovery need to be covered before changing this boundary. `assoc_conf` and masks need their own reproductions before being labeled equivalent defects.

### A requested FPS can be mislabeled as negotiated FPS

Calling the real V4L2 negotiation method with only `fcntl.ioctl` substituted reported 120 fps after `S_PARM` failed and after an unusable `0/0` fraction. A valid `1/60` result correctly reported 60 fps. The output can reach `negotiated_mode.fps` even though the driver did not confirm the requested rate.

[Mongla #555](https://github.com/fh1m/mongla_ws/issues/555) tracks the defect. The preserved [issue draft](open-findings/v4l2-fps-provenance.md) separates requested mode, valid driver readback and measured delivery. [Observed output](capture/followup-observations.log) contains both failure conditions and the valid control. This is a metadata provenance defect, not a measurement of any installed camera's frame rate.

### Disabled odometry uplinks lack admission and transactional reset history

The actual manager class body extracted from the frozen AST, actual `SrotUplink` implementation and real MAVLink2 encoder/decoder reproduce [12 failing desired-admission assertions with three passing controls](commands/odom-uplink-before.log). Old, future, duplicate, reordered or incorrectly framed input can produce position/speed packets; invalid values in transmitted covariance entries can survive encoding. Rejected observations also mutate `_pos_last` and `_pos_reset` before send validation. In one sequence a rejected NaN observation hides a later 5 m jump, leaving transmitted reset counters `[0, 0]`; in another rejected covariance invents resets `[0, 2]` between two identical transmitted positions.

The [source/behavior record](commands/odom-uplink-observed.json), [test boundaries](commands/odom-uplink-evidence.json) and preserved [issue draft](open-findings/odometry-admission.md) retain the exact reproduction. Position and velocity uplinks default to false, and the inspected board source has no consumers for these packets. This is an unrepaired prerequisite for future board use, not a demonstrated active-control or water failure. ROS message objects, parameter/logging calls and the fitted clock are controlled boundaries; there is no ROS executor, serial link or firmware consumer in this test. [Mongla #561](https://github.com/fh1m/mongla_ws/issues/561) tracks the unrepaired admission work. The [original probe](commands/odom_uplink_probe.py.txt) and [desired-contract tests](commands/test_odom_uplink_readiness.py.txt) are retained byte-for-byte as quoted source evidence. To reproduce, copy them into a disposable test directory using their original `.py` names, point the private probe copy's `REPO` and Python package path at the frozen checkout, and retain the original archived bytes unchanged.

### Source-clock and command integration limits remain explicit

A deliberate ten-second wall-clock backstep makes the repaired ROS topic source refuse fresh headers below its previous watermark. Source reconstruction or clock catch-up restores admission. `CameraWatch` does not automatically reopen that source type. This is a known lifecycle limit under [#515](https://github.com/fh1m/mongla_ws/issues/515), not a reason to relabel queued data as fresh or silently reset its epoch. The default V4L2 path is unaffected.

The command review also found residual Bondor lifecycle work after #18: connection and IPC registration still occur inside `createWindow`, and renderer loss has no corresponding heartbeat-stop handler. Recreating the window can register the same handlers again. These are being coordinated against existing [Bondor #9](https://github.com/Compasless/srot-ground-station/issues/9); the bridge queue-priority/expiry work remains [Bondor #7](https://github.com/Compasless/srot-ground-station/issues/7). The radio-slot clock repair does not close either broader item.

At the audited board base, and in the later targeted inspection of `c7fecbe81f42f675d365564939b75ca68e43bb14`, dispatch has no consumers for MAVLink messages 102, 103, 149 or 106. Host position, velocity, target and flow uplinks therefore remain preparation until corresponding board consumers are implemented and qualified. A valid host packet alone is not evidence that the board uses it for control.

Localization observations not promoted to confirmed new findings in this pass include flow freshness recording receipt time, finite-value assumptions at prediction entry and non-finite frame-offset configuration. Their producer/consumer conditions and existing issue ownership need further checking. This report does not present those hypotheses as repaired bugs.

## Qualification that remains outside these local checks

| Requirement | Current evidence boundary / owner |
| --- | --- |
| Installed Kutum, camera, board and ESC identities | No new assembled-vehicle enumeration by this audit. A reported board revision 15 bench result does not identify every installed component. |
| Operational trigger/exposure lineage and unambiguous stereo pairs | [#515](https://github.com/fh1m/mongla_ws/issues/515). Software timestamp admission is improved; electrical levels, pulse/skew and physical exposure association remain unmeasured here. |
| Metric wet XYZ, uncertainty, final housing and baseline | [#516](https://github.com/fh1m/mongla_ws/issues/516), [#523](https://github.com/fh1m/mongla_ws/issues/523). The proposed front monochrome/color pair at 120 fps is not qualified by these source tests. |
| Downward `drum_blue` identity | [#517](https://github.com/fh1m/mongla_ws/issues/517). Qualify the color replacement or a verified front-to-down identity handoff; capture ownership alone does not establish color identity. |
| Crossing outcomes and measured action completion | [#518](https://github.com/fh1m/mongla_ws/issues/518), [#521](https://github.com/fh1m/mongla_ws/issues/521). Software sequencing and command admission are distinct from completed motion. |
| Final optical transforms, flow scale/tilt and correlated fusion | [#519](https://github.com/fh1m/mongla_ws/issues/519), [#520](https://github.com/fh1m/mongla_ws/issues/520). No new wet calibration, covariance-consistency or trajectory result is claimed. |
| Three-camera/Hailo workload with recording, Inspect, telemetry and tracing | [#522](https://github.com/fh1m/mongla_ws/issues/522). No sustained full-load source-age, queue, pairing or accelerator scheduling measurements were made here. |
| MCU worst-case timing, stop response, thrust/reversal, power, buoyancy and inertia | No new direct measurements. Native clock/I/O substitutions do not validate real-time scheduling, electrical behavior or vehicle dynamics. |
| Default/RMT firmware and bridge build | All three exact-source target jobs passed; linked output backends, source trees and artifact digests are recorded below. These images were not flashed by this audit. |
| External Bondor integration | The production bridge-loop fixtures and target build pass. The later desktop addendum records clean dependency installation, both TypeScript checks, 15 tests and the production bundle build. No live desktop/radio/board mission run is recorded, and the outstanding lifecycle and queue-policy work remains open. |

The requested architecture principles remain the acceptance criteria for integration: bounded queues with newest useful samples, valid stereo pairs, one capture where color and flow can share it, explicit Hailo and command ownership, and fast control from admitted estimates without synchronous dependence on every semantic stage. This pass repairs specific violations at those boundaries. It does not benchmark that complete architecture.

## Test environment and CI status

The local audit host has no full ROS installation. The pure estimator runs used real NumPy and RIEKF code without ROS stand-ins. Parameter tests used the real Python driver with fake wire/clock boundaries. Local topic/loader tests supplied explicit stand-ins for `sensor_msgs.msg.Image`, the sensor-data QoS import and `rcl_interfaces.msg.SetParametersResult`; image conversion, camera and loader code were the real implementation. These tests do not validate DDS transport or an executor under load. V4L2 tests substituted driver buffers/ioctls. Native board/bridge tests substituted clock, USB and radio boundaries and used actual production C++ and vendored MAVLink.

Two local estimator attempts exceeded those available dependencies: the scale-error-floor selection failed collection because `rclpy` was absent; a lever-arm node-wiring import failed after 73 tests passed. They are not full-suite passes and their assertions were not waived. The capture [observation collection failure](capture/followup-observations-failed-collection.log) and [scalar-fixture collection failure](capture/loader-scalars-failed-collection.log) are also retained. Corrected observation runs are separate files; a collection error is never the failing-before proof of a behavior defect. The first attempt to run the final host flare suite against baseline accidentally imported repaired code through the source-tree test configuration and [passed 23 tests](control/flare-host-baseline-path-control.log). It is retained as an invalid negative-control setup, not as baseline evidence. The corrected isolated test copy with the frozen baseline package path produced the recorded 18 failures and five passes.

The broad Python checks retained here were rerun at navigation candidate `71b2570c3080e8326cc0094cebbc26fa98b83256` and parameter candidate `03846d32808e43459a156afbdc1afd2609576b1b` with pinned local dependencies and plugin autoload disabled. The raw timing printed in a pytest log is test-process timing, not a measured vehicle performance budget.

The dated [CI snapshot](ci-snapshot.json), checked at `2026-11-30T23:01:05.056Z`, records exact public heads and workflow runs. Five individual repair PRs have passed full ROS Humble/Jazzy, repository integrity and workflow-contract gates. Later PRs retain their actual pending states below. [Publication status](publication-status.json) maps public heads to local authoring commits; success cannot silently migrate to a later revision.

| PR | Exact public head | Recorded Actions results |
| --- | --- | --- |
| [#544](https://github.com/fh1m/mongla_ws/pull/544) | `265e1238317c08e109f3847b38b7f60c4c308edb` | [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46528450504): success; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46528450511): success; [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46528450689): success. |
| [#546](https://github.com/fh1m/mongla_ws/pull/546) | `b80bd667fb9184a9f860871a119b0c380bbef872` | [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46528646376): success; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46528646375): success; [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46528646439): success. |
| [#548](https://github.com/fh1m/mongla_ws/pull/548) | `67e2585e290ec910c7c4bbbfd780a398220515f0` | [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46529769931): success; [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46529770099): success; [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46529769839): success. |
| [#550](https://github.com/fh1m/mongla_ws/pull/550) | `a360215c9aca92da4de0849c85be35d8f9733b3a` | [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46530075560): success; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46530075527): success; [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46530075589): success. |
| [#551](https://github.com/fh1m/mongla_ws/pull/551) | `f00957a97dc08ed7bd2e41dbc887ef39b939c5b3` | [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46530287972): success; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46530287927): success; [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46530288008): success. |
| [#553](https://github.com/fh1m/mongla_ws/pull/553) | `5e1b7d0dcd8521d2df412d6f6d343ac00497c3a4` | [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46531055625): in progress; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46531055637): success; [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46531055609): success. |
| [#557](https://github.com/fh1m/mongla_ws/pull/557) | `3c957acb76639498c5a3bc2b3f20a0823088a7ef` | [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46531591232): in progress; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46531591202): success; [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46531591191): success. |
| [#558](https://github.com/fh1m/mongla_ws/pull/558) | `b10eacd190b7449d496162b0eb0233180877052d` | [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46531803576): in progress; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46531803649): success; [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46531803679): success; [three native/target jobs](https://github.com/fh1m/mongla_ws/actions/runs/46531803703): success. |
| [#560](https://github.com/fh1m/mongla_ws/pull/560) | `1bf985d251e83f37bd27a831afc9f4c4f0a37c10` | [ROS Humble/Jazzy](https://github.com/fh1m/mongla_ws/actions/runs/46532585390): in progress; [integrity](https://github.com/fh1m/mongla_ws/actions/runs/46532585313): in progress; [workflow contract](https://github.com/fh1m/mongla_ws/actions/runs/46532585215): success. |

After that immutable snapshot, the coordinator confirmed [#553 ROS run 46531055625](https://github.com/fh1m/mongla_ws/actions/runs/46531055625) succeeded, completing all three gates for #553. [#560 integrity run 46532585313](https://github.com/fh1m/mongla_ws/actions/runs/46532585313) also succeeded; its workflow contract had already passed. These [later observations](ci-later-observations.json) are appended separately. ROS for #557, #558 and #560 and the integrated candidate remain pending at this report's final cutoff.

The pending individual runs and combined candidate are not counted as passes. The required Mongla gate is the existing complete ROS Humble and Jazzy workflow (`bash tools/ci/ci_ros.sh`), without deselection or assertion removal. The board proposal adds native tests, default ESP32 and RMT builds with backend-symbol checks and retained commit/tree, packages, logs and image hashes. The bridge proposal adds the actual-loop regression and an ESP32-C3 image build. Canonical repository publication is blocked at this cutoff: connected write requests returned HTTP 403. The parent published the exact-patch transfer as [Mongla #558](https://github.com/fh1m/mongla_ws/pull/558), with source-commit, source-tree, patch-hash and reconstructed-tree checks before candidate tests and target compilation. Canonical board/Bondor PRs are not reported as filed. Initial YAML/Bash checks passed without the full linters; subsequent actual `actionlint` found an invalid job-level `runner.temp` context. The correction is recorded in the final transfer revisions below. Actual actionlint 1.7.12 and ShellCheck 0.11.0 at warning level passed all nine workflows, as recorded in [transfer validation](commands/transfer-validation.json). All three target jobs subsequently passed on their own recorded source trees, as shown below. No build from an earlier source revision is substituted for these candidates' CI results. The combined eight-host-fix plus native-transfer ROS CI remains pending at this report commit; the parent will attach that result to the integrated review PR.

### Combined software candidate

The combined source candidate was tested locally at `d84fae9405cf8850a8a719a156c519c54020b0a7`, tree `045c76c1406673e94aa556a082240689b83c9d71`, before adding this evidence report. Six requested branch tips contain all eight host repairs and the native transfer. The [merge disposition](combined/merge-disposition.json) records one defect-ledger append conflict, resolved by keeping both entries, and no runtime source conflict. Of 37 changed paths, 35 exactly match their contributing candidate blobs; the remaining two are combined documentation. This inventory checks source identity and does not enlarge the review coverage count.

[Combined validation](combined/combined-validation.json) records commands, dependencies and boundaries for the following runs:

- [Native regression selection](combined/native-regressions.log): 369 passed and three existing firmware-locator checks skipped. Those [three contracts then passed separately](combined/host-board-contracts.log) against the verified board tree `a3ead66b0fd330355d09d2e72f1090f4964e840f`, including real C++ header pack compilation.
- [Capture/loader boundary selection](combined/capture-ros-boundaries.log): 16 passed with the same explicit ROS import stand-ins. This does not exercise an executor or DDS.
- [Complete unchanged local integrity gate](combined/integrity-gate.log): **failed**, with 409 passing checks, one failed check and one skipped check. The apt-mirror fixture expected DNS-resolution text but received HTTP 503 through the managed proxy; the deployment check skipped because `rsync` was absent. The gate rejects that skip as well. No assertion, test selection or gate rule was altered or waived.
- Workflow-contract and tracked-source no-emoji checks passed, as recorded in the same validation file. Those narrower passes do not replace the failed integrity gate.

The integrated review must still pass its own required GitHub CI. Individual PR success is not transferred to this combined head. Final CI will be attached to the integrated PR after this report is incorporated, preserving the recorded local failure and avoiding a report-update/CI cycle.

### Exact command transfer and independent packaging review

The original [command coverage record](commands/validation-and-coverage.json) preserves the earlier authoring heads and tool availability. The final transfer revisions below additionally repair the workflow context error. Their native runtime repairs are unchanged. Both exact result trees were reconstructed from public source and passed their actual-source native suites. The subsequent target-build results are separately recorded below; deployment is not inferred.

| Candidate | Final local commit | Verified tree / evidence |
| --- | --- | --- |
| Mongla transfer package | `d725e43114c172153de274da39382b3cb82a940c` | Tree `4abfb1ed44b83237a22f4ddc4d0b4eb0955b0f69`; [43 identity/policy tests](commands/transfer-identity-and-policy.log). [Mongla #558](https://github.com/fh1m/mongla_ws/pull/558), public head `b10eacd190b7449d496162b0eb0233180877052d`; all three target jobs passed on tested merge `d76535e8f31012bbb72a875b3eda840e6f7bb5e2`. |
| Board proposal | `a707fab9e3302595b14a0ab23518531e129bdd4a` | Tree `a3ead66b0fd330355d09d2e72f1090f4964e840f`; [reconstruction record](commands/transfer-board-final/candidate.json), [all 11 native families](commands/transfer-board-final/native-regressions.log). |
| Bridge proposal | `1489c58a3750e79a85e19bc1c78914ef6ecb3b0e` | Tree `378feed1725c9a86e6936ae03601e7183a87ebc0`; [reconstruction record](commands/transfer-bridge-final/candidate.json), [five schedules](commands/transfer-bridge-final/native-regressions.log). |

[Actions run 46531803703](https://github.com/fh1m/mongla_ws/actions/runs/46531803703) passed native reconstruction, regression, compilation, backend-symbol and artifact-retention steps for all three targets. [Parsed job/artifact metadata and source/compiler/link excerpts](commands/target-build-results.json) retain the tested merge, native source trees, artifact IDs, archive digests and expiry metadata. The archives remain in Actions; this report does not copy binaries.

| Target | Linked backend check | Compiler-reported RAM / flash bytes | Retained build artifact |
| --- | --- | ---: | --- |
| Default board, `esp32doit-devkit-v1` | `thruster_link::send(` | 81,292 / 941,537 | [Default image and build evidence](https://github.com/fh1m/mongla_ws/actions/runs/46531803703/artifacts/15432855822) |
| Board RMT, `esp32-rmt` | `dshot_out::begin()` and `rmt_write_items` | 81,820 / 945,113 | [RMT image and build evidence](https://github.com/fh1m/mongla_ws/actions/runs/46531803703/artifacts/15431432501) |
| Bridge, `groundstation-esp32` | `LoRaClass::begin(` | 21,924 / 252,266 | [Bridge image and build evidence](https://github.com/fh1m/mongla_ws/actions/runs/46531803703/artifacts/15431312512) |

These are compiled sizes, not measured runtime memory headroom, latency, trigger timing or power. No target was flashed or actuated by this follow-up.

An independent review of the transfer helper also reproduced a path-collision defect before publication: choosing an evidence directory equal to an existing refused destination overwrote its `candidate.json` in the failure handler. The [isolated observation](commands/transfer-path-collision-observed.log) used only a disposable fixture and ran no network or candidate code. The final helper refuses equality, ancestry and symlink overlap among source, destination and evidence paths before creating directories or writing records. Six regression cases preserve existing destination content and source cleanliness. The independent original collision probe [also passes against the final helper](commands/transfer-path-collision-after.log), preserving the existing file. This is a repaired defect in the newly prepared audit tool, separate from the vehicle findings above.

### Access and coordination scope

Mongla PR publication and Actions execution succeeded through the connected route. Canonical board/Bondor write requests and the user-permissions endpoint returned HTTP 403; organization membership enumeration returned an empty list within that limited integration view. Those responses do not disprove the user's organization ownership, and they do not confirm that this connector can write through it. Canonical changes therefore remain review candidates carried by #558. Ongoing work was coordinated in [the existing #508 thread](https://github.com/fh1m/mongla_ws/pull/508#issuecomment-7294496996); later main-branch changes do not silently replace this report's frozen audit bases.

## Evidence integrity and reproduction

[manifest.json](manifest.json) records every copied artifact's relative destination, original capture filename, byte count and SHA-256. Files were copied as bytes; failing output and collection errors were not edited into clean logs. The manifest excludes itself and this authored report. Raw pytest traces contain trailing whitespace; preserving those bytes makes an unfiltered `git diff --check` report raw `.log` lines. Authored Markdown and JSON are checked separately rather than rewriting the failing evidence. [Navigation coverage](navigation/coverage.json) and [parent control coverage](control/coverage.json) are generated from frozen Git blobs and explicit read lists; capture, command and recorder coverage JSON files are preserved original records. Full source, vendored trees, binaries and patches are left in their owning repositories and PRs.

The evidence protocol is non-mutating with respect to authoring branches and hardware:

1. Record the exact source commit and tree, selected tests, dependencies, substituted boundaries and exit status before interpreting a result.
2. Use a separate disposable checkout for a negative control. Keep the candidate's new tests and restore only the named runtime file from the recorded base. Restore or recreate that disposable checkout between controls. Do not replace files in a live authoring worktree or move its branch.
3. Require a behavior assertion to fail on the old implementation and pass on the repair. Preserve import/collection failures separately. Positive controls establish that the fixture can observe an already-correct case.
4. Run the candidate's ordinary required CI, recording the exact tested head. Do not infer transport, scheduling, target builds, physical measurements or performance from a smaller source test.
5. Save raw output first, then hash the saved bytes. Later CI results should be appended as new artifacts with explicit revisions and statuses; do not overwrite the original failing controls.

From this directory, the copied bytes can be checked without changing them:

```sh
python3 - <<'PY'
import hashlib
import json
from pathlib import Path

root = Path('.')
record = json.loads((root / 'manifest.json').read_text())
for item in record['artifacts']:
    data = (root / item['path']).read_bytes()
    assert len(data) == item['bytes'], item['path']
    assert hashlib.sha256(data).hexdigest() == item['sha256'], item['path']
print(f"Verified {len(record['artifacts'])} artifact hashes")
PY
```

The code regressions live with their repairs. To reproduce the broad pure-Python checks after installing their declared dependencies, run the following from the corresponding candidate checkout:

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q \
  src/mongla_localization/test/test_retro.py \
  src/mongla_localization/test/test_inekf.py \
  src/mongla_localization/test/test_inekf_jacobians.py \
  src/mongla_localization/test/test_nis_gate.py

PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q \
  src/mongla_control/test/test_param_replies_survive_concurrency.py \
  src/mongla_control/test/test_srot_tx_lock.py \
  src/mongla_control/test/test_srot_fc.py \
  src/mongla_control/test/test_srot_safety.py
```

The intentionally narrow evidence supports review of these changes and identifies the next work. Completion of this report does not close the physical qualification issues or establish an empty remaining bug set.


## Addendum: full ROS fixture failure and correction

After the earlier immutable CI snapshots, both ROS jobs for [PR #557 at `3c957acb76639498c5a3bc2b3f20a0823088a7ef`](https://github.com/fh1m/mongla_ws/pull/557) failed in [run 46531591232](https://github.com/fh1m/mongla_ws/actions/runs/46531591232). Each job reported **one failure, 6,587 passes and 81 skips**. The [preserved failure/status excerpts](control/flare-initial-ci-failure.json) identify `test_a_reboot_is_detected_once`: its minimal `_FC` fixture lacked `_flare_lock` and the other flare fields added to the production `SrotFC` constructor. The [local reproduction](control/flare-fixture-before.log) fails the same way. This initial full-ROS run did not pass.

The correction changes only `test_port_guard.py`: initialize the fixture's flare state, seed an existing order and assert that reboot clears the cohort, tick, ambiguity and last order. It adds 16 lines, removes no assertion and changes no runtime code. The [focused local run passes 33 tests](control/flare-fixture-after.log). The updated authoring head is `38e941924bad935f5247d013352913d20a5250cd`; public PR head is `bc597790f268b7a00f98c03254da48d484e3704b`, tree `985e0dc3ea747ed027efc847f7798e848acadaed`. Its full CI rerun is **pending**, and the former head and failed result remain in the publication ledger's revision history. Local focused success does not replace that required rerun.

The same fixture-only correction was incorporated into combined source head `be8721210158e56bf41b857ed44e719c603ddd15`, tree `b39e4966da3b2084560456f6eb1a4d56b0f31ddc`. Its [follow-up record](combined/reboot-fixture-followup.json) and [33-test output](combined/reboot-fixture-followup.log) are later evidence. Earlier combined records remain attached to their original `d84fae9405cf8850a8a719a156c519c54020b0a7` tree, including the failed local integrity gate. Required integrated GitHub CI remains pending. The fixture correction does not change the native board/bridge trees or their three successful target builds.

## Addendum: Bondor desktop build and declared tests

The desktop app was checked in an isolated checkout at bridge candidate `1489c58a3750e79a85e19bc1c78914ef6ecb3b0e`, tree `378feed1725c9a86e6936ae03601e7183a87ebc0`. Its `bondor` subtree `0e7723ccac658e945858a5ba5732b7352af33c21` is identical to the adopted `8a61ecf8d3c4f7b0359a957b7f800069e82f3c59` source. [Source/runtime identity](commands/bondor-desktop/source-and-runtime.json), [locked dependencies](commands/bondor-desktop/locked-direct-dependencies.json) and the [validation summary](commands/bondor-desktop/validation-summary.json) retain the provenance and artifact hashes.

| Executed phase | Result and retained output |
| --- | --- |
| Clean `npm ci`, including native serialport rebuild | Passed; [installation log](commands/bondor-desktop/npm-ci.log) |
| Both TypeScript targets | Passed; [typecheck log](commands/bondor-desktop/typecheck.log) |
| All 15 declared Node tests | 15 passed, zero failed, zero skipped; [test log](commands/bondor-desktop/tests.log) |
| Production electron-vite main, preload and renderer build | Passed; [build log](commands/bondor-desktop/build.log) |

These runs used Node 24.22.3/npm 11.19.1 on Linux x86_64. The UDP tests use real local codec fixtures addressed to `127.0.0.1`; serial and renderer-store boundaries are mocked. Tracked source and the lockfile are unchanged, and per-phase exit status and log hashes are retained beside the logs. This closes the local desktop build/test execution gap for that exact app subtree. It does not establish GUI operation, application packaging/signing, renderer-crash recovery, a vehicle connection or a full-load mission. No GUI, physical serial port or vehicle was opened, and known Bondor lifecycle work remains open.
