# Publication and implementation map

This index distinguishes **published work** from **implemented or hardware-qualified work**. All requested audit output has a GitHub destination; open acceptance work remains open.

## Current review branches and proposals

| Destination | Work and dependency |
|---|---|
| [PR508](https://github.com/fh1m/mongla_ws/pull/508) | Recovered host implementation plus deeper ROS fixture/evidence repairs. Runtime follow-up commit e351810f; exact foreign-patch classification follows. Requires the explicitly verified board candidate, not unmodified board main. |
| [PR512](https://github.com/fh1m/mongla_ws/pull/512) | Recovered 64-file board proposal and canonical transfer package. Updated head 65b4a829 passed full ROS/integrity/contract checks in this continuation. |
| [PR513](https://github.com/fh1m/mongla_ws/pull/513) | ESC qualification handoff. New full1,008-image build and metadata patch are linked from this deeper package. |
| [PR514](https://github.com/fh1m/mongla_ws/pull/514) | Configurator commissioning handoff. New actual production/protocol/browser and flasher build evidence is included here. |
| [PR524](https://github.com/fh1m/mongla_ws/pull/524) | Final CAD/stereo/ecosystem review and complete historical archives. Updated head 877cff1d passed full ROS/integrity/contract checks. |
| [PR531](https://github.com/fh1m/mongla_ws/pull/531) | Two-file explicit XFeat HEF fallback fix and 10 regression cases, based on main; issue530. |
| [PR532](https://github.com/fh1m/mongla_ws/pull/532) | Honest receipt-age benchmark and 15 regressions; stacked on PR508; full-load owner522. |
| This deeper audit PR | Source/build/graph/controls/hardware reports, native board regression, ESC metadata patch, raw evidence and owner update packets. |

## New findings and research workstreams

| Issue | Scope | Disposition |
|---|---|---|
| [525](https://github.com/fh1m/mongla_ws/issues/525) | Calibration mutex miss can invert the commanded direction while armed | Confirmed real-source fault injection; canonical board implementation still required |
| [526](https://github.com/fh1m/mongla_ws/issues/526) | External assembler incorrectly attributed to Windows archive | Two-file tested ESC metadata patch in firmware/patches; canonical transfer required |
| [528](https://github.com/fh1m/mongla_ws/issues/528) | Bounded INDI/INDI-QP qualification | Primary-source/code research, numerical references and admission tests; no flight activation |
| [529](https://github.com/fh1m/mongla_ws/issues/529) | Invalid capture-time evidence in ladder/fusion | Bounded downstream correction in PR508; source-intake and complete clock policy remain open |
| [530](https://github.com/fh1m/mongla_ws/issues/530) | Explicit HEF initialization failure loses ONNX anchor fallback | Implementation and regression in PR531 |
| [533](https://github.com/fh1m/mongla_ws/issues/533) | Repeated SIGINT interrupts manager disarm confirmation/teardown | Two genuine launched-software reproductions; no physical armed outcome claimed; focused correction/acceptance planned |

Issue 527 was an accidentally duplicated assembler-provenance handoff and is closed as a duplicate of 526. It is not counted as another finding.

## Existing owners retained

| Family | Existing owner(s) | New evidence or plan |
|---|---|---|
| Final hull/geometry | Mongla495/507, board82 and PR39/84 | Actual final matrix, failure ranks, independent optimization oracle, native regression, previous CAD clearance findings retained |
| Output progress and stop | board PR75, board41/47/51/60/67/71 | Whole output-task reproduction; resolved library/SDK blocking; physical stop/kill/boot/PIO-init tests |
| Startup and maintenance admission | board42, board6/47 and PR75 | Refuse task/mutex/PIO initialization failure; require current maintenance authorization instead of treating lock failure as disarmed or calibration-inactive |
| Pico command/configuration coherence | board62 and PR75, Mongla501/503 | Atomically publish command timestamp and demand, avoid unsigned timeout underflow, validate complete finite configuration snapshots and generations |
| Actuator state/qualification | Mongla509/510/511, board28/62 | All1,008 source images; RPM sign/age limits; seven-slot installed settings/force/current/reversal evidence |
| Configuration and operations | Mongla501/503 and earlier request identity work | Coherent generations, boot-scoped operations, cancellation and queryable terminal outcomes |
| Sensor/vision time and identity | Mongla502/504/515, board44/80 | Capture/acquisition provenance, camera trigger/exposure tests, effective configuration hashes and invalid-time refusals |
| Metric stereo/flow/navigation | Mongla516–521/523, existing altitude50 | Wet metric geometry, independent floor height, lever arms, mono/color handoff, correlated fusion and measured verbs |
| Full workload and models | Mongla522, existing model/evaluation work | Honest receipt bench, causal decision/output trace plan, compatible Hailo toolchain candidates and task-level held-out evaluation |
| INDI historical claims | Mongla469/470, related board28 | Dimensional correction confirmed; old comparative verdicts and two unsupported numeric assertions remain withdrawn |
| Reproducible installed release | Mongla96/482/504/511 | Extend existing release manifest/doctor, observed hardware identities and accepted configuration records |

The canonical board handoff also carries these specific source findings: unchecked task/mutex allocation; `MAG_ALIGN`, DCD saving and `canArm()` fail-open decisions on unavailable or stale state; Pico timestamp ordering and non-coherent configuration. Their acceptance requires injected allocation/lock failures, arm-transition races, timestamp wrap/concurrent reception, and configuration rejection with unchanged prior valid state. Board PR28's load-cell measurement request remains useful, but its historical numerical controller comparisons must be revalidated against corrected units and plant dynamics before being used as evidence. These are explicit transfer notes in the Mongla handoff, not claims that canonical issues have already been updated.

Cross-repository numbers in this table refer to `Compasless/srot-control-board` when prefixed `board`; all other numbers refer to `fh1m/mongla_ws`. Detailed ready-to-transfer canonical comments are in the firmware and controls JSON packets. They are submitted here under the user-authorized fallback; they have not silently been posted to inaccessible repositories.

## Historical reconciliation

The retained 24 finding/disposition JSON files contain 76 distinct titles. 73 matched published issue titles directly, two were manually matched to corrected wording in issues 431/435, and the retained unsupported-clock diagnostic is now covered by 529. The result is 76/76 mapped records, 74 distinct issue owners, zero unmapped title records.

The original 73-item disposition ledger covers issues428–500. Its 68 prepared corrections are in the recovered implementation/handoff PRs; the deferred test-reporting items 479/480/486 already have issues; allocation 495 has an explicit design/test workstream; conditional ClockMap hardening 500 remains identified as conditional rather than invented production concurrency. The four design proposals 501–504 and provisioning corrections 505–506 are also published. The 13 final-CAD/camera/ESC integration issues from the prior pass remain 507, 509–511 and 515–523.

“Mapped” means the finding and its proposed work can be reviewed on GitHub. It does not mean the issue was fixed, merged, deployed or proven in water. This package's source/graph coverage and limitation sections are the authority for what was actually inspected and executed in the deeper pass.
