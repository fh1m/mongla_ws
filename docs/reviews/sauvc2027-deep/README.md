# Mongla SAUVC 2027: deeper build, graph, timing and control audit

**Submission: 1 December 2026, Asia/Dhaka.** This continues [the final-CAD review, PR524](https://github.com/fh1m/mongla_ws/pull/524). The accepted vehicle remains the final seven-thruster build with two side roll thrusters, two triggered DECXIN AR0234 front cameras and a free-running GXVISION S1MO3 monochrome downward camera on Kutum. No main branch was changed, no PR was merged, and no hardware was flashed or actuated.

The useful result is a set of reviewable implementations, executable reproductions and measurable engineering plans. Successful builds are kept separate from live software tests, numerical references and physical qualification. **This is not a claim that the final three-camera vehicle has been run in water or met its full-load timing budget.**

## Start with these decisions

1. **Repair the installed output chain before trusting a control-rate claim.** A real-source output-task reproduction keeps sending an old armed demand after the producer stops or the demand mutex becomes unavailable. Existing board PR75 owns that repair. A newly reproduced calibration-lock miss changes a previously negative direction to positive while logically armed: [issue525](https://github.com/fh1m/mongla_ws/issues/525).
2. **Keep the final seven-thruster geometry and finish its allocation contract.** The host's normal-equation solver still rejects a rank-six 6×7 matrix. Rank-revealing QR/SVD and remaining-authority diagnostics belong to existing [issue495](https://github.com/fh1m/mongla_ws/issues/495). Board PR84's narrow nullspace improvement is independently confirmed against an LP oracle; do not discard useful existing work.
3. **Preserve the ladder and DSL, repair evidence admission.** The recovered host PR508 now has coordinated firmware-candidate CI, migrated generated-message fixtures and bounded timestamp-admission fixes. Optional anchor fallback is separately fixed in [PR531](https://github.com/fh1m/mongla_ws/pull/531). Latched model configuration, stale frames and unknown payload outcomes must not gain authority by being renamed or freshly delivered.
4. **Measure the endpoint actually observed.** [PR532](https://github.com/fh1m/mongla_ws/pull/532) improves header-event-to-subscriber receipt evidence; it does not pretend to measure exposure, controller consumption or output application. Full final-rig load and causal tracing remain [issue522](https://github.com/fh1m/mongla_ws/issues/522).
5. **Treat INDI as a qualified research path.** DFKI's 2024/2026 work motivates [issue528](https://github.com/fh1m/mongla_ws/issues/528). Measured effectiveness, actuator reversal, acquisition timing, covariance, rank and solver deadlines come before activation. The existing mission language and single command owner stay intact.

## Evidence index

| Read this | Contents |
|---|---|
| [Firmware build matrix](firmware/BUILD_RESULTS.md) | All 8 declared MCU builds, all 1,008 ESC variants, configurator production/protocol/browser checks, exact toolchains and unresolved physical gates |
| [Scheduling and output faults](firmware/SCHEDULING_AND_OUTPUT_FAULTS.md) | Actual task topology, priority/blocking paths, watchdog distinctions, producer freshness, mutex-direction reproduction, timing/identity/trigger acceptance |
| [Host and ROS graph](host/README.md) | Generated interfaces/build, repaired contracts, live and source-derived graph coverage, test migration and remaining workload/physical limits |
| [Controls report](controls/README.md) | Final CAD matrix, all 128 availability masks, QR/SVD and constrained reference, native board PR39/84 comparison, bounded regression patch |
| [DFKI primary-source review](controls/research.md) | Exact papers and pinned author implementation, magnitude versus rate constraints, weighted versus strict priorities, model/timing requirements and inaccessible material |
| [Installed identity and hardware](system/INSTALLED_IDENTITY_AND_HARDWARE.md) | Extend existing manifest/device ownership; three-camera identity, seven-station commissioning, power/USB/thermal/altitude/trigger proposals |
| [Perception and full workload](system/PERCEPTION_AND_FULL_WORKLOAD.md) | Evidence contracts, detector/stereo/tracker/VIO comparisons, full-load timing methodology and competition failure cases |
| [Anchor fallback reproduction](anchor-fallback/README.md) | Historical conditional observation now reproduced on main and PR508, narrow fix, negative/positive tests and deduplication |
| [Deterministic CI boundaries](ci-boundaries/README.md) | Two reproduced fixture schedules, strong mutation controls and a bounded two-test-file correction in PR508 |
| [Historical reconciliation](validation/historical_findings_title_reconciliation.json) | All 76 distinct retained title records mapped to 74 published issues; no unmapped record |
| [Publication map](PUBLICATION_MAP.md) | Where each fix, proposed transfer and unresolved qualification item can be worked on |

## What this pass actually established

| Question | Established evidence | Limit |
|---|---|---|
| Do declared board/flasher targets build? | 8/8 compiled and linked: ESP32, RP2350 and second board on main and recovered tree; both flasher variants | Linker memory sizes are not dynamic stack/heap or schedulability evidence |
| Does every ESC variant assemble and match expected policy? | 1,008/1,008 whole-image fingerprints and fixed3D checks pass | Actual installed targets, commutation, force, current, thermal and reset behavior remain unmeasured |
| Does the configurator software work in its simulation? | Production build, 7 protocol tests and browser QA pass | Serial ports were simulated; four flasher slots are not the vehicle's seven-station map |
| Does the recovered host build against real ROS? | All 8 Jazzy packages generated and built; real DDS and launched-graph/action suites executed | Audit environment differs from target Kutum; final camera/Hailo workload was not available |
| Does PR84 use the final geometry's redundancy correctly for its objective? | 729 normalized demands match independent maximum uniform-direction LP scale within 7.98e-8 | This does not prove all rank-loss, asymmetric-force, reversal, priority or deadline cases |
| Is a plain minimum-norm solution enough? | It unnecessarily reduces 96 of 128 feasible unit-box corners; worst retained scale 0.666680485 | Declared normalized-force arithmetic, not measured motor thrust |
| Can the benchmark distinguish unusable stamps? | 15 offline cases plus actual Jazzy DDS retained invalid/future/reset evidence and refused a budget pass | Synthetic images; no physical exposure, controller-consumption or output timing |
| Is the final AUV mission-ready? | Dependencies, source defects, tests and measurable admission gates are recorded | Installed hardware, geometry/polarity, full-load age, braking, buoyancy and water trials still required |

The [time-scoped CI snapshot](validation/CI_STATUS.json) records successful full Humble/Jazzy runs for PR531 and PR532. At the recorded PR508 head, Jazzy passed and Humble retained two timing-sensitive fixture failures; their exact log is preserved and the deterministic two-file correction is published in PR508 at `de0051017c11354cf958a319ed54a3320f9b3697`, and the [fresh full CI results](validation/CI_FOLLOWUP_PASSED.json) now pass: 6,210 tests per distro for PR508 and 6,225 per distro for PR532. PR532 carries the same correction at `c01a27c9e1266a9216501e36adf1de88f72cd24a`. Later PR checks and comments are the authority for newer heads. The 80 explicit full-suite skips are not counted as passing tests.

The numerical suites are different experiments and are not added into one inflated test total. Failed initial runs, dependency/provisioning failures and superseding successful runs remain identified. Two physically unjustified historical bench performance assertions are explicitly withdrawn under #469/#470 and are counted separately from passing checks.

## How to use this work

Review PR508 as the coordinated recovered runtime proposal, with its exact firmware patch and behavior revision 15. It is not a claim that canonical board main already implements revision 15. Review PR531 independently against host main. Review PR532 as a three-file change stacked on PR508. Transfer the two bounded firmware-side patches from this package into their canonical repositories: the native final-CAD regression stacked on board PR84, and the ESC assembler-provenance metadata correction. Their base revisions, patch hashes and validation limits are included.

Canonical Compasless writes were unavailable in the existing session. The user explicitly authorized Mongla as the fallback, so reports, patches and ready-to-copy thread updates are submitted here. [Firmware transfer bodies](firmware/issues_and_updates.json) and [controls transfer bodies](controls/issues_and_updates.json) retain existing owners; they are not represented as comments already posted to canonical repositories. Existing Mongla issues receive the relevant evidence links. The final Mongla comment bodies are in [the prepared owner updates](validation/existing_mongla_updates.json); they clarify that the generated ESC ZIP remains a locally reproduced image archive while its hashes and build evidence are submitted here.

The previous mechanical interference and wet-stereo baseline findings remain in PR524/issues 507 and523. This audit does not silently close those earlier prerequisites. New hardware should be selected to supply a missing observation or enforce a fault boundary, then tested against that purpose. An extra sensor or a newer model does not by itself complete a mission capability.

## Reproduction and integrity

Each subreport contains its exact commands and pinned inputs. Package manifests retain raw CSV, log and patch bytes. Exact `.gitattributes` entries acknowledge CSV CRLF and the whitespace that is part of unified-diff context; no firmware patch was rewritten to make a style check pass. Offline research/archived tests have exact, explained collection entries; production regressions remain in their proper collected test trees.

`PACKAGE_MANIFEST.json` hashes the submitted package files, excluding itself. The component submanifests identify every packaged file. [Packaging notes](PACKAGING_NOTES.md) record the minimal repository-policy corrections after the initial submission; raw results are unchanged. Build toolchains, downloaded vendor distributions, node_modules and ROS installations are not copied into the repository. Generated firmware images are identified by full hashes and reproducible build records; they are not advertised as a qualified flash release.
