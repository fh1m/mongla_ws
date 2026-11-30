# Validation results and provenance

Reconciled on 30 November 2026 against the saved logs in this directory and the linked subsystem records. **The latest focused recovered-host run passed 105 tests. A complete workspace-suite pass, ROS integration pass or vehicle-readiness result is not claimed.** The earlier broader run remains recorded with its original failures; later focused checks do not rewrite that run.

## Source identity and static checks

| Item | Recorded identity or result |
|---|---|
| Reviewed host baseline | `b112893ee5ae35587038a8e892e27bb26b6c735c` |
| API-created host recovery commit | `c4cbaedd6c83fc40a18930dd1d037e498afb4bef`, parented directly on the reviewed baseline |
| Exact recovered source tree | `a38ed723261542c89f9d6f08df7b2faa0244a690`; the recovery commit's tree matches this identity |
| Recovered host changes | 218 changed paths across the three canonical host patches; 183 changed Python files parsed successfully with the Python AST check |
| Diff hygiene | `git diff --check` passed during recovery validation |

Tree identity verifies recovered source bytes; it does not verify runtime behavior. The historical patch metadata, exact-source reconciliation and original validation artifacts are preserved under [recovery/](../recovery/), including [the historical integrity review](../recovery/historical_final_integrity.md). The 183-file syntax check is distinct from importing those modules, generating ROS interfaces, launching nodes or executing their behavior.

## Current recovered-host runs

| Saved log | Observed result | Interpretation |
|---|---|---|
| [recovered_control_full.log](recovered_control_full.log) | **1,406 passed, 42 skipped, 6 failed**, 138.72 seconds | Initial broader recovered-control run. Despite the filename, this is not a whole-workspace passing result. Four failures require the unavailable ROS Python environment; the other two are reconciled below. |
| [recovered_smoke.log](recovered_smoke.log) | **98 passed**, 0.93 seconds | Initial focused selection. It overlaps the later focused rerun. |
| [recovered_author_guard.log](recovered_author_guard.log) | **6 passed**, 0.47 seconds | Author-guard rerun against the actual publication commit identity. These six checks also appear in the latest focused selection. |
| [recovered_pinned_smoke.log](recovered_pinned_smoke.log) | **105 passed**, 1.41 seconds | Latest focused result using the pinned dependency environment. It repeats the original 98 checks plus six author guards and one protocol guard; these are not additional unique passes to add to the previous rows. |

The logs preserve pytest outcomes and failure traces. Where a full invocation or selection was not recorded in the packaged log, this note does not invent one. The 105-pass selection is a focused rerun, not a rerun of all 1,454 cases accounted for by the initial broader summary.

### Reconciliation of the six initial failures

**Four ROS-dependent checks remain uncompleted.** All four fail while importing `mongla_planner.client` because `rclpy` is absent:

- `test_failures_are_visible.py::test_a_failed_verb_logs_at_WARNING_not_INFO`
- `test_failures_are_visible.py::test_a_successful_verb_still_logs_at_INFO`
- `test_failures_are_visible.py::test_the_failure_line_is_visually_distinct`
- `test_motor_test_verb.py::test_a_long_test_is_not_truncated_by_the_client_backstop`

These are environment-blocked checks, not passes. Their intended behavior still needs execution in the built ROS workspace. The 42 skips likewise remain skips, with no conversion into demonstrated coverage.

**The author-guard failure came from a temporary local recovery commit.** The initial checkout contained a temporary local author/committer identity that differed from the actual API-created, owner-authored publication commit. The recovery checkout was made to mirror commit `c4cbaedd6c83fc40a18930dd1d037e498afb4bef`, preserving the exact recovered source tree above. The guard itself was not changed. Its six checks then passed, as retained in the separate rerun log and latest focused run.

**The protocol-guard failure exposed a dependency mismatch.** The initial environment used pymavlink **2.4.50**, whose `SYS_STATUS` schema includes extended-health fields that the repository's pinned **2.4.49** schema does not expose. `test_sys_status_extended_health_is_not_readable_on_this_pymavlink` correctly detected that mismatch. The later environment uses the repository pin, and the unchanged protocol guard passed within the latest focused selection. This validates the pinned configuration; it does not establish compatibility with an unreviewed dependency upgrade.

### Pinned environment used by the latest focused run

Installed distribution metadata under `test_deps_pinned` records:

| Dependency | Installed version / constraint |
|---|---|
| pymavlink | **2.4.49** |
| pytest | **8.4.2**, satisfying `<9` |
| NumPy | **1.26.4**, satisfying `<2` |
| opencv-python-headless | **4.10.0.84** |
| pyserial | **3.5** |

This dependency environment is not a built ROS installation and does not supply the missing `rclpy` checks, Hailo hardware or target firmware toolchains.

## Separate baseline and historical evidence

The host workstream's [baseline validation record](../host/validation.md) reports **113 passed, 2 skipped and 1 import failure** on the unmodified baseline. Its failed lever-arm node-integration check also needs `rclpy`. The executed pure tests cover existing optics, flow, timing and frame helpers; they do not prove the recovered branch or a production stereo/trigger path. The [mission recorder result](../host/mission_gate_reproduction.json) separately reproduces the existing full-mission prerequisite defect without ROS or hardware; reproducing that defect is not a passing mission.

The archived [historical combined-control log](../recovery/historical_integration_control_gate.txt) reports **1,434 passed, 14 skipped and 1 deselected**, in 124.75 seconds. The last count is **deselected, not failed**. This came from the earlier environment and is not a fresh result of this recovery. The [historical integrity review](../recovery/historical_final_integrity.md) records three additional real-ROS tests ignored outside that skip summary and explains the skip categories. The separate historical skip inventory reran overlapping cases; it must not be added to the historical total.

Counts from baseline, recovered source, focused reruns and historical archives have different scopes and environments. They are intentionally kept separate rather than combined into an inflated pass count.

## Firmware, ESC, configurator and CAD evidence

The [firmware verification record](../firmware/verification.json) pins each audited repository SHA and records the actual commands and outcomes. Its [package provenance](../firmware/PACKAGE_PROVENANCE.md) explains source versus packaged artifact hashes.

- **ESC firmware:** 34 repository source/compiler/HEX policy tests passed. This is not a new full 8051 target build or an energized-motor test.
- **Configurator:** dependency installation and build passed; seven tests passed against the 1,008-target catalog, including simulated flash/readback/protocol paths. Browser QA was blocked before browser launch because the required executable was unavailable. It did not pass visual UI QA.
- **Board reproducer:** selected actual C++ source fragments compiled with the host compiler and reproduced the stale-direction and EDT-refreshed stale-RPM findings under simulated telemetry. This did not build or execute an ESP32/RP2350 binary.

The [CAD validation summary](../cad/validation_summary.txt), [geometry results](../cad/geometry_validation.log) and [clearance results](../cad/clearance_validation.log) belong to the supplied STEP with SHA-256 `8ca3353b13bc8c8e222f825bc54e07870ecb40ce0f708237940b1337530275b0`. They record complete assembly extraction/bounds agreement, seven coaxial motor/propeller lines, rank-six allocation and failure/origin checks, and checked Boolean interference results. The latter identify two suspect transverse propeller/duct assemblies; they are not a clean mechanical-clearance result. Four sampled rotor angles do not certify continuous rotational clearance. Normalized allocation calculations are not measured thrust authority, and the illustrative optics inputs are not measured camera calibration.

## Unperformed release gates

| Gate | Evidence still required |
|---|---|
| Complete host software validation | Execute the required suites on the exact proposed source and pinned dependencies, including the four unresolved ROS checks and the separate baseline node-integration check as applicable. Preserve all skips/exclusions and the actual command selections. |
| ROS/DDS integration | Build generated messages/actions with the deployed ROS distribution; launch the real graph; exercise QoS, callbacks/executors, cancellation, reset, lifecycle and cross-package data consumption. |
| Target firmware | Build actual ESP32/RP2350 configurations and the required complete 8051 ESC targets; check memory/timing and cross-repository protocol compatibility. Host shims and catalog tests are insufficient. |
| Physical control and electrical behavior | Verify installed identities/settings, power integrity, kill/OFF precedence, serial loss/reboot, DShot timing, RPM provenance, custom-thruster force/current/thermal response and measured stopping/saturation limits. No flashing or motor energization occurred in this review. |
| Camera and timing | Obtain exact module/lens/trigger specifications, measure three-stream USB behavior and actual exposure timing/clock correspondence, reject invalid pair association, and calibrate the assembled housing and sensor transforms. |
| Hailo and complete workload | Compile and validate the exact model artifacts for the deployed Hailo toolchain; measure capture-to-control age, memory/USB/serial/Hailo load, thermals and dropouts while all three cameras, recording and autonomy run together. |
| Mechanical and wet qualification | Inspect the manufactured rotor/duct clearances over full rotation, seals/pressure/material behavior, buoyancy/trim and final mass/CG/CB. Independently validate wet stereo/flow scale, estimated trajectories and complete physical task outcomes on the final hull. |

Publishing the recovered changes and design documents does not satisfy these gates. This note reconciles existing records only; no additional tests or hardware operations were performed while writing it.
