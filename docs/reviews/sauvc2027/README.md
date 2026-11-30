# Mongla: SAUVC 2027 engineering review and implementation handoff

**Review snapshot: 30 November 2026. Build reference: the final seven-thruster CAD, including both side roll thrusters.** The body is built and the user expects water testing in approximately one week. This submission preserves earlier unpublished corrections and adds a current, code-grounded plan for the complete camera-to-thrust chain.

The immediate priorities are to check the two transverse propeller clearances, reconcile the seven physical motors with the eight-slot software, close outstanding arming/output-freshness defects, and establish trustworthy camera identity and timing. **The proposed three-camera stereo, trigger, navigation-consumer, and mission changes are not implemented or demonstrated by this documentation PR.** Passing offline tests is distinct from qualifying the assembled vehicle.

## 1. Submission index and status

| Deliverable | Where to review | Status |
|---|---|---|
| Recovered host corrections | [Mongla PR #508](https://github.com/fh1m/mongla_ws/pull/508); [recovery evidence](recovery/) | Submitted for review; 218 recovered host files across three interdependent patch sets. |
| Final CAD, clearance, allocation, baseline calculations | [CAD report](cad/README.md), inventories, scripts and figures | Measured from the supplied STEP; exact CAD collision finding published as [#507](https://github.com/fh1m/mongla_ws/issues/507). |
| Current host implementation audit | [Host code audit](host/host_code_audit.md) | Pinned-source findings; separates existing flow/estimation from absent production stereo. |
| Three-camera interface and control contract | [Integration design](host/three_camera_integration_design.md) | Proposed fields, ownership, commands, streams and acceptance gates. |
| Competition task implementation | [SAUVC 2027 mission plan](host/sauvc2027_mission_plan.md) | Verified rule trace plus proposed task transitions and physical completion evidence. |
| Perception/localization research | [Research choices](host/vision_research.md) | Primary-source shortlist and experiments; no new model is claimed deployed. |
| Srot/Hengla, ESC and configurator findings | [Firmware review](firmware/REVIEW_SUMMARY.md); [PR #512](https://github.com/fh1m/mongla_ws/pull/512), [PR #513](https://github.com/fh1m/mongla_ws/pull/513), [PR #514](https://github.com/fh1m/mongla_ws/pull/514) | Separate submitted draft handoffs in Mongla for later canonical-repository transfer. |
| Executed checks and limitations | [Validation artifacts](validation/), [host validation](host/validation.md), [firmware verification](firmware/verification.json), [CAD validation](cad/validation_summary.txt) | Results retain their source, environment, and physical limits. |

Canonical branch creation returned **403 `Resource not accessible by integration`** for `Compasless/srot-control-board`, `Compasless/srot-esc-firmware`, and `Compasless/srot-esc-configurator`. The user authorized Mongla handoffs for later transfer. These are separate submissions, not changes to the canonical main branches:

- **Srot/Hengla recovered patch and firmware contract:** [Draft PR #512](https://github.com/fh1m/mongla_ws/pull/512); new RPM-direction finding [#509](https://github.com/fh1m/mongla_ws/issues/509).
- **Custom ESC qualification and telemetry contract:** [Draft PR #513](https://github.com/fh1m/mongla_ws/pull/513); release/EDT/reversal qualification [#510](https://github.com/fh1m/mongla_ws/issues/510).
- **Configurator commissioning/provenance contract:** [Draft PR #514](https://github.com/fh1m/mongla_ws/pull/514); seven-thruster bank-scoped manifest [#511](https://github.com/fh1m/mongla_ws/issues/511).
- **Master engineering review:** this review branch, `review/sauvc2027-final-cad-system-plan`, packages the reports, reproducible geometry, historical corrections and current validation evidence together.

### New final-hardware integration issues

| Issue | Implementation or physical deliverable |
|---|---|
| [#515](https://github.com/fh1m/mongla_ws/issues/515) | Three verified camera identities, production capture and accepted stereo-pair provenance. |
| [#516](https://github.com/fh1m/mongla_ws/issues/516) | Wet-calibrated stereo target XYZ, covariance and invalidity semantics. |
| [#517](https://github.com/fh1m/mongla_ws/issues/517) | Front semantic identity to downward monochrome geometry handoff. |
| [#518](https://github.com/fh1m/mongla_ws/issues/518) | Navigation prerequisite and preservation of crossing evidence tiers. |
| [#519](https://github.com/fh1m/mongla_ws/issues/519) | Measured optical SE(3) transforms and final roll/tilt flow validation. |
| [#520](https://github.com/fh1m/mongla_ws/issues/520) | Acquisition-time stereo aiding and explicit shared-sensor correlations. |
| [#521](https://github.com/fh1m/mongla_ws/issues/521) | Metric actions with achieved-state and consumed-observation feedback. |
| [#522](https://github.com/fh1m/mongla_ws/issues/522) | Final-rig datasets and whole-workload latency/perception release gates. |
| [#523](https://github.com/fh1m/mongla_ws/issues/523) | Manufacturable, repeatable stereo housing and baseline decision. |

These issues preserve existing owners and prior negative experiments. The original JSON drafts remain in the evidence package; this table records their submitted destinations. [Publication records](publication.json) and [package hashes](PACKAGE_MANIFEST.json) provide the submission and artifact identities.

Nothing in this index authorizes a merge, flash, or deployment. Historical recovery documents retain the earlier “unsubmitted” and “never push” context as evidence; the current user subsequently authorized review branches and PR submissions. Their old publication statements are not the current status.

## 2. What was examined, and what the evidence means

| Source | Pinned baseline | Fresh review scope |
|---|---|---|
| `fh1m/mongla_ws` | `b112893ee5ae35587038a8e892e27bb26b6c735c` | Camera capture/profiles/identity, timing, optics, flow, localization, commands/uplink, mission transitions and recovered changes. |
| `Compasless/srot-control-board` | `db3004740a2a509f9cf39f7a74219f4a6fff8eae` | Srot hardware-facing Hengla firmware: mixer, arming, command/stream boundaries, Pico output/RPM/EDT and safety dependencies. |
| `Compasless/srot-esc-firmware` | `35ba14dc82552187a7e480828ea9adf29e3837b0` | Fixed-3D source behaviour, reversal/stop/thermal/telemetry lifecycle and qualification. |
| `Compasless/srot-esc-configurator` | `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f` | Firmware identity, flash/readback/settings verification, four-channel hardware boundary and commissioning records. |

The firmware review additionally inspected selected flasher, ground-station and bidirectional-DShot dependency paths, with their exact commits and narrower coverage recorded in its report. These were not complete new audits of those repositories or all vendored code.

The archived **2,126-tracked-file coverage ledger is historical**. Its reconciliation and original bundle are preserved in [recovery/](recovery/); it must not be described as 2,126 files freshly reread during this pass. The recovered host corrections comprise 70 control/runtime, 71 vision/localization, and 77 autonomy/interface files. Their dependencies require coordinated review. The separate 64-file board patch does not fix every current arming, mixer or Pico telemetry defect.

Evidence throughout the package is explicitly one of: **current source behaviour**, **recovered proposed code**, **measured CAD geometry**, **offline reproduction**, **proposed integration**, or **unperformed physical qualification**. The final host/board binaries, parameter stores and calibration installed in Kutum/Srot were not read from the vehicle.

## 3. Findings to resolve in implementation order

### Mechanical geometry and actuation

The STEP contains **72 solids, 59 unique definitions and seven motor/propeller pairs**, including the two side additions. Its envelope is **319.513 × 171.092 × 702.000 mm in CAD X/Y/Z**. The source hash and complete transforms are in the CAD inventory. The new stereo enclosure must be added to the final clearance model; it is not justified to treat the current envelope as the completed camera-equipped hull.

Two transverse shafts are offset **3.522211 mm** and **1.102531 mm** from their **39.0 mm-radius** duct bores. Propeller tip radius is **38.1 mm**, leaving only **0.9 mm** nominal concentric margin. Exact valid-BRep intersections confirm overlap: the first pair intersects in the exported orientation, and the second at sampled rotations. The [#507 finding](https://github.com/fh1m/mongla_ws/issues/507) distinguishes CAD evidence from as-built measurements and records Boolean corroboration independent of the render mesh. Verify physical concentricity, runout and unpowered full rotation before powered testing.

The ideal allocation is rank six with seven columns. Removing the sole longitudinal thruster or either transverse thruster reduces rank to five; removing one of the four other thrusters retains algebraic rank six but does not establish feasible bounded authority. Current firmware still assumes an eight-thruster vectored layout. Preserve the eight-slot protocol if needed, identify seven real outputs, and explicitly disable the spare slot. Measure force signs, thrust limits and pole count; do not infer them from CAD names. The geometry matrix is not a closed-loop stability proof.

### Board safety and telemetry truth

Existing joystick ARM/toggle paths bypass `canArm`; the recovered patch retains that path. Output-task watchdog, kill restoration, leak configuration and ESC/Pico reset recovery remain independent acceptance gates. A heartbeat does not establish that the output task is advancing safely.

Exact-source offline reproductions show two RPM defects: direction inference can remain stale after reversal when the required low-speed sample is missing, and temperature-only EDT traffic can keep old RPM eligible for PI integration. Separate link presence from sample-family freshness, represent unknown rotor direction, and integrate only against valid speed evidence. The custom fixed-3D ESC requires physical reversal, stall, stop and thermal qualification; its thermal protection default is disabled in the reviewed source.

### Vision, localization and mission semantics

Current host runtime configures `forward` and `downward`, with old device rules. A trigger-pairing helper exists, but only tests import it. Production board trigger/clock/vision consumers and a calibrated front stereo pipeline are absent. Existing flow, lock, monocular geometry and localization code should be extended deliberately. The opt-in MAVLink uplink also uses private field/frame meanings that require coordinated migration before a standard consumer can safely interpret them.

Use three verified physical identities, immutable capture/calibration generations, exposure-midpoint timestamps and uncertainty, accepted-pair identity, metric observations with covariance, and explicit board-consumer feedback. A transmitted packet, ACK or ROS topic is not proof that a controller used a valid observation. Downward flow needs an independently observed floor-relative scale; pressure submergence is not floor altitude.

The existing drum mission asks the downward camera to recognize blue, while the selected downward sensor is monochrome. Preserve front color identity through a deliberate handoff into downward geometry. Separately, the full mission can proceed after unconfirmed navigation and loses richer gate-crossing evidence in a boolean conversion. Later scoring tasks must depend on demonstrated navigation completion; full-hull passage requires the trailing hull to clear the gate plane.

### Stereo housing choice and research

Start with an adjustable **160–200 mm optical-centre baseline, nominally 180 mm**, then freeze it from underwater measurements. This is a trial recommendation, not an optimum derived from an unknown lens. A 180 mm baseline exceeds the main 150 mm end-body span before module widths and housing walls are added; the 319.5 mm total width includes occupied roll-thruster hardware.

The illustrative budget jointly assumes **800 px focal length, 1280 px processed width, and 0.5 px random disparity sigma**. At 180 mm baseline, disparity-only range sigma is **3.13 cm at 3 m** and **8.68 cm at 5 m**; at 0.5 m the disparity is **288 px**. These exclude calibration, refraction, timing, blur and mismatches. They are not purchased-camera accuracy claims or native-1920-mode parameters.

Commission bounded stereo geometry with the existing detector/flow/lock paths first. Calibmar and Pinax are relevant housing-calibration/correction candidates; SGBM is a useful measured baseline; FoundationStereo variants are initially offline comparators. Preserve previous rejected model experiments and require a new, explicit benefit before reopening them. Any VIO fusion must account for shared IMU/image information rather than double-counting it.

## 4. Preserve issue ownership

| Work | Existing owner / relationship |
|---|---|
| Final seven-thruster geometry and allocation | Mongla [#495](https://github.com/fh1m/mongla_ws/issues/495); board [#82](https://github.com/Compasless/srot-control-board/issues/82), [PR #39](https://github.com/Compasless/srot-control-board/pull/39), [PR #84](https://github.com/Compasless/srot-control-board/pull/84). Supersede the old five-DOF premise without claiming mapping/bounds are solved. |
| Configuration generation, acquisition age, typed operations, perception provenance | Mongla [#501](https://github.com/fh1m/mongla_ws/issues/501), [#502](https://github.com/fh1m/mongla_ws/issues/502), [#503](https://github.com/fh1m/mongla_ws/issues/503), [#504](https://github.com/fh1m/mongla_ws/issues/504). New consumers must implement these contracts. |
| Trigger timing and navigation uplink | Board [#44](https://github.com/Compasless/srot-control-board/issues/44), [#80](https://github.com/Compasless/srot-control-board/issues/80); update the old camera premise to the actual DECXIN pair. |
| RPM-family age and EDT lifecycle | Board [#62](https://github.com/Compasless/srot-control-board/issues/62); extend with the exact-source stale-speed reproduction. |
| Unified arming admission | Board [#6](https://github.com/Compasless/srot-control-board/issues/6); joystick/direct paths require the same gates. |

The per-workstream documents identify additional related work, including Mongla gate evidence #79/#121 and score-aware planning #49. Link implementation and test evidence to those owners rather than duplicating proposals or closing them because a plan was submitted.

## 5. First-water-week acceptance sequence

The sequence below allocates approximately one week of effort. **Advance by evidence, not by the calendar**; it does not promise that every new feature will be completed before the first swim.

| Stage | Work and required evidence |
|---|---|
| **Day 1: freeze identities and remove blockers** | Record host/board/ESC commits, installed binaries/settings, seven physical motor labels and calibration hashes. Inspect the two suspect assemblies, full-rotation clearance and wiring. Build generated host interfaces and actual firmware targets. Exercise physical kill and every arming admission path before authorizing thrust. |
| **Day 2: restrained actuator/sensor qualification** | Measure neutral trim, buoyancy, individual force sign/deadband/current, reverse/stop response and depth/IMU freshness. Demonstrate link-loss, frozen-output, reset and kill precedence. Define conservative bounds; record unknown RPM sign instead of promoting it to feedback truth. |
| **Day 3: three-camera characterization** | Inventory real USB identities/modes/topology and obtain the exact trigger electrical specification. Measure capture/exposure timing and clock domains under combined camera, recording and compute load. Collect final-housing wet calibration and independent known-distance targets. Missing verified pairing keeps metric stereo disabled. |
| **Day 4: localization and low-speed aiding** | Validate measured camera/IMU transforms, floor scale, pure rotation rejection, delayed/out-of-order data and covariance growth on loss. Compare motion to an independent reference. Admit only observed axes; keep position-hold and metric-distance verbs unavailable when scale or timing is invalid. |
| **Day 5: controlled swim and submission sequence** | Repeat dive, straight travel, clockwise half-turn, return and underwater kill at demonstrated authority. Measure latency/braking limits and camera-loss response. Capture the video sequence early enough to allow another attempt after faults. |
| **Day 6: qualification-style gate trial** | Demonstrate the entire hull crossing out, a measured-clearance U-turn and entire-hull return, without contact or surfacing. Exercise brief vision loss and distractors. Record false-success and refusal rates as well as completed passes. |
| **Day 7: one additional mission capability** | Trial front-color-to-down-monochrome drum handoff/drop only with consistent identity and calibrated release geometry. Otherwise consolidate qualification/navigation. Acoustics and ball recovery remain disabled until their physical sensors/mechanisms and completion evidence exist. |

The [official rulebook](https://sauvc.org/rulebook/) inspected in the host workstream is **2027.4.1**, updated 23 November 2026. Its video deadline is **20 December 2026 at 23:59 Anywhere on Earth**, equivalent to **21 December 2026 at 17:59 in Dhaka**. It calls for a 40–45 second video including at least 20 seconds untethered and the specified swim/underwater-kill sequence. Preserve the substantially same hull, frame, propulsion and kill configuration required by the rules; recheck the rulebook before submission. This PR does not submit a video or schedule a reminder.

## 6. Validation: fresh results, historical evidence, and gaps

| Evidence set | Observed result and interpretation |
|---|---|
| Fresh recovered-host focused rerun | **105 passed**, using repository-pinned **pymavlink 2.4.49** and the actual API-created owner-authored commit for the author guard. This is the latest focused result; do not add it to the earlier 98-pass run or historical counts as unique coverage. |
| Fresh broader recovered-host initial run | **1,406 passed, 42 skipped, 6 failed initially**. Four `rclpy`-dependent checks remain uncompleted. The author-guard failure was resolved by checking the actual API-created owner-authored commit, and the pymavlink mismatch by using pinned **2.4.49** instead of 2.4.50. Those focused resolutions do not turn the four missing-ROS checks into passes. |
| Fresh baseline optics/flow/timing/frame checks | **113 passed, 2 skipped, 1 import failure because `rclpy` is unavailable**; documented separately in the host validation record. These test existing helpers, not hardware synchronization. |
| Historical recovered control run | **1,434 passed, 14 skipped, 1 deselected**, with additional documented ROS exclusions. Archived evidence from the earlier environment; not a fresh result. |
| Fresh CAD analysis | Full extraction/bounds checks; rank/failure and wrench-origin checks; exact rotor intersections with valid operands and reversed-order corroboration; plots visually inspected. |
| Fresh ESC/configurator | **34 ESC tests passed**; configurator dependency install/build and **7 tests passed**, covering the 1,008-target catalog. Browser UI QA was blocked before launch because a browser executable was unavailable. |
| Fresh firmware reproducer | Exact selected C++ source fragments compiled and reproduced stale direction and EDT-refreshed stale RPM. No MCU binary or motor was exercised. |

No physical Kutum/camera access, ROS graph launch, actual ESP32/RP2350 build, new full 8051 target build, flash, scope capture, load-cell/thermal/pressure test or water mission was performed here. No new model weights were compiled or benchmarked on Hailo. Exact DECXIN/GXVISION module manuals, lenses, trigger input limits, camera firmware and exposure behaviour remain unverified. The PCB revision/netlist, power integrity, sealed volumes, mass/CG/CB, custom motor/propeller properties and installed parameter stores need the builders' evidence.

Those limitations are release requirements, not values to infer from polished documentation. Each implementation PR should name its source baseline, resulting behaviour, executable checks, physical acceptance evidence still required, and the existing issue it advances. Keep the final build, calibration, timing and thrust manifests consistent so every claimed mission result can be traced back to the actual vehicle that produced it.
