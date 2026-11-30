# SAUVC 2027 mission implementation and water-test plan

**Status: reviewed rule trace and proposed acceptance plan. No final-vehicle run is claimed.**

## Rule baseline

The official [SAUVC rulebook](https://sauvc.org/rulebook/) was checked on 30 November 2026: version **2027.4.1**, updated 23 November. The submission deadline is **20 December 2026, 23:59 Anywhere on Earth**. The 40–45 second video must include at least 20 seconds untethered: dive, straight swim, clockwise half-turn, return, and underwater kill operation stopping all thrusters. The competition vehicle must retain substantially the same hull, frame, propulsion configuration and kill switch. Qualification requires the whole vehicle through the gate, a U-turn, and the whole vehicle back without contact or surfacing. Navigation precedes other final tasks; orange-flare contact aborts the attempt. Current opportunities include colored-drum delivery, physical ball recovery, ordered flare contact and surfacing, with a new surfacing-square bonus. The final gate is 1.5 m square, approximately 12 m from the start. A game lasts 15 minutes including retries. The book's specification, communications and judging details remain authoritative; this document is not a substitute.

The repository still labels missions 2026. Updating the year alone would not implement the changed geometry or the new completion evidence. Pin the rulebook version and inspection date in the release manifest and review it again before the video and competition.

## Existing code versus task completion

Code evidence is pinned in [host_code_audit.md](host_code_audit.md). All proposed observations use the capture, covariance and generation contracts in [three_camera_integration_design.md](three_camera_integration_design.md).

| Task | Useful existing path | Missing integration | Completion evidence and refusal cases |
|---|---|---|---|
| Submission swim | `sauvc_qualification`, depth/yaw/timed movement, surfaced/disarmed cleanup | Final seven-thruster geometry, bench-approved control, repeatable straight travel and clockwise turn, visible physical kill evidence | Continuous external video of the complete sequence; actual kill removes thrust even if Kutum/ROS stops. Do not infer movement from commands or a rendered model. |
| Qualification out/return | Gate model, vision alignment, standoff and turn sequencing | Metric gate plane and full-hull clearance; measured turning envelope; bounded return localization | Both gate-plane crossings include the trailing hull; orientation/clearance uncertainty fits the opening. Detection disappearance and elapsed seconds alone are insufficient. |
| Final navigation | `sauvc_navigation.navigate()`, search and commit logic | Updated surveyed geometry; orange-obstacle tracking and clearance; explicit pass result consumed by `sauvc_full` | A verified `navigation_complete` event enables later task states. `unconfirmed`, timed-out or abandoned navigation enters bounded reacquisition/recovery, not another scoring task. |
| Drum delivery | Existing detector/lock ladder, downward centering, payload offset and fire gates | Front color plus stereo semantic selection, association into down monochrome, calibrated drop geometry and descent-time compensation | Stable physical target identity and downward rim/center geometry agree; payload path is inside the rim after uncertainty and drift margins. Reject identity swap, glare, lost color history, stale geometry, ambiguous rims or unsupported release hardware. |
| Acoustic drum selection | Existing code correctly rejects the simulation-only visual pinger cue | Verified hydrophone/receiver, frequency response, bearings/time evidence, sensor-to-body calibration and task interface | Acoustic identity requires acoustic evidence; front stereo can locate candidate drums but cannot detect a hidden sound source from pixels. Until the receiver exists, select supported visual tasks explicitly. |
| Ball recovery | Existing full mission records a hardware-based skip | Pickup mechanism, grasp sensing, target departure/reentry tracking and recovery policy | Require physical pickup and retained possession. A detected ball or gripper command is not possession. Keep this capability disabled until the mechanism exists and repeated recovery is demonstrated. |
| Ordered flares | Existing color mapping, received order, opt-in bump routine | Actual front color support, water-validated models, order transport, metric controlled contact and retreat, event confirmation | Associate an order generation to observed physical flares and confirm the intended event. Do not score a commanded push as success. Unknown order produces an explicit strategy choice and cannot claim the order bonus. |
| Selected surfacing area | Existing priority `surface` cleanup | Surfacing-area detection or trusted local map, hull-in-area uncertainty test and ascent corridor | Optional position-seeking is allowed only with valid aiding and adequate time. Loss/abort retains the existing priority surface/kill policy; no extra bonus justifies defeating it. |

### Gate passage as a geometric event

Represent the gate plane by center `p_g` and a unit normal `n` pointing along the desired traversal. Let `p,R` be body pose, and `H` the measured set of hull and appendage points in body coordinates. The complete vehicle is beyond the plane only when

`min(q in H) nᵀ(p + Rq − p_g) > clearance_margin + k*sigma_crossing`.

Before and during passage, project the hull envelope into the gate's lateral/vertical plane and require clearance after pose, gate-fit and model uncertainty. Include the front camera enclosure, roll-thruster guards, payload protrusions and tolerances. For a rectangular envelope with dimensions `L,W,H`, projected width along a gate lateral unit vector `u` is `abs(uᵀR e_x)*L + abs(uᵀR e_y)*W + abs(uᵀR e_z)*H`; a yawed or rolled hull can therefore require more width than the nominal body width.

Use stereo to fit visible gate structure and estimate the plane; use validated odometry to propagate across the brief occlusion interval. The occlusion budget is bounded by covariance growth and stopping/recovery clearance. Optical disappearance can be evidence of passage, occlusion, glare or a dropped camera; it cannot select between those explanations alone. A gate event must include the gate track, plane estimate, localization generation, crossing timestamp and confidence envelope.

### Front color to downward monochrome handoff

The selected downward camera supplies geometry and motion. It cannot establish blue-versus-red identity from a missing color channel. The current `drum_blue` downward-only mission therefore needs a new observation path before it can be used with the final hardware.

1. Confirm the front module's actual color mode and train/evaluate it through the final port under pool lighting. A sensor family name is not proof of color capability.
2. Select a front target by semantic identity and triangulated geometry. Store class uncertainty, appearance, 3D position/covariance, observation time and a persistent target ID.
3. Move into downward view with bounded speed and continuously propagated target uncertainty. Downward rim/ellipse/shape candidates are associated by transformed geometric position, size, motion and exclusivity.
4. If two visually identical rims fall inside the association uncertainty, reacquire front color or abort the release. Do not resolve it by selecting the nearest pixel center.
5. Release through a calibrated payload-to-camera transform with descent time and drift uncertainty. Validate against actual wet drops; verify post-release state if an onboard sensor or image can observe it.

The semantic track survives an intentional camera handoff, not a model-local class index. A model switch or reboot changes provenance and must preserve or invalidate the target explicitly.

## First-water-week order

This order prioritizes a valid controlled vehicle and the near-term video. It is a sequence of gates, not a promise that every later feature can be completed in one week.

| Stage | Work | Record and decision |
|---|---|---|
| Before immersion | Final device inventory, measured thruster axes/signs, geometry/configuration identity, physical kill, leak/depth/IMU freshness, camera USB enumeration and trigger electrical verification | Record exact host/board/ESC commits and deck, rig and thruster-map hashes. Resolve each unsupported hardware capability before relying on it. |
| First restrained water session | Neutral buoyancy/trim, thruster deadband and sign, restrained yaw/pitch/roll, depth response, saturation and stop behavior | Confirm measured allocation signs and conservative limits. Demonstrate kill and link-loss precedence independently of vision. |
| Three-camera characterization | Synchronized flashing or instrumented visual target, trigger/exposure timing, three-stream bandwidth/thermals, wet calibration at known ranges, monochrome floor capture | Save raw paired images and metadata plus the independent reference. Establish reliable operating modes; do not commission at maximum advertised rate by default. |
| Low-speed controlled swim | Straight line, turn, return, pressure/heading sanity, down-flow scale, drift and camera-loss handling | Use external reference/video and measured trajectory; increase authority only within the demonstrated control envelope. |
| Qualification-style repeat | Gate alignment, complete out crossing, clearance for turn, return and complete crossing | Repeat with intentional brief vision loss, wrong-target distractors and one permitted aiding dropout. Separate pass rate, refusal rate and unsafe false-success rate. |
| Task development | Drum semantic handoff/drop, independent flare approaches, chosen surfacing area | Add one task at a time using the frozen rig/configuration. Recovery and acoustics remain conditional hardware tracks. |

Collect the submission sequence early enough to repeat it after discovered faults, while keeping the submitted propulsion and kill configuration final. This plan does not automatically submit the video or schedule a reminder.

## Mission contracts and regression cases

The planner should consume typed results rather than boolean motion acceptance. Distinguish `REACHED`, `TIMED_OUT`, `CANCELED`, `BLOCKED`, `UNOBSERVABLE`, `CONTROL_REJECTED`, `SAFETY_RECOVERY` and `HARDWARE_UNSUPPORTED`. A motion command accepted by Srot can still fail to achieve the goal.

Add scenario tests that directly exercise the state machine:

- Navigation returns unconfirmed or throws `TaskAbandoned`: no target acquisition, flare contact or bonus-seeking action is admitted.
- The gate is lost before the trailing hull crosses: no completion event; one bounded recovery state with an explicit travel/time limit.
- Orange-obstacle uncertainty overlaps the inflated vehicle corridor: the nominal gate guidance does not continue through it.
- A down monochrome image contains a plausible rim but has no valid front semantic association: payload remains inhibited.
- A model reload, capture-generation change, board reboot or estimator reset occurs mid-handoff: target authority invalidates until re-established.
- A stale but formerly confident stereo observation arrives after a new one: it cannot reverse the approach or satisfy completion.
- Flare order changes during a maneuver: the current action's identity and the next action's order generation remain distinct.
- A shared deadline expires while a feature action waits: cancellation reaches the active board operation, and the mandatory cleanup still runs.
- Ball recovery is requested without fitted hardware or grip evidence: deterministic unsupported result, not simulated success.

The current `sauvc_full` acknowledges unconfirmed navigation yet continues. Its existing test `test_an_abandoned_navigation_still_attempts_target_acquisition` explicitly expects that behavior. This is a separate task-level prerequisite defect. Existing issue #79 already owns evidence-based crossing; follow-up #121 introduced `ESTIMATED_CROSSING` and `COMMIT_UNVERIFIED` and prevents an additional blind leg after a commit. Preserve those improvements. `navigate()` currently converts the rich result to a boolean, and the full mission labels a true estimated result `confirmed`; retain the evidence tier through the whole call chain instead.

## Score-aware policy after repeatable qualification

Allocate time from measured success probabilities, observed durations and remaining recovery margin. Existing [proposal #49](https://github.com/fh1m/mongla_ws/issues/49) already owns probability-aware ordering; extend it with these final-rig task outcomes rather than reopening the same request. A high nominal task score can be a poor next action if it risks losing a completed attempt. Measure each task's completion and abort distribution and evaluate complete sequences in replay/simulation with the actual scoring rules; do not maximize isolated detector accuracy or commanded tasks. Keep optional tasks disabled when their prerequisites are missing, and record skipped reasons so the scoreboard reflects demonstrated physical events.

Recommended initial capability order is controlled qualification, reliable navigation, visual drum delivery, then whichever of flare contact or selected surfacing performs better on real validation. Acoustics and physical recovery require their hardware tracks. This ordering is an engineering recommendation derived from the current implementation, not a guarantee of competition outcome.
