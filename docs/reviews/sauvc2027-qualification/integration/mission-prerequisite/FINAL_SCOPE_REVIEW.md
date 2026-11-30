# Final camera/navigation scope review

Review date: 1 December 2026, Asia/Dhaka. Host source inspected through
`af9e563217c7b7f7c9b633724e367cea35ff7195`; the isolated prerequisite repair is
`1146093a051b25b0b519321319279c6ceef6ec44` on that exact parent. The report
package was read without modification. No extra hardware or performance test
was performed by this scope review.

## Implemented boundary

The three-camera launch admits explicit `forward`, `forward_right` and `downward`
capture requests, rejects duplicate device identities where visible, resolves
role calibration separately and publishes source diagnostics. It starts no
stereo solver, trigger generator, detector/Hailo graph, flow, manager or actuator.

The capture record preserves driver sequence, per-open epoch, clock/event flags
and the matching image-header stamp. `trigger_sequence` remains null and
`physical_exposure_verified` remains false. Inspect now has a consumer for all
three physical capture roles without granting the right camera a semantic mission
role. `_Tee` still delivers `(frame, header)`; the detector envelope carries the
detector producer/configuration identity, not complete camera/pair provenance.

There is existing `TriggerPairer` software and synthetic testing. It is explicitly
deferred and has no production caller. A physical trigger/exposure chain is still
missing; saying no trigger-related code exists would be inaccurate.

## Camera decision

Mixed mono/color global-shutter stereo is feasible, but equal advertised 120 fps
does not establish matched modes, exposures or physical capture association. The
practical baseline remains the declared matched front color pair plus downward
color when independent hue selection is required. Compare a mixed front pair
against that baseline using wet depth error, false-valid/invalid coverage and
whole-pipeline age. The recommendation is an engineering inference, not a measured
comparison of the user's camera units.

Measure lens/FOV/port geometry, radiometric/IR-filter mismatch, actual pixel mode,
exposure midpoints, USB topology and accepted-trigger behavior. A downward color
camera can feed grayscale flow and color semantics from one capture. Its trigger
input is a timing capability, not a way to recover color from monochrome. Keep
the currently unwired downward trigger state explicit until wiring and exposure
acceptance are observed. The existing research sources and bandwidth arithmetic
are retained in the perception report.

## Remaining integration priorities

| Priority | Existing owner | Required result |
|---|---|---|
| Bind actual devices and qualified trigger/pair identity | [#515](https://github.com/fh1m/mongla_ws/issues/515), board #44/#80, host #501–#504 | Installed identities, accepted modes, boot epochs, electrical timing and pair rejection under loss/restart; no USB-arrival substitution for exposure. |
| Complete the wet stereo rig and metric producer | [#516](https://github.com/fh1m/mongla_ws/issues/516), [#523](https://github.com/fh1m/mongla_ws/issues/523) | Repeatable housing/baseline and calibration; supported target pixels, XYZ/frame/covariance and explicit invalidity. Do not insert a wet fit into the current air-lens slot and double-correct refraction. |
| Match mission evidence to camera capability | [#517](https://github.com/fh1m/mongla_ws/issues/517) | The current downward mission requests `drum_blue`; monochrome brightness does not independently establish hue. Qualify a color replacement or verified front-to-down identity handoff. |
| Finish navigation evidence semantics | [#518](https://github.com/fh1m/mongla_ws/issues/518), [#521](https://github.com/fh1m/mongla_ws/issues/521), #79 | The narrow patch stops later tasks after a negative/abandoned result. Typed outcomes, independent whole-hull crossing, measured action completion and consumed evidence remain open. |
| Make flow/stereo useful at the body origin | [#519](https://github.com/fh1m/mongla_ws/issues/519), [#520](https://github.com/fh1m/mongla_ws/issues/520) | Measured optical SE(3), gyro/exposure alignment, credible floor height, roll/tilt envelope, acquisition-time fusion and shared-image/IMU correlation handling. Existing estimator and lever-arm work must be preserved. |
| Prove the integrated time and resource budget | [#522](https://github.com/fh1m/mongla_ws/issues/522) | All three streams, actual stereo/detection/flow/localizer/control, viewer and recording under load; p95/p99/max age, gaps, refusal coverage, USB/thermal/power/Hailo behavior and physical output application. |

Keep pressure depth, gyro/attitude, qualified floor-scaled flow and independent
stereo/landmark fixes as distinct observations with their own time, frame,
uncertainty and lineage. One estimator and one command owner should consume them;
shared image/gyro/localizer information must not be counted twice as independent
evidence. Preserve bounded mailboxes, pair exact frames before stereo work, avoid
duplicating semantic inference merely because there is a right camera, and
measure before claiming a full-stack speedup.

## Claim audit

The current qualification README, perception report and final-results appendix
correctly distinguish software execution from physical readiness. Historical
reports retain their evidence cutoffs; current CI status belongs in the final
results appendix. This review found no new physical-readiness overclaim in those
top-level reports.

Two existing source explanations should not be repeated as current facts:

- The deferred-trigger registry says no fitted camera takes a trigger and that
  only a message decode plus one call remains. Owned cameras have trigger inputs;
  physical wiring, accepted exposure evidence, clock/pair admission and production
  consumption are still substantial work. The newer perception/firmware report
  states this boundary correctly.
- Historical camera/flow timing comments refer to prior rigs and measurements.
  They do not establish the final three-camera/Hailo deadline or physical MCU
  response. The final report already preserves this distinction.

Installed binary/camera/ESC identity, electrical skew, MCU WCET, physical stop,
signed force/reversal, power/thermal limits, buoyancy/inertia and actual water
trajectories remain observations to collect on the assembled vehicle.
