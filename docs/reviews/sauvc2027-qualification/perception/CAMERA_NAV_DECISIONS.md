# Camera reuse and navigation decisions

Review date: **1 December 2026, Asia/Dhaka**. This decision uses the user's
declared inventory of two forward color cameras and one downward monochrome
camera. Installed identities, actual modes, wiring and exposure behavior have
not been read back from the vehicle.

## The mixed pair is a useful reuse candidate

**Your proposed rearrangement can reuse all three existing cameras.** Move one
color camera downward, and put the monochrome camera beside the remaining
forward color camera. This avoids buying another camera if the mechanical fit,
shared capture modes, synchronization and wet correspondence quality qualify.

| Arrangement | Practical consequence |
|---|---|
| Front color + mono; down color | Reuses the declared three units. Downward hue becomes observable; mixed front responses and different modules need qualification. |
| Matched front color pair; down color | Keeps the front stereo pair more uniform. With the declared inventory, this requires another color unit, purchased or borrowed; the mono unit becomes a spare or a separate experiment. |
| Matched front color pair; down mono | Preserves the present camera allocation. Independent downward color selection remains unavailable; the mission needs verified identity handoff from a color view. |

Use the existing matched front pair as the **stereo baseline**, and evaluate
the mixed pair as the reuse candidate. Mixed color/mono stereo is feasible;
the [CVPR color/monochrome stereo study](https://www.cv-foundation.org/openaccess/content_cvpr_2016/html/Jeon_Stereo_Matching_With_CVPR_2016_paper.html)
also makes radiometric compensation part of the method. It does not validate
these particular modules underwater.

Compare wet target-range bias/tail error, false-valid and invalid depth coverage,
repetitive-pattern failures, blur, and decision age. Keep conditions and workload
explicit when swapping cameras; changing the downward stream at the same time
changes the whole-system comparison. The mixed pair may win on reuse or low-light
performance, but that outcome has not been measured. The more uniform pair is
the lower-risk starting point for correspondence, not a mandatory purchase.

## Color, trigger and stream format solve different problems

A downward color image can support hue classification and a grayscale flow
consumer from the same capture. A monochrome image may recognize shape or
texture, but brightness alone cannot generally distinguish the required hue.
Changing cameras also requires suitable optics, physical mounting, calibration
and a validated detector for its actual wet imagery.

Connecting the downward camera's declared external trigger can improve exposure
timing relative to gyro/attitude and other observations. It does not add color
information. The current downward trigger is intentionally unwired. It need not
share every front exposure merely to observe a different part of the scene;
choose its timing from the actual fusion need and resource budget.

Equal advertised frame rates and global shutters do not establish simultaneous
exposures. Confirm actual module/bridge modes, electrical input requirements,
trigger readiness and exposure duration. Simultaneous trigger edges with
different exposures can have different exposure midpoints. No voltage, pulse
width, supported rate or accepted-trigger behavior is assumed here.

The new V4L2 mailbox and `capture_three` path support **MJPG and YUYV**. Native
**GREY/Mono8 or Bayer capture decoding is not implemented in that path**. An
owned mono or color module therefore needs an actually supported MJPG/YUYV mode,
or a separate tested decoder change. Conversion to a BGR image does not turn
monochrome measurements into color. The current launch uses one requested
`front_mode` for both front cameras; actual negotiation must still be checked.

## Implemented capture preparation; remaining stereo chain

Implemented: explicit `forward`, `forward_right`, `downward` capture requests,
duplicate-device refusal where visible, independent calibration lookup,
driver sequence/clock/event and per-open epoch metadata, and Inspect visibility
for all three roles. The capture launch starts no trigger generator, stereo
solver, detector/Hailo mission graph, flow, manager or actuator output.

Metadata explicitly carries `trigger_sequence: null` and
`physical_exposure_verified: false`. The existing `TriggerPairer` is test-only.
Production needs measured exposure association, clock uncertainty, bounded
pairing and rejection of unmatched, late, restarted or ambiguous frames. Equal
driver counters and independently newest images cannot establish a stereo pair.
Carry accepted pair, camera, calibration and source-generation identity through
geometry and the actual navigation/controller decision. Current metadata is a
diagnostic side channel, not complete capture-to-output lineage.

Wet depth needs a calibrated final lens/port/baseline model and validated working
volume. The current `CameraInfo` path carries the air lens; inserting a wet fit
there and also applying the existing refraction correction can double-correct.
Owners: [#515](https://github.com/fh1m/mongla_ws/issues/515),
[#516](https://github.com/fh1m/mongla_ws/issues/516),
[#523](https://github.com/fh1m/mongla_ws/issues/523).

## A useful navigation loop and the speed budget

Pressure depth measures position below the surface, **not height above the
floor**. Metric downward flow needs credible floor height, measured camera/body
transforms, gyro/exposure alignment and an admitted roll/pitch envelope. Obtain
height from a qualified range source or a valid surveyed-floor/depth model;
unknown scale must remain invalid.

Use pressure and attitude for their observed axes, qualified flow for horizontal
motion, stereo/landmarks for metric fixes, and color/geometry for target identity.
One estimator should handle acquisition time, resets, uncertainty and shared
sensor correlations. Do not fuse the same image, gyro or feedback-derived pose
twice as independent evidence. Existing estimator and lever-arm mechanisms are
useful foundations; final-rig qualification remains
[#519](https://github.com/fh1m/mongla_ws/issues/519)/
[#520](https://github.com/fh1m/mongla_ws/issues/520).

Preserve bounded mailboxes and one Hailo/command owner. A right correspondence
camera does not automatically need another semantic network. Measure capture,
decode, pair wait, inference, geometry, estimation, command consumption and output
application with the viewer and recording active. Prioritize p95/p99/max age,
gaps and rejection coverage over headline FPS; profile USB contention, repeated
conversions, thermal throttling and scheduling before claiming a speedup.
[#522](https://github.com/fh1m/mongla_ws/issues/522) owns that full-load evidence.
