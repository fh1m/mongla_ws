# Perception and camera follow-up

Evidence cut: **2026-11-30 20:48 UTC / 2026-12-01 02:48 Asia/Dhaka**. Source base: PR532, `c01a27c9e1266a9216501e36adf1de88f72cd24a`. Worktree: `/workspace/scratch/cb72b171fdaf/perception`. This report separates source execution, implementation, literature, and physical qualification.

## Result

Three additional defects have executable regressions and prepared corrections: padded YUYV rows decoded as pixels; unusable or delayed localization promoted into current surveyed flow height; driver-marked corrupt buffers accepted as fresh images. Two additive changes now preserve capture provenance and admit three explicitly named physical camera requests in a capture-only launch. These do not establish a qualified three-camera mission graph or any physical timing/water result.

For the camera proposal: **one monochrome and one color camera can form a stereo pair, but matching two advertised 120 fps rates is insufficient**. My practical recommendation for the first qualified three-camera configuration is the existing matched forward color pair plus a downward color global-shutter camera if the mission must independently distinguish a drum by hue. Keep the front mixed pair as an A/B candidate that must beat that baseline in wet depth accuracy, invalid-pixel rate and end-to-end age. This recommendation is an engineering inference from the mismatch risks below, not a measured comparison of the user's units.

## Prepared commits and verification

Cherry-pick in this order; each parent is the preceding row, with the first on PR532.

| Commit | Change | Local evidence |
|---|---|---|
| `cd520571523e0c4aca9db1de67377d6b578ecd6a` | Respect granted YUYV row stride; reject impossible/truncated rows | New regression: 3 fail / 2 pass before; 5 pass after. Mailbox + stride: 30 pass. |
| `4edb645bf421bc7bc34d6b01d6de874f366d563b` | Require usable, original-capture, ordered localization for surveyed floor height | New regression: 7 fail / 1 pass before. Eight new + three existing source callback cases: 11 pass, imported ROS message classes stubbed. |
| `af43cbe91779ff132e92d8fe8cbbfe9c82681d4c` | Preserve V4L2 sequence, per-open epoch, DQBUF flags, timestamp clock/event; watched-only metadata topic | 37 pure/source tests pass. Fifteen camera-method tests pass with ROS import/message constructor stubs. |
| `d4da860efa1b0eb4673fb79c2da12deacdc55054` | Explicit three-role capture launch, separate calibration lookup, duplicate endpoint/USB-parent refusal, requested FOURCC wiring | 54 source tests pass; new real `_build_camera` method case passes with ROS imports stubbed. Real ROS launch rendering is pending. |
| `cb2c4af2c714873acc941b3fc2bc800b30aad7ad` | Discard driver-marked corrupt buffers before decode, once per sequence; preserve recovery/health behavior | Two new cases fail before; combined capture slice passes 56 tests after. |

The static-guard attempt recorded 48 passes, one skip, and seven failures attributable to missing `launch.actions` / `ament_index_python`. This is **not** a green integrity or ROS result. Full ROS validation belongs to the integrated candidate's real CI run, handled by root. No physical camera, SROT pulse, vehicle, water trajectory or Hailo inference was exercised by this agent.

The three new issue bodies are `issue-yuyv-stride.md`, `issue-flow-floor-freshness.md`, and `issue-corrupt-camera-buffer.md`. `comment-515-capture-progress.md` is a follow-up to an existing architecture issue, not a new duplicate. Existing #515–#523 remain the qualification/architecture tracking chain.

## Capture provenance and current integration boundary

The new `mongla.capture.v1` JSON record preserves camera role, exact image-header nanoseconds/frame ID, opened path, driver-reported mode, driver sequence, per-open epoch, raw flags and driver timestamp semantics. Its explicit `trigger_sequence: null` and `physical_exposure_verified: false` prevent a driver counter from masquerading as a common SROT exposure event. Recording is demand-driven and best-effort, so it cannot slow capture through a reliable recording backlog; records can be lost and cover consumed frames rather than every exposure.

The kernel documents that timestamp clock and event flags are separate, and its sequence is a driver's frame counter, potentially including only frames received over USB. This supports preserving the evidence but does not establish the camera's physical trigger acceptance or exposure timing. See [Linux buffer metadata](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html).

The existing production chain is:

| Boundary examined | What survives | What remains missing for stereo/navigation qualification |
|---|---|---|
| V4L2 mailbox → `CameraNode` | Now source epoch, driver sequence and timestamp semantics as well as the capture stamp | Serial/lens/port binding, per-frame exposure duration, actual SROT trigger association |
| `CameraNode` → composed `_Tee` | Pixels and capture `Header`; no change to the ladder or DSL | The direct interface still passes `(frame, header)`, not the full metadata object |
| Detector mailbox → `DetectionFrame` | Capture header, detector producer UUID, configuration generation, model key and observed/reset semantics | Camera capture epoch/sequence and stereo pair provenance are not in the message envelope |
| Lock ladder | Capture-matched history and generation guards remain in place | Two independently newest camera frames do not become a stereo pair by arriving near one another |
| Downward flow → localizer → surveyed flow height | The corrected consumer now uses usable source-capture pose with the existing age budget | Measured optical SE(3), exposure/gyro timing, flow scale, and shared-sensor correlation remain #519/#520 work |
| Metric target pose → navigation | Existing capture/model identity and ambiguity fields | A qualified wet stereo XYZ/covariance/target-identity producer is still needed under #516/#517 |

Source evidence: `camera_node.py`, `detector_dual_node.py:_Tee`, `detector_frames.py`, `lock_frames.py`, `detection/stream.py`, `DetectionFrame.msg`, `TargetPose.msg`, and the flow callback files at the stated commits. The new metadata is a useful capture-audit side channel; it is not complete capture-to-actuation lineage.

The new launch preserves `forward` as the left camera's semantic role so existing mission vocabulary stays intact. `forward_right` is an additional physical role. All three device paths and requested modes are explicit; realpath aliases and common USB parents are rejected where sysfs exposes them. Identical VID/PID values are not treated as duplicate units. Air-lens calibration resolves separately for each role, or is explicitly supplied; missing role calibration is reported as size-only `CameraInfo`. This capture graph starts no detector, depth solver, flow estimator, trigger, manager or actuator output.

## Mixed monochrome/color stereo

Jeon et al., CVPR 2016, demonstrate a color/monochrome stereo method with radiometric compensation and complementary information, motivated by monochrome low-light efficiency. This is direct evidence that the arrangement is viable, and that matching the cameras' responses is part of the algorithm. It is not an underwater benchmark, a generic OpenCV configuration guarantee or a timing result on Hailo/Kutum. [Primary paper and abstract](https://www.cv-foundation.org/openaccess/content_cvpr_2016/html/Jeon_Stereo_Matching_With_CVPR_2016_paper.html).

For the user's proposal, qualify these conditions together:

- Overlapping wet fields of view and adequate common texture; similar useful resolution, lens blur and distortion. Moving the existing downward mono camera forward changes its optical pose and housing relation even if its dry lens intrinsics remain unchanged.
- Spectral response and image processing. A grayscale conversion of the color camera is a weighted color response, not the same measurement as an unfiltered mono pixel. Different IR-cut filters, gamma, sharpening, gain and auto white balance can change local correspondence. Fix or characterize these settings and use a matcher tested on the actual pair.
- Exposure **midpoints**, not only trigger edges. A more sensitive mono sensor may use a shorter exposure. Simultaneous starts with different durations do not represent precisely the same motion instant.
- Pair identity under loss and restart. A slow camera, rejected trigger, dropped USB frame or reopened device must create an unmatched/invalid pair, not silently shift one side by one frame.
- Wet calibration at the final lens, focus, format/ROI, housing and baseline. Changing any of those invalidates an unqualified carry-over assumption.

A downward color camera is useful when the decision truly depends on hue. The same frame can provide grayscale optical flow and color semantics. A monochrome view may recognize a drum from shape or texture; it cannot generally identify its hue from brightness alone. This is why downward color and external triggering address different requirements. Triggering helps timing/fusion; it does not add color information.

## Nominal 120 fps, trigger timing and bandwidth

The onsemi AR0234CS sensor overview specifies a 1920×1200 active array and 120 fps at full sensor resolution. That is not a guarantee for the user's USB camera bridge, firmware, chosen pixel format or triggered mode. For a concrete manufacturer counterexample, Arducam's AR0234-based B0495 USB camera datasheet lists 1920×1200 at 50 fps and 960×600 at 80 fps in YUY2. These are examples of the distinction, **not specifications of the DECXIN or GXVISION units**. [onsemi overview](https://www.onsemi.com/parametrics/AR0234CS/create-overview-pdf); [Arducam B0495 datasheet](https://cdn.arducam.com/downloads/datasheet/B0495_AR0234_Global_Shutter_USB3.0_Camera_Module_Datasheet.pdf).

The exact owned board revision must establish trigger polarity, accepted voltage/current, minimum pulse width, input delay, exposure mode and overtrigger behavior. Basler's primary documentation explains the general mechanisms: trigger-to-exposure delay includes input/optional debouncer/trigger delays, and triggers can be ignored while a camera is not ready; enabling triggered acquisition may change maximum frame rate. Basler-specific electrical levels or numerical delays must not be copied to the user's different cameras. [Acquisition timing](https://docs.baslerweb.com/acquisition-timing-information); [Triggered acquisition](https://docs.baslerweb.com/triggered-image-acquisition).

At a requested 120 fps the period is 8.333 ms. For camera i, a useful timing model is:

`exposure_midpoint_i = common_trigger_time + input/exposure_start_delay_i + exposure_duration_i / 2`

This is an engineering model to measure, not a value already known. For an illustrative motion budget, assume focal length 600 px, angular speed 1 rad/s, midpoint skew 1 ms, baseline 0.18 m and target range 3 m. Approximate rotational mismatch is `600 × 1 × .001 = .6 px`; nominal disparity is `600 × .18 / 3 = 36 px`; first-order depth error is about `3 × .6 / 36 = .05 m`. None of those input values is an installed-vehicle measurement. The example shows why matching nominal rates is insufficient.

Raw payload budgets, calculated for one 1920×1200 stream at 120 fps before protocol overhead:

| Representation | Bytes/pixel | Payload per camera |
|---|---:|---:|
| Mono8 or Bayer8 | 1 | 276.48 MB/s |
| YUYV/YUY2 | 2 | 552.96 MB/s |
| Decoded BGR in host memory | 3 | 829.44 MB/s |

Multiply by active streams, and account separately for copies, demosaicing, grayscale conversion, rectification, matching, inference and recording. MJPEG can reduce transport bytes but introduces variable payload size and decode work. The current mailbox decodes MJPG and YUYV only; GREY/Bayer output needs an implemented, tested decoder before being selected. Read actual USB topology and negotiated modes, then measure sustained capture and decision age with all three cameras and the intended consumers active.

## Wet depth and navigation loop

Agrawal et al., CVPR 2012, show that flat refractive interfaces produce an axial camera geometry and derive calibration for layered media. Consequently a general final-housing stereo solution cannot be assumed accurate merely from dry pinhole intrinsics and an unqualified focal-length scale. [MERL primary publication](https://www.merl.com/publications/TR2012-047).

The current `CameraInfo` path intentionally carries the **air** lens, with existing consumers applying their refraction treatment. It rejects a calibration labelled water to avoid double correction. A wet stereo implementation needs an explicit model/calibration path and a validated approximation regime; inserting a wet fit into the old air-lens slot is not an integration solution.

A useful navigation loop should give each observation authority only after capture age, camera/body transform, uncertainty, and source identity pass admission. Depth constrains vertical position; calibrated gyro/attitude supports de-rotation and orientation; downward flow with credible floor height supplies horizontal motion; qualified stereo/known landmarks supply metric fixes; semantic identity tells navigation which object the fix belongs to. Do not fuse a derived measurement twice as independent evidence when the same image, attitude or localization estimate helped create both. Existing #516/#517/#519/#520 cover those architectural steps.

For performance, preserve the existing newest-frame and direct-feed design. Measure capture → inference completion → ladder decision → navigation → board application tails, not just detector FPS. Use a bounded pairer before stereo work; independently selecting the newest left/right frames trades latency for false geometry. A second forward camera does not automatically need a duplicate semantic network when its role is stereo correspondence. Run downward flow and color detection from the same captured image with honest timestamps. Profile whether repeated conversions, decodes, USB contention, inference concurrency or recording drive the worst delays before changing rates. No full-stack speedup has been measured in this pass.

## What was actually read and executed

Whole relevant source files read: `cameras/camera.py`, `cameras/v4l2_mailbox.py`, `camera_node.py`, `factory.py`, `calibration/binding.py`, `stamps.py`, `trigger_stamps.py`, `flow/flow_setup.py`, `flow/flow_frame.py`, `flow/flow_node.py`, `detection/stream.py`, manager `localization_state.py`, and the examined `LocalizationState`, `DetectionFrame`, and `TargetPose` message contracts. New helpers/launches and changed tests were read in full. Repository instructions and the package context were consulted.

Selected sections, not whole-file audit claims: `flow/flow_timing.py` clock map and exposure alignment; localization `localization_publish.py` constants/verdict/publication contract; `detector_dual_node.py` composed `_Tee`; `detector_frames.py` image/direct intake; `lock_frames.py` capture history/detection intake; launch/default/render infrastructure. The larger ladder, detector worker, every mission, external firmware and every ecosystem repository were **not** reread line by line by this agent.

Evidence logs and harnesses are in the same directory as this report: `yuyv-before.txt`, `yuyv-after.txt`, `flow-before.txt`, `flow-after.txt`, `provenance-before.txt`, `provenance-after.txt`, `camera-metadata-after.txt`, `capture-roles-after.txt`, `capture-fourcc-after.txt`, `capture-integrity.txt`, `corrupt-buffer-before.txt`, `corrupt-buffer-after.txt`, `run_flow_source_tests.py`, and `run_camera_source_tests.py`. Patch files `01-` through `05-` preserve each committed change. The isolated worktree was clean at handoff.

Physical identities, electrical trigger levels/skew, actual exposure timing, wet calibration/depth accuracy, the final three-camera/Hailo mission graph and sustained full-load age remain unmeasured here. Source corrections and preparation make those tests concrete; they do not turn absent physical evidence into a pass.
