# Three-camera photon-to-thrust integration contract

**Status: proposed architecture and acceptance specification, not a deployed feature.**

Read `host_code_audit.md` for the reviewed SHA and existing implementation. Keep the recovered safety corrections ahead of these feature additions. The board remains the owner of actuator safety and fast attitude/depth control; Kutum owns image processing, target identity, estimation and mission decisions. One manager owns the board connection. Neither vision nor a second estimator opens the serial port independently.

## 1. Capture, pairing and compute ownership

Create a focused `mongla_stereo` package for pair validation, stereo calibration/ray geometry, disparity, target depth and stereo odometry adapters. Extend `mongla_vision` camera capture to three physical identities. Extend `mongla_interfaces` for metadata and observations, and `mongla_manager` for negotiated board timing/uplink. This avoids a second control stack and keeps the existing single-camera APIs usable.

Recommended flow:

1. Srot hardware timer issues a shared front-pair trigger and captures or verifies the actual edge. A command configures a repeating schedule; Kutum does not send 120 software trigger commands per second.
2. Each front capture worker preserves raw driver timestamps, device sequence, payload and immutable capture provenance. The downward worker remains free-running and uses its measured timestamp/exposure relationship.
3. A bounded stereo matcher pairs frames by verified shared acquisition identity. Decode only accepted pairs that a consumer can use. Independent latest-frame mailboxes remain useful for displays and monocular tracking, but combining their latest buffers does not establish a stereo pair.
4. Detection can run on one front color image and/or a rectified copy; both eyes support correspondence and metric depth. Downward tracking and flow continue independently. If a mission pauses semantic detection, it must not pause the stream needed by flow or synchronization.
5. Stereo target observations, flow and other independent sensor measurements reach localization with acquisition times, uncertainty and reset IDs. A single estimator publishes odometry. A single guidance owner produces bounded setpoints, and the board enforces validity and expiry.

Use separate bounded queues and explicit drop counters for raw capture, accepted pairs, inference, flow, records and viewers. A recording or web-viewer backlog must never delay the next control observation. Preserve matched left/right raw data together when recording a stereo sample. Never publish a depth map stamped with the instant of finishing inference.

## 2. Typed sample contract

Names below are design names, not assigned wire IDs. Allocate IDs once jointly with Hengla and generate constants on both sides.

| Contract | Required fields |
|---|---|
| `CaptureMetadata` | physical camera ID; role; boot/session ID; capture configuration generation; device sequence; optional verified trigger sequence; raw timestamp and clock domain; exposure midpoint in a declared common clock; exposure duration; timestamp uncertainty; image size, encoding, crop/binning mode; immutable lens/port/calibration ID; validity/reason |
| `StereoPair` | left/right image references and metadata; common trigger session/generation/sequence; measured or bounded exposure-midpoint skew; whether association is directly verified or inferred; pair age; refusal reason |
| `ClockStatus` | remote boot ID; mapping generation; offset and skew; RTT statistics where available; last observation time; mapping uncertainty; validity; clock-step/reset counts |
| `TargetObservation3D` | stable track ID; semantic class and its provenance; capture stamp; last real observation stamp; optical and body frames; XYZ and covariance; optical depth and slant range as separate quantities; bearing; estimator/source type; inlier counts; mismatch/occlusion confidence; calibration generation; observed/predicted flag; validity/reason |
| `VisualOdometryHealth` | estimator ID; reset counter; input boot/generation IDs; measurement age; timing uncertainty; pose/twist covariance; contributing sensors; track count; excitation/scale status; rejection and dropout reasons |
| `ControlFeedback` | accepted command/session/operation ID; selected observation ID; consumed sample time/age; accepted/rejected reason; saturation; mode; terminal result; fallback reason |

For each state transition, answer: *what new evidence made this valid, what invalidates it, and which consumer proves it was used?* A health topic without a consuming readiness gate is incomplete. Versioned capability discovery must distinguish `unsupported`, `implemented but disabled`, `configured`, `healthy`, and `accepted by control`.

### Stereo pairing invariants

- Both frames come from the intended distinct physical cameras and the same board boot, trigger session and capture configuration generation.
- Equal device sequence numbers are not proof of equal trigger sequence; two cameras can drop different buffers.
- A mode/exposure/restart change flushes pending pairs and requires a new generation and timing validation. Never bridge a dropped frame by assigning the next trigger automatically.
- Capture times refer to exposure midpoint with an explicit conversion from the actual device event. With global-shutter capture, two cameras can still have different trigger-to-exposure delays or exposure lengths; measure both.
- If timestamp uncertainty is bounded by `u_L,u_R`, conservative skew is `abs(t_L-t_R)+u_L+u_R`. Admit a pair only if that bound is below the motion-derived budget.
- Unverified association may support a display or an expressly experimental replay mode. It must not silently receive the same authority as a verified metric measurement.
- A timer schedule does not prove an exposure occurred. Report timer overruns/missed edges and camera acceptance/exposure feedback where the module exposes it. Do not extrapolate through a trigger stop as if pictures were taken.

`TriggerPairer` currently assumes bounded arrival latency. At 120 Hz the period is 8.333 ms. A one-period USB latency excursion can map a frame to the neighboring trigger even if the configured uncertainty window is narrower than 8.333 ms. The helper's own header admits that limit. A test with latency outside that window is not proof of correct pairing for all outliers. Measure the bounds under the full three-camera workload; prefer direct camera sequence/exposure metadata or a measured association mechanism. Unknown means no metric pair.

## 3. Timing and exposure budget derived from motion

Near the principal point of a pinhole/rectified image, a useful first estimate is

`pixel_rate approximately f_px * (abs(omega_rad_s) + abs(v_perp_m_s)/Z_m)`.

This is not a global upper bound. Off-axis rotational terms contain `1+x^2`, `xy` and optical-axis rotation, and axial translation also produces image motion away from the principal point. Compute an upper bound using the full projection Jacobian over the admitted image ROI, depth and motion envelope, including the fitted refractive camera model. With that bound, pair skew must satisfy `dt_pair <= allowed_mismatch_px / pixel_rate_bound`, and exposure must satisfy `T_exp <= allowed_blur_px / pixel_rate_bound`. Use actual camera-origin velocity and angular velocity, adding the relevant motion of the observed target.

**Illustrative operating point, not a measured vehicle setting:** with rectified `f=600 px`, `Z=3 m`, cross-ray velocity `0.5 m/s` and angular speed `1 rad/s`, image motion is about `700 px/s`. A 0.2 px timing error budget permits approximately **286 microseconds** of pair skew; a 0.5 px blur budget permits about **714 microseconds** of exposure. A shared 120 Hz trigger does not alone satisfy either budget. If underwater light requires longer exposure, reduce angular/transverse motion or relax the demonstrated accuracy envelope explicitly.

For `Z=fB/d`, the first-order random disparity contribution is `sigma_Z=Z^2*sigma_d/(fB)`. The relative timing contribution near this model is approximately `abs(delta_Z)/Z = abs(delta_d)/d`; calibration, lens, refraction, temperature and baseline errors add systematic terms. At `f=600 px`, `B=0.12 m`, `Z=3 m`, disparity is 24 px; a 0.2 px mismatch corresponds to about 25 mm depth error before those other errors. Do not use the subpixel format's resolution as a measured disparity error.

The downward camera is not part of the triggered pair. Preserve its independent free-running clock event, exposure correction and uncertainty. Align gyro integration to the actual image interval. The present adaptive flow baseline can be much longer than one 210 Hz frame period, so a 210 fps capture rate is not a 210 Hz independent velocity measurement rate.

## 4. Calibration through the actual housing

Measure both individual lens intrinsics and the assembled pair's extrinsics, with the chosen focus, aperture, stream size/crop/binning, hardware mounting and final port. Record each camera's identity and all parameters in one immutable rig generation. Lock focus and measure repeatability after pressure/thermal cycling or enclosure reopening.

A flat water/glass/air interface is a refractive camera with ray origins and directions dependent on pixel and port geometry. The present direction-only Snell correction is an approximation and expressly omits this displacement. Two reasonable development routes are:

1. Fit a conventional effective underwater stereo calibration over a bounded working volume, then test unseen distances and edge-of-image targets against independent physical measurements. Accept it only where residual systematic error fits the mission budget.
2. Fit the physical refractive model (port plane/normal, lens-to-port spacing, thickness and refractive indices), trace rays, and triangulate their closest intersection. Use a virtual image rectification with measured residuals where required by a standard matcher.

Do not combine an effective underwater calibration with another automatic water-index correction. Do not assume a dome port or use a neighboring manufacturer's lens value. Preserve calibration medium/model in every stream and reject incompatible consumer combinations. The manufacturing baseline recommendation remains conditional on the CAD housing envelope and actual underwater FOV; see the CAD analysis.

Calibrate every full transform `T_BC=(R_BC,r_BC)` from optical camera frame into body FRD, plus IMU and pressure/payload origins. Here `r_BC` points from the body origin to the camera origin, expressed in B. For a point, `p_B=R_BC*p_C+r_BC`. If `v_C` is the velocity of the camera origin relative to the world, expressed in C, then the velocity of the body origin relative to the world, expressed in B, is `v_B=R_BC*v_C-omega_B cross r_BC`. Propagate covariance using the complete Jacobians for the input velocity, gyro, lever arm, orientation and calibrated extrinsics, including cross-covariances where inputs share information; a rotation of the velocity covariance alone is insufficient. The final roll pair creates a reason to test all three angular axes; a sign table obtained by yawing alone does not validate arbitrary roll/pitch.

## 5. What stereo contributes to navigation

- **Metric target approach:** 3D gate posts, drum rim, flare body and intended contact point with covariance and age. Use robust depths from target-specific inlier pixels or fit the known geometry; a box-center disparity may belong to the background through a gate/drum opening.
- **Free-space and collision envelope:** conservative obstacle distances and inflated hull clearance. Unknown/textureless water is unknown space, not a measured empty corridor. Bubbles and particulate backscatter must be rejected or marked uncertain.
- **Stereo visual odometry:** independent inter-frame visual translation/rotation constraints while scene texture and geometry support them. This provides local motion, not absolute pool coordinates or guaranteed drift-free navigation.
- **Cross-check of monocular size/PnP range:** disagreement is evidence to inspect calibration, occlusion or wrong identity; it is not automatically a reason to average two estimates.
- **Map landmarks and reacquisition:** gate/drum/flare geometry can anchor an uncertain local map after correspondence is established. Repeated colors and pool tiles need association rejection; an attractive loop closure can move the vehicle into the wrong place.
- **Floor scale when visible:** the front pair may observe a floor plane and update its local plane estimate. A front-facing rig cannot promise to see the floor at all operating attitudes; no synthetic altimeter should fill those gaps.

Fuse either independent visual constraints or an external VIO output with a documented treatment of shared IMU and prior information. The host RIEKF already consumes board inertial/attitude data; feeding OpenVINS pose as if it were independent while both use that same IMU understates uncertainty. Board consumption of host odometry should be a control-aiding input, not another loop that re-fuses the identical source and echoes a more confident estimate back.

Downward optical flow provides `v ~ h*pixel_motion/(f*dt)` after rotation compensation. It needs floor-relative height or another independently observed scale. Pressure reports submergence, not altitude above an unknown floor. A surveyed floor plus pressure is a conditional scale source; known tile size is another conditional source. Neither makes odometry exact, and both fail over drums, mats with unknown scale, slopes outside the survey, reflection or texture loss. Report rejected intervals as missing information, never zero motion.

## 6. Mission-oriented commands and semantics

| Operation | Proposed integration and result contract |
|---|---|
| Configure/start/stop capture | Typed service through manager; negotiated supported modes, paired exposure, measured generation; capture may run disarmed; propulsion arm is never implied. |
| Query camera/estimator readiness | One readiness snapshot with role identity, rig generation, timing, metric calibration, flow scale, last accepted measurement and board-consumer status. |
| Track/lock target | Extend existing lock ladder with stable target ID and observed/predicted status. Keep class identity independent of model-local integer IDs. |
| Approach target at metres | Extend `vision_align`/`vision_move` deliberately or add a typed action. Require metric source, covariance, target age and braking envelope; do not reinterpret an existing fill percentage argument as metres. |
| Move relative measured displacement | Add a distance/relative-pose action separately from timed `move_*`; define initial frame, covariance tolerance, maximum time/speed, aiding-loss behavior, cancellation and terminal success. |
| Hold position | Bounded control on a fresh local estimate; state exactly which axes are observed. Existing `pause` is a board hold primitive, not proof of horizontal position regulation. |
| Traverse gate | Fit gate plane/posts; approach with inflated hull envelope; confirm trailing point crossing plus uncertainty margin; then count a pass. Reacquire when confidence is lost. |
| Handoff and drop | Front color/3D track to downward monochrome rim/shape tracker; account for payload offset and time of fall; release only with consistent identity, clearance and small relative motion. |
| Surface in a selected area | Require suitable area observation/localization and a checked ascent envelope; abort/surface priority remains above optional bonus-seeking. |
| Reacquire ball | Enable only after pickup hardware, grasp sensing and departure/reentry evidence exist; the camera alone cannot complete physical recovery. |

Every motion result must distinguish reached, timed out, canceled, stale observation, invalid scale, blocked, saturated, control rejected and safety recovery. A result from the old operation cannot complete a new one. Propagate command/session IDs through host, board and terminal feedback.

Use a measured speed-dependent stopping margin:

`required_distance >= speed*worst_observation_to_thrust_delay + speed^2/(2*minimum_demonstrated_braking_accel) + k*sigma_range + hull/tool_clearance`.

This is a design inequality using a bounded braking acceleration, not an assertion of constant hydrodynamic acceleration. Derive the bound from the final vehicle and its worst permitted loading/battery condition. Rate-limit setpoints and make saturation observable. Automatic exposure/rate adaptation should be slow, bounded and generation-aware; the immediate response to poor observation is a lower permitted speed or bounded recovery, not unvalidated camera changes during a critical pass.

## 7. Resource admission on Kutum

Start commissioning with a measured modest pair rate/resolution and preserve unthrottled safe control, then raise rates only against complete-system measurements. A 120 fps sensor setting does not imply 120 stereo inferences/s. Measure capture, JPEG decode, pair validation, rectification, detector, disparity/feature tracker, flow, estimator, recording, Hailo scheduling and board link together under thermal load.

Raw transport examples: two 1280×720×120 YUYV streams require **442.37 MB/s**, before protocol overhead; two 1920×1200×120 YUYV streams require **1,105.92 MB/s**. These are hypothetical uncompressed modes, not claimed device capabilities. Two decoded 1280×720 RGB/BGR images at 120 fps alone move **663.55 MB/s** per full copy. MJPEG reduces USB bytes variably but consumes decode and can create asymmetric frame delivery. Inspect actual negotiated USB speeds, endpoints, root topology, compressed byte-rate distribution and drops on all three cameras; no conclusion follows from connector color alone.

The serial 115200 bit/s 8N1 theoretical payload ceiling is 11,520 bytes/s per direction. Reserve control/heartbeat capacity, then budget real MAVLink framing and bursts for trigger, time sync, IMU, depth and navigation samples. If the board sends every trigger, prove the full downlink budget. If it sends a batched schedule, preserve actual edge/overrun evidence and label inferred events. Increased baud or another transport is a coordinated board/host change with error and restart tests, not a unilateral host setting.

## 8. Acceptance gates

| Gate | Evidence required before enabling the next stage |
|---|---|
| Offline contract | Wrong camera, wrong boot/session/generation/sequence, duplicated/reordered frames, future/stale samples, unknown uncertainty and one-frame latency excursions rejected. Golden frames/packets assert units and signs. |
| Dry capture | Repeated cold boots/replugs preserve three identities. Full workload yields bounded pair skew/age and no hidden frame-pair swaps; camera start/stop leaves propulsion safe. |
| Wet calibration | Independent test target distances and bearings over the mission volume, both center and edges; bias/error distribution, valid coverage and rejection rate reported with exact rig generation. |
| Flow | Known translations and pure yaw/pitch/roll at multiple heights and floor textures; tests over a drum/mat edge and with blank texture; covariance grows on loss. |
| Estimator | Replay late/out-of-order data and resets; compare trajectory with independent reference; report position/yaw error, coverage, innovation consistency and false-good periods. |
| Control | Simulate measured latency and actuator limits; demonstrate bounded braking, saturation behavior, stale-data loss and kill precedence on the restrained final vehicle. |
| Mission | Repeat full-hull gate out/U-turn/back, orange-obstacle avoidance, handoff/drop and abort without changing calibration/configuration mid-run. Score task completion from evidence, not elapsed time. |

No universal millimetre claim or 120 fps requirement is baked into these gates. Choose mission tolerances first, derive timing/range/clearance budgets, then accept the measured system only within that envelope.

## Sources

- [Linux V4L2 buffer timestamp semantics](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html): the driver defines timestamp event and clock; preserve both flags.
- [MAVLink common messages](https://mavlink.io/en/messages/common.html): inspect CAMERA_TRIGGER, TIMESYNC, ODOMETRY, LANDING_TARGET and VISION_SPEED_ESTIMATE before selecting the shared wire contract.
- [Agrawal et al., A Theory of Multi-Layer Flat Refractive Geometry, CVPR 2012](https://www.merl.com/publications/TR2012-047): basis for the refractive ray model limitation.
- [OpenVINS calibration guide](https://docs.openvins.com/gs-calibration.html) and [Kalibr](https://github.com/ethz-asl/kalibr): camera/IMU calibration and excitation requirements; neither validates this underwater housing by itself.
- [Fossen's marine craft model](https://www.fossen.biz/html/marineCraftModel.html): dynamics reference for the board-control plan. Actual system parameters require experiments.
