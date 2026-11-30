# Perception, mission evidence and full-workload latency

Submission date: 1 December 2026, Asia/Dhaka. This document proposes bounded experiments and integration contracts; it does not claim new stereo or navigation capabilities are already implemented. Keep the existing detector, tracking/anchor ladder, manager, motion facade and mission DSL. Improve the evidence each layer accepts and returns.

## 1. One chain of evidence, with independent meanings

| Stage | Must establish | Must not silently substitute |
|---|---|---|
| Capture | Physical unit and mode, clock domain/epoch, timestamp event convention and uncertainty, frame identity | USB arrival for known-invalid exposure time |
| Front stereo pair | Left/right identity, common trigger/association, skew bound, wet calibration/extrinsics generation | Nearest arrival or a same-looking image as proof of simultaneity |
| Detector and tracker | Completed observation versus reset, producer/generation, selected target identity, support pixels and acquisition age | Empty reset for completed negative inference; tracker prediction for a new detection |
| Stereo geometry | Range/XYZ with frame, covariance, valid disparity support, reprojection/consistency and occlusion checks | Whole-box background disparity or monocular semantic depth as measured metric range |
| Downward flow | Actual dt, gyro time alignment and camera lever arm, scale/altitude validity, texture and inlier quality | Pressure depth for floor altitude; pixel travel for metric body displacement |
| Localizer | Consistent frame/origin, covariance/correlation, measurement age and innovations, restart/relocalization state | Repeated use of one image/map fix as independent new information |
| Motion action/DSL | One operation identity, original target and generation, measured progress/residual, explicit success/partial/refusal/abort | Command duration or accepted ACK for achieved distance, alignment or payload effect |
| Output | Fresh control publication identity, coherent configuration, admitted demand and final driver application/fault | Fresh retransmission or telemetry envelope for a newly computed/applied command |

A ladder rung should be useful without claiming more than it observes. Preserve the ladder's recovery behavior while preventing stale timestamps, identity changes, unsupported metrics or a model reload from increasing authority. Keep [#503](https://github.com/fh1m/mongla_ws/issues/503) for operation lifecycle, [#504](https://github.com/fh1m/mongla_ws/issues/504) for effective vision provenance, [#517](https://github.com/fh1m/mongla_ws/issues/517) for front-color/down-mono handoff, and [#520](https://github.com/fh1m/mongla_ws/issues/520) for correlated fusion.

## 2. What to compare, and why

| Candidate | Useful experiment within the present architecture | Required result before adoption |
|---|---|---|
| Existing Hailo detector with targeted retraining and explicit unknown class | Use final wet mission imagery, hard negatives, glare/bubbles, varying range and oblique targets; split datasets by dive/scene | Task precision and false-authorized actions at the required range; quantized HEF parity and measured full-load age |
| Instance segmentation or geometric gate fitting | Separate target pixels from water/background for stereo support, estimate a gate opening/plane or object contact region | Better task geometry and confidence calibration, not merely higher dataset mAP; bounded extra compute and occlusion refusal |
| Existing XFeat/matcher ladder, then LighterGlue as an offline comparator | Compare same image pairs, repetitive pool patterns, viewpoint/illumination changes and target loss; retain geometric verification | Inlier support, false relocalizations, transform observability and runtime budget on actual Kutum |
| Sparse rectified stereo or CPU SGBM baseline | Establish metric error and valid coverage on textured task surfaces before a learned stereo backend | Left/right consistency, reprojection, occlusion and confidence checks; range/tilt/visibility envelope on wet calibration |
| Foundation/Fast Foundation Stereo as offline comparator | Evaluate zero-shot/learned disparity on the same final-rig dataset | A port/compiler/runtime path and sustained latency on owned hardware; CUDA benchmark numbers cannot be transferred to Hailo-8 |
| OpenVINS-style observability-aware VIO concepts or a scoped backend experiment | Compare current estimator against calibrated stereo/IMU replay while preserving manager and motion consumers | Initialization and degeneracy tests, time/extrinsic calibration, covariance consistency, held-out drift and explicit resets |
| Sonar/DVL-assisted fusion | Add independent height/velocity where chosen hardware justifies it | Correct acquisition time, extrinsics, confidence and correlation model; refusal on no-return/bottom-lock loss |

No model is selected merely because it is newer. Keep the current working backend as the baseline, record negative results, and change one factor per ablation. A restored underwater image can help a detector but may introduce geometry-changing artifacts; evaluate raw and enhanced images separately, preserve the raw recording, and calibrate the actual geometric path. Keep task-relevant cropping/resolution decisions measurable, because aggressive downsampling loses the pixel precision that stereo range needs.

The current `kutum/setup.sh` pins HailoRT 4.24.0. Hailo's official model zoo explicitly directs Hailo-8/8L users to its 2.x line and DFC 3.x; master targets other device generations. The retrieved v2.20.0 release describes a models-only update using DFC 3.34.0/HailoRT 4.24.0. This gives a compatible **candidate toolchain**, not evidence that an arbitrary model is compiled, available locally or fast enough. Record exact source/model/compiler versions and representative wet calibration images for quantization. [Official zoo](https://github.com/hailo-ai/hailo_model_zoo), [v2.20.0 release](https://github.com/hailo-ai/hailo_model_zoo/releases/tag/v2.20.0).

The XFeat authors provide an optional LighterGlue matcher and warn that their homography demo assumes a planar scene or pure rotation. Treat that as a geometry constraint, not a universal 6-DOF pose method. [Author implementation](https://github.com/verlab/accelerated_features). OpenVINS documents camera/IMU temporal and extrinsic calibration and first-estimate Jacobians to avoid spurious information in unobservable directions; these concepts support the proposed estimator tests, not a claim of an underwater-ready drop-in replacement. [Calibration](https://docs.openvins.com/gs-calibration.html), [observability](https://docs.openvins.com/fej.html).

## 3. Capture-to-decision age under the full workload

The existing `tools/bench/vision_latency_bench.py` subscribes to images/detections. It cannot observe controller consumption or physical output. Its old opening claim about when the control loop acts was therefore too broad. The bounded tool PR reports **header-event to subscriber receipt**, preserves invalid/future/reset samples, adds p99 and raw JSON, records actual duration and tool identity, and refuses to turn an empty/interrupted/clock-invalid run into a receipt-budget pass. It deliberately does not certify exposure or decision latency.

The Linux V4L2 API specifies separate timestamp-clock and timestamp-source flags; the driver selects the event and clock. Neither global shutter nor a monotonic timestamp proves the exact physical exposure convention of the owned USB bridge. [Kernel documentation](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html).

For [#522](https://github.com/fh1m/mongla_ws/issues/522), instrument a joinable record from trigger/exposure identity through source dequeue, decoding, model queue/start/end, geometric estimation, lock/localizer update, controller consumption, serial dispatch, board control publication and Pico output application. Carry capture provenance into the actual decision record. Store clock-map uncertainty and boot epochs; reject ambiguous associations instead of fabricating an end-to-end duration. `ros2_tracing` can add ROS callback/message-flow evidence, but custom data lineage and hardware timing still need their own tracepoints. [Primary tracing implementation](https://github.com/ros2/ros2_tracing).

Use a fixed, versioned full-load profile: both front cameras, down camera, detection, stereo, tracking/anchors, flow, localizer, mission action loop, telemetry, intended recording and the operator viewer. Record modes, byte rates, thread/process affinity if used, Hailo scheduler state, CPU/GIL/thermal/USB statistics, serial utilization, queue depth and drop/rejection reasons. Include cold start and steady hot operation. Compare full load against one component disabled at a time to identify the actual bottleneck.

Do not raise capture or inference rates to hide a queue. Bound queues and replace stale pending work where the algorithm permits it; retain exact stereo pairs and temporal dependencies where it does not. Keep one Hailo owner and the existing demand-driven decode/mailbox design. Measure observer overhead by repeating the same profile with and without optional tracing/visualization. Report p50/p95/p99 and maximum, run duration/sample counts, every deadline miss, valid coverage and first/last observation gaps; a percentile alone cannot describe a camera that stopped.

Choose deadlines from task geometry. For a simplified constant closing speed `v`, sensing/decision age `A`, available deceleration `a>0`, and a conservative clearance margin `m`, stopping distance has at least the components `vA + v²/(2a) + m`. Uncertain acceleration, thrust lag, range covariance and motion during exposure require extra terms or a more complete reachable-set calculation. Similarly, angular image error grows with angular speed and age. These equations guide experiments; the actual deceleration and timing bounds must be measured before a speed/clearance limit is accepted.

## 4. Mission experiments and truthful outcomes

| Scenario | Required observation and outcome |
|---|---|
| Front target found, approached and then lost | Keep target identity and last valid covariance; bounded reacquisition or explicit abort, no stale lock treated as current evidence |
| Left camera disconnects or trigger resets | Invalidate metric stereo immediately; allow only separately qualified bearing-only behavior; clear pair epoch |
| Front color target enters down mono view | Associate using motion, geometry and temporal continuity; never claim mono color classification; refuse ambiguous identity |
| Textureless/sloped floor or altimeter blind zone | Flow scale/quality invalidates; no completed metric translation from unsupported integration |
| Repeated pattern creates a false map match | Geometric and temporal consistency plus innovation gates prevent covariance collapse and unsafe relocalization |
| Controller is saturated or a thruster fails | Publish remaining task authority and achieved/model-estimated residual; measured action may return partial/refusal instead of success |
| Payload ACK is lost or OFF is rejected | Retain uncertain outcome and the existing no-double-fire/cleanup semantics; do not turn a retry into a duplicate effect |
| Model/camera/board restarts during an action | Generation/boot change invalidates old evidence and operation results; recovery requires new admission under the existing DSL |

The final acceptance sequence is capabilities first, then integrated mission trials: verified mechanical/output chain; camera and clock qualification; measured one-axis control and braking; valid stereo/flow/localizer observations; bounded action completion; then complete task runs with controlled fault injection. The exact sequence and thresholds belong to the existing GitHub owners and the final rig's data. This audit supplies executable software evidence and test plans, not a claim that autonomous water behavior has already been demonstrated.
