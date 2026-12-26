> Audit R4 correction (2026-11-30): historical INDI/cascade verdicts and derived
> inertia figures in this ledger are not current qualification evidence. Issues
> #469/#470 correct torque normalization and displaced-fluid inertia. The new
> simulation sensitivity run is explicitly exploratory, uses unmeasured actuator
> dynamics, and supports no vehicle/controller winner claim. Preserve the old
> entries as historical results with this qualification; remeasure before use.

# Measured bars — every number the stack ships, and what measured it

**One table per subsystem.** Each row is a constant we ship, the value measured
for it, the conditions of that measurement, and the bar it has to clear.

**These are not gates.** Nothing here refuses to run. `test_bars.py` fails when
a shipped constant drifts away from the measurement that justified it, and each
row names the evidence so the next person can re-derive rather than re-guess.

**Why this file exists.** Round 34 produced four retractions in one round — the
25 s gap, cross-water transfer, `underwater.recommend()`, and CLAHE. Every one
was a number recorded *without a bar*: no stated pass/fail, no held-out
control, no guard. A number with no bar cannot be wrong, so it never gets
checked — it just gets quoted, and eventually shipped.

**How to read the "measured" column.** A value with no stated conditions is
not a measurement. Every row says what it was measured on, because the same
quantity has different values on different footage, and pretending otherwise
is how `recommend()` happened.

<!-- contents:begin -->
**Contents.** Every entry, in order. *Taken back* marks a number later retracted;
*measured, not adopted* marks an option the measurement said no to.

- [1. Vision — detection](#1-vision--detection)
- [2. Vision — continuity (the lock ladder)](#2-vision--continuity-the-lock-ladder)
- [3. Vision — pipeline](#3-vision--pipeline)
- [4. Control — srot link](#4-control--srot-link)
- [5. Known gaps — measured, and open](#5-known-gaps--measured-and-open)
- [Method rules these bars encode](#method-rules-these-bars-encode)
- [6. `range_gain_floor` — measured, and the answer is "leave it off"](#6-range_gain_floor--measured-and-the-answer-is-leave-it-off) — *measured, not adopted*
- [7. Confidence-adaptive measurement noise — measured, live and on real data](#7-confidence-adaptive-measurement-noise--measured-live-and-on-real-data)
- [8. The feature backend for the anchor rung — benched, not chosen](#8-the-feature-backend-for-the-anchor-rung--benched-not-chosen) — *measured, not adopted*
- [9. Plane tilt from the anchor homography — correct, and only COARSE on real water](#9-plane-tilt-from-the-anchor-homography--correct-and-only-coarse-on-real-water)
- [10. Optical-flow velocity — measured on the bench, global-shutter camera](#10-optical-flow-velocity--measured-on-the-bench-global-shutter-camera)
- [11. The inertial data the board actually gives — measured, not assumed](#11-the-inertial-data-the-board-actually-gives--measured-not-assumed)
- [12. De-rotation, calibrated on the rigid camera+IMU rig](#12-de-rotation-calibrated-on-the-rigid-cameraimu-rig)
- [13. The bottom camera AS A DVL — verified live against a tape, 2026-09-07](#13-the-bottom-camera-as-a-dvl--verified-live-against-a-tape-2026-09-07)
- [14. Board-clock stamping — measured on the vehicle, 2026-09-07](#14-board-clock-stamping--measured-on-the-vehicle-2026-09-07)
- [15. The return leg — RETRACTING "0.0 %", in both directions, 2026-09-07](#15-the-return-leg--retracting-00--in-both-directions-2026-09-07) — *taken back*
- [16. Gyro-aided LK: MEASURED AND REJECTED. Rotation ripeness instead. 2026-09-07](#16-gyro-aided-lk-measured-and-rejected-rotation-ripeness-instead-2026-09-07) — *taken back*
- [17. The calibration was wired to the WRONG CAMERA, both ways. 2026-09-07](#17-the-calibration-was-wired-to-the-wrong-camera-both-ways-2026-09-07) — *taken back*
- [18. The launch path reads 106.5 % of truth. Four wrong causes first. 2026-09-07](#18-the-launch-path-reads-1065--of-truth-four-wrong-causes-first-2026-09-07)
- [18b. The original in-progress entry, kept](#18b-the-original-in-progress-entry-kept)
- [19. De-rotation measured THREE WAYS on the vehicle: OFF wins. 2026-09-07](#19-de-rotation-measured-three-ways-on-the-vehicle-off-wins-2026-09-07) — *measured, not adopted*
- [20. The de-rotation gains, re-derived on this mount. THE SIGN WAS WRONG. 2026-09-07](#20-the-de-rotation-gains-re-derived-on-this-mount-the-sign-was-wrong-2026-09-07) — *taken back*
- [21. The fitted gains were REFUTED by the validation A/B. Default is 0. 2026-09-07](#21-the-fitted-gains-were-refuted-by-the-validation-ab-default-is-0-2026-09-07) — *taken back*
- [22. My own "refused intervals lose travel" fix — MEASURED AND WITHDRAWN. 2026-09-07](#22-my-own-refused-intervals-lose-travel-fix--measured-and-withdrawn-2026-09-07) — *taken back*
- [23. Motion blur: the shutter, not the detector. Measured + SOTA. 2026-09-07](#23-motion-blur-the-shutter-not-the-detector-measured--sota-2026-09-07)
- [§24. THE RETURN LEG IS VISUALLY UNSUPPORTED — and three measurements said three different things](#24-the-return-leg-is-visually-unsupported--and-three-measurements-said-three-different-things) — *measured, not adopted*
- [§25. THRUSTER TELEMETRY: 958 frames, every one exactly zero. 2026-09-07](#25-thruster-telemetry-958-frames-every-one-exactly-zero-2026-09-07)
- [§26. THE SECOND BOARD, AND `KILL = 0` MEANING TWO THINGS. 2026-09-07](#26-the-second-board-and-kill--0-meaning-two-things-2026-09-07)
- [26. The actuator quantum — the bar every control gain is really tuned against](#26-the-actuator-quantum--the-bar-every-control-gain-is-really-tuned-against)
- [27. Heading — THE EARLIER ENTRY WAS CONTAMINATED](#27-heading--the-earlier-entry-was-contaminated) — *taken back*
- [Forward camera rate — `pi_forward.fps` 15 → 60 (2026-09-09)](#forward-camera-rate--pi_forwardfps-15--60-2026-09-09)
- [Tool aim, and the Ruckig feasibility numbers (2026-09-10)](#tool-aim-and-the-ruckig-feasibility-numbers-2026-09-10)
- [The standoff feature and its validity bound (2026-09-10)](#the-standoff-feature-and-its-validity-bound-2026-09-10)
- [The UPLINK bearing is a WATER bearing (2026-09-10)](#the-uplink-bearing-is-a-water-bearing-2026-09-10)
- [The companion link and the board clock (2026-09-10)](#the-companion-link-and-the-board-clock-2026-09-10)
- [Flat-port refraction in the METRIC POSE path (2026-09-09)](#flat-port-refraction-in-the-metric-pose-path-2026-09-09)
- [SAUVC constants — DERIVED FROM THE RULEBOOK, and two that are NOT measured (2026-09-09)](#sauvc-constants--derived-from-the-rulebook-and-two-that-are-not-measured-2026-09-09)
- [§28. Phase correlation DELETED — the low-texture regime does not exist on real water (2026-09-09)](#28-phase-correlation-deleted--the-low-texture-regime-does-not-exist-on-real-water-2026-09-09) — *taken back*
- [Hailo segmentation decode (2026-09-11, vehicle, `yolov8n_seg` 640×640)](#hailo-segmentation-decode-2026-09-11-vehicle-yolov8n_seg-640640)
- [Dense-field motion estimation (2026-09-11, vehicle, 300 pairs)](#dense-field-motion-estimation-2026-09-11-vehicle-300-pairs)
- [Mask coefficients as an identity descriptor (2026-09-11, vehicle)](#mask-coefficients-as-an-identity-descriptor-2026-09-11-vehicle)
- [Flow front-end: three estimators against TRUTH (2026-09-11, vehicle)](#flow-front-end-three-estimators-against-truth-2026-09-11-vehicle)
- [Do contours cost the pipeline anything? (2026-09-11, vehicle)](#do-contours-cost-the-pipeline-anything-2026-09-11-vehicle)
- [The mission launch ran BOTH detectors (2026-09-11, vehicle)](#the-mission-launch-ran-both-detectors-2026-09-11-vehicle)
- [The stack over the real frame archive (2026-09-11, vehicle, 200 frames)](#the-stack-over-the-real-frame-archive-2026-09-11-vehicle-200-frames)
- [Scouting: nemo_auv (2026-09-11) -- ADOPT NOTHING, KEEP THE FAILURES](#scouting-nemo_auv-2026-09-11----adopt-nothing-keep-the-failures) — *measured, not adopted*
- [The detector's floor, and where the standoff should be (2026-09-11, vehicle)](#the-detectors-floor-and-where-the-standoff-should-be-2026-09-11-vehicle)
- [SROT sensor health: the zeros that are not a reading (2026-09-11)](#srot-sensor-health-the-zeros-that-are-not-a-reading-2026-09-11)
- [The invariant filter on the vehicle, stationary rig (2026-09-11)](#the-invariant-filter-on-the-vehicle-stationary-rig-2026-09-11)
- [Sun caustics on the floor: flow tracks the waves (2026-09-15, real archive)](#sun-caustics-on-the-floor-flow-tracks-the-waves-2026-09-15-real-archive)
- [10. The actuation chain — measured on the board, and `VISION_YAW_MIN_PCT` is the WRONG MODEL](#10-the-actuation-chain--measured-on-the-board-and-vision_yaw_min_pct-is-the-wrong-model) — *taken back*
- [11. Hailo-8 throughput — the models we actually fly](#11-hailo-8-throughput--the-models-we-actually-fly)
- [11. The closed-loop bench — the plant, and what `MOT_SPIN_MIN` really costs](#11-the-closed-loop-bench--the-plant-and-what-mot_spin_min-really-costs)
- [12. Round 5 — INDI measured against the tuned cascade, and NOT CHOSEN](#12-round-5--indi-measured-against-the-tuned-cascade-and-not-chosen) — *measured, not adopted*
- [13. Live-board checks, 2026-09-23 — a reported catastrophe RETRACTED, and two IMU traps](#13-live-board-checks-2026-09-23--a-reported-catastrophe-retracted-and-two-imu-traps) — *taken back*
- [14. "The Hailo is running our models at a fifth of its capability" — RETRACTED the same hour](#14-the-hailo-is-running-our-models-at-a-fifth-of-its-capability--retracted-the-same-hour) — *taken back*
- [15. The depth loop, closed for the first time](#15-the-depth-loop-closed-for-the-first-time)
- [16. `DEPTH_LOST_ASCENT` — the escape, and the ballast limit it implies](#16-depth_lost_ascent--the-escape-and-the-ballast-limit-it-implies)
- [17. The camera chain, measured end to end — and "the ROS graph costs 45 %" RETRACTED](#17-the-camera-chain-measured-end-to-end--and-the-ros-graph-costs-45--retracted) — *taken back*
- [18. DINOv2 on the Pi, finally measured — 3 seconds per frame](#18-dinov2-on-the-pi-finally-measured--3-seconds-per-frame)
- [19. Feature front-ends priced on OUR hardware — the incumbent wins on speed](#19-feature-front-ends-priced-on-our-hardware--the-incumbent-wins-on-speed)
- [20. How big can the checkpoint bank get? Measured, not assumed](#20-how-big-can-the-checkpoint-bank-get-measured-not-assumed)
- [21. A reference does NOT decay to death — and a correction](#21-a-reference-does-not-decay-to-death--and-a-correction)
- [22. A preloaded bank said "torpedo" while looking at the gate](#22-a-preloaded-bank-said-torpedo-while-looking-at-the-gate)
- [23. Approach-driven acquisition: the premise holds, but not monotonically](#23-approach-driven-acquisition-the-premise-holds-but-not-monotonically)
- [24. The downward camera CAN recognise a place — three bars, not one](#24-the-downward-camera-can-recognise-a-place--three-bars-not-one)
- [25. The identity bar was derived on a configuration production does not use](#25-the-identity-bar-was-derived-on-a-configuration-production-does-not-use)
- [26. XFeat's settings, chosen on our own water — and the benchmark that lied](#26-xfeats-settings-chosen-on-our-own-water--and-the-benchmark-that-lied)
- [27. Preloading across SESSIONS: works for position, not for identity](#27-preloading-across-sessions-works-for-position-not-for-identity)
- [28. XFeat runs on the Hailo-8 — 701 FPS, and the bottleneck moves](#28-xfeat-runs-on-the-hailo-8--701-fps-and-the-bottleneck-moves)
- [29. The bank was building ONE reference — three defects, found by looking](#29-the-bank-was-building-one-reference--three-defects-found-by-looking)
- [30. XFeat cannot arbitrate weak detections yet — and the reason names the fix](#30-xfeat-cannot-arbitrate-weak-detections-yet--and-the-reason-names-the-fix)
- [31. §30 WITHDRAWN — the failure was the wrong detector, not the bounding box](#31-30-withdrawn--the-failure-was-the-wrong-detector-not-the-bounding-box) — *taken back*
- [32. XFeat and the detector CAN share the chip — and the anchor's 3 Hz is obsolete](#32-xfeat-and-the-detector-can-share-the-chip--and-the-anchors-3-hz-is-obsolete)
- [33. The bank ran the backbone FIVE TIMES per lookup](#33-the-bank-ran-the-backbone-five-times-per-lookup)
- [34. The bank runs on the VEHICLE — and two defects only hardware could find](#34-the-bank-runs-on-the-vehicle--and-two-defects-only-hardware-could-find)
- [35. THE WHOLE LADDER, ON THE VEHICLE, LOSING NOTHING](#35-the-whole-ladder-on-the-vehicle-losing-nothing)
- [36. THE LADDER ON HARD INPUT — AND A FIXTURE THAT REPLACES A PERSON](#36-the-ladder-on-hard-input--and-a-fixture-that-replaces-a-person)
- [37. WHAT THE BOARD'S IMU SAYS WHEN NOTHING IS MOVING](#37-what-the-boards-imu-says-when-nothing-is-moving)
- [38. XFEAT SURVIVES INT8 ON THE HAILO-8 — THE ARM CLOSES YES](#38-xfeat-survives-int8-on-the-hailo-8--the-arm-closes-yes)
- [39. THE LOOP-CLOSURE DECISION LAYER — BUILT, GUARDED, NEVER FLOWN](#39-the-loop-closure-decision-layer--built-guarded-never-flown)
- [40. EVERY SENSOR'S ROLE, WRITTEN DOWN WHERE IT CAN FAIL](#40-every-sensors-role-written-down-where-it-can-fail)
- [41. THE LOOP-CLOSURE TRUTH TEST — THE BAR HOLDS ON REAL WATER](#41-the-loop-closure-truth-test--the-bar-holds-on-real-water)
- [42. POSE PRECISION: 640 IS 2.74× MORE PRECISE THAN 320 — AND §19 STILL STANDS](#42-pose-precision-640-is-274-more-precise-than-320--and-19-still-stands)
- [43. TIME TO CONTACT, FOR A VEHICLE THAT IS ITSELF MOVING](#43-time-to-contact-for-a-vehicle-that-is-itself-moving)
- [44. THE FLOW SCALE HAS TWO INDEPENDENT WITNESSES — AND THEY HAD NEVER BEEN COMPARED](#44-the-flow-scale-has-two-independent-witnesses--and-they-had-never-been-compared)
- [45. TURBIDITY AS CONFIDENCE CALIBRATION — BUILT, OFF, AND HONEST ABOUT ITS CONSTANT](#45-turbidity-as-confidence-calibration--built-off-and-honest-about-its-constant)
- [46. THE APPROACH SETPOINT IS A BAND, NOT A MINIMUM RANGE](#46-the-approach-setpoint-is-a-band-not-a-minimum-range)
- [47. ROUND 7 — XFEAT FINE-TUNED ON OUR OWN WATER, AND THE CANARY FLIPPED](#47-round-7--xfeat-fine-tuned-on-our-own-water-and-the-canary-flipped)
- [48. THE STANDING RULE: NO CAPABILITY SHIPS UNREACHABLE](#48-the-standing-rule-no-capability-ships-unreachable)
- [49. TWO TRAINING RUNS KILLED SILENTLY — `/tmp` IS A RAM DISK](#49-two-training-runs-killed-silently--tmp-is-a-ram-disk)
- [50. HOW LONG A REAL GAP LASTS — THE NUMBER THE LADDER WAS NEVER SIZED ON](#50-how-long-a-real-gap-lasts--the-number-the-ladder-was-never-sized-on)
- [51. THE SAME MEASUREMENT ON REAL WATER — AND §50'S CANDIDATE IS WITHDRAWN](#51-the-same-measurement-on-real-water--and-50s-candidate-is-withdrawn) — *taken back*
- [52. WHY THE FINE-TUNE FAILED: WE TRAINED AT A RESOLUTION WE NEVER RUN](#52-why-the-fine-tune-failed-we-trained-at-a-resolution-we-never-run)
- [53. ROUND 7 CLOSES **NO** — AND THE SCORER WAS THE DEFECT](#53-round-7-closes-no--and-the-scorer-was-the-defect)
- [54. 179 IDENTITY SWITCHES — AND WHY XFEAT IS THE FIX, NOT THE FAILURE](#54-179-identity-switches--and-why-xfeat-is-the-fix-not-the-failure)
- [55. NEVER LOSING THE TARGET: THE CASCADE, AND THE ONE STAGE NOBODY ELSE HAS](#55-never-losing-the-target-the-cascade-and-the-one-stage-nobody-else-has)
- [56. THE DETECTOR SEES THE TARGET DURING 100 % OF ITS OWN GAPS](#56-the-detector-sees-the-target-during-100--of-its-own-gaps)
- [57. BEFORE THE MODEL RUNS: THE CAMERA IS ARGUING WITH ITSELF](#57-before-the-model-runs-the-camera-is-arguing-with-itself)
- [58. THE MODEL-FREE RUNG THAT CANNOT EXIST — four families REJECTED, one reason](#58-the-model-free-rung-that-cannot-exist--four-families-rejected-one-reason) — *taken back*
- [59. THE VEHICLE SHIPS THE HALLUCINATING GATE MODEL, AND THE GOOD ONE IS ON DISK](#59-the-vehicle-ships-the-hallucinating-gate-model-and-the-good-one-is-on-disk)
- [60. COLOUR IS NOT A RUNG, EVEN WHEN THE RULEBOOK FIXES IT — built, measured, DELETED](#60-colour-is-not-a-rung-even-when-the-rulebook-fixes-it--built-measured-deleted) — *taken back*
- [61. REDUNDANCY IS NOT UNCONDITIONAL — the ensemble was measured and not chosen](#61-redundancy-is-not-unconditional--the-ensemble-was-measured-and-not-chosen) — *measured, not adopted*
- [62. TIME-TO-CONTACT FROM SCALE — the metres cancel, and the noise does not](#62-time-to-contact-from-scale--the-metres-cancel-and-the-noise-does-not)
- [63. THE APPROACH BAND MATCHED NO CLASS — RETRACTED, a citation around an invented number](#63-the-approach-band-matched-no-class--retracted-a-citation-around-an-invented-number) — *taken back*
- [64. THE LOOP-CLOSURE EVIDENCE WAS MEASURED ON A FILTER IN FREE FALL — RETRACTED AND RE-MEASURED](#64-the-loop-closure-evidence-was-measured-on-a-filter-in-free-fall--retracted-and-re-measured) — *taken back*
- [65. THE MIRROR-BRANCH TEST — slope 0 against slope 2, gated on its own standard error](#65-the-mirror-branch-test--slope-0-against-slope-2-gated-on-its-own-standard-error)
- [66. THE SHIPPED GATE HEF WAS DEGRADED BY ITS OWN FINE-TUNE — level 2 lost 0.34 of confidence that level 0 kept (B-82, issue #47)](#66-the-shipped-gate-hef-was-degraded-by-its-own-fine-tune--level-2-lost-034-of-confidence-that-level-0-kept-b-82-issue-47)
- [67. PLACING A PROP FROM SIGHTINGS — the hull's error enters once, and it is the one that matters](#67-placing-a-prop-from-sightings--the-hulls-error-enters-once-and-it-is-the-one-that-matters)
- [68. THE VEHICLE'S LOOPS HOLD THEIR RATES — and a relative sleep does not](#68-the-vehicles-loops-hold-their-rates--and-a-relative-sleep-does-not)
- [69. THE RESTART POLICY — two decided numbers, two derived, and the vehicle refuted my first camera design (2026-11-10)](#69-the-restart-policy--two-decided-numbers-two-derived-and-the-vehicle-refuted-my-first-camera-design-2026-11-10)
- [70. KUTUM IN THE HEALTH REPORT — the Pi and the Hailo-8 as one machine, graded by their own firmware (2026-11-10)](#70-kutum-in-the-health-report--the-pi-and-the-hailo-8-as-one-machine-graded-by-their-own-firmware-2026-11-10)
- [71. KUTUM'S CLOCK IN THE HEALTH REPORT — the RTC, and a wall clock that moves mid-session (2026-11-10)](#71-kutums-clock-in-the-health-report--the-rtc-and-a-wall-clock-that-moves-mid-session-2026-11-10)
- [72. THE HELD RUNG — a weak box where the lock is: more accurate, and it failed its own safety bar (2026-11-10)](#72-the-held-rung--a-weak-box-where-the-lock-is-more-accurate-and-it-failed-its-own-safety-bar-2026-11-10)
- [73. THE EXECUTOR — what delivering one callback costs, and what that is worth in a real node (2026-11-10)](#73-the-executor--what-delivering-one-callback-costs-and-what-that-is-worth-in-a-real-node-2026-11-10)
- [74. JPEG DECODE — already on the fast path; half-size decode does not apply (2026-11-10)](#74-jpeg-decode--already-on-the-fast-path-half-size-decode-does-not-apply-2026-11-10)
- [79. THE COMPILED SCORE THRESHOLD IS A DEFAULT — the floor is set when the model is configured (2026-11-11)](#79-the-compiled-score-threshold-is-a-default--the-floor-is-set-when-the-model-is-configured-2026-11-11)
- [75. RECTIFY THE IMAGE ONCE AT THE CAMERA — not chosen: 4.68 ms a frame against a 4 ms bar, and points cost 3.7 microseconds (2026-11-10)](#75-rectify-the-image-once-at-the-camera--not-chosen-468-ms-a-frame-against-a-4-ms-bar-and-points-cost-37-microseconds-2026-11-10) — *measured, not adopted*
- [82. THE ARM CLOCK AT 2.8 GHz — kept: +18.2 % CPU work and +13.8 % Hailo rate under full load, 67.5 C, never throttled; 3.0 GHz is slower under load; open bench only (2026-11-11)](#82-the-arm-clock-at-28-ghz--kept-182--cpu-work-and-138--hailo-rate-under-full-load-675-c-never-throttled-30-ghz-is-slower-under-load-open-bench-only-2026-11-11)
- [83. THE HAILORT SERVICE DIES MID-RUN — back in 0.31 s, and its clients fail fast (2026-11-11)](#83-the-hailort-service-dies-mid-run--back-in-031-s-and-its-clients-fail-fast-2026-11-11)
- [76. A REALTIME KERNEL — not chosen: the stock kernel wakes a loaded 50 Hz loop within 0.02 ms once the loop has a realtime priority (2026-11-11)](#76-a-realtime-kernel--not-chosen-the-stock-kernel-wakes-a-loaded-50-hz-loop-within-002-ms-once-the-loop-has-a-realtime-priority-2026-11-11) — *measured, not adopted*
- [77. NUMPY 2 AND A NEWER OPENCV ON KUTUM — not chosen: 10 to 16 % of the hot path, and cv_bridge stops converting (2026-11-11)](#77-numpy-2-and-a-newer-opencv-on-kutum--not-chosen-10-to-16--of-the-hot-path-and-cv_bridge-stops-converting-2026-11-11) — *measured, not adopted*
- [78. CV_BRIDGE REPLACED — the same bytes, a frame read 75 times cheaper, and one copy fewer to send (2026-11-11)](#78-cv_bridge-replaced--the-same-bytes-a-frame-read-75-times-cheaper-and-one-copy-fewer-to-send-2026-11-11)
- [80. THE HAILORT SERVICE — two processes on one chip, at no cost a frame; built, measured, not installed (2026-11-11)](#80-the-hailort-service--two-processes-on-one-chip-at-no-cost-a-frame-built-measured-not-installed-2026-11-11)
- [81. THE RTC IS NOT A CONTROL CLOCK — one-second steps, read with tens of milliseconds of jitter (2026-11-11)](#81-the-rtc-is-not-a-control-clock--one-second-steps-read-with-tens-of-milliseconds-of-jitter-2026-11-11)
- [84. THE OPERATOR'S VIDEO IS THE CAMERA'S OWN JPEG — 0.062 ms a frame, boxes drawn by the browser (2026-11-12)](#84-the-operators-video-is-the-cameras-own-jpeg--0062-ms-a-frame-boxes-drawn-by-the-browser-2026-11-12)
- [85. GLOBAL-SHUTTER EXPOSURE AT SPEED — dynamic framerate on keeps 210 fps and a picture; off is black (2026-11-18)](#85-global-shutter-exposure-at-speed--dynamic-framerate-on-keeps-210-fps-and-a-picture-off-is-black-2026-11-18)
- [86. THE SERVICE COSTS 6 MS AN INFERENCE — one vision process opening the chip directly detects 55 % more than one process per camera (2026-11-18)](#86-the-service-costs-6-ms-an-inference--one-vision-process-opening-the-chip-directly-detects-55--more-than-one-process-per-camera-2026-11-18)
- [87. THE WHOLE VISION GRAPH AT ONCE — both detectors, the lock ladder and flow live in one process: forward at the camera's rate, downward 32 Hz, 2.7 GB free (2026-11-18)](#87-the-whole-vision-graph-at-once--both-detectors-the-lock-ladder-and-flow-live-in-one-process-forward-at-the-cameras-rate-downward-32-hz-27-gb-free-2026-11-18)
- [88. TRACKERS AGAINST TRUTH — the shipped OC-SORT more than doubles recall at the vehicle's bars, ByteTrack and track-before-detect are rejected, and the gate model loses 70 % of its recall in another pool (2026-11-18)](#88-trackers-against-truth--the-shipped-oc-sort-more-than-doubles-recall-at-the-vehicles-bars-bytetrack-and-track-before-detect-are-rejected-and-the-gate-model-loses-70--of-its-recall-in-another-pool-2026-11-18)
- [89. FLOW IN THE CAMERA'S PROCESS — the downward detector gains 37 %, flow keeps 110 frames a second, total CPU unchanged (2026-11-18)](#89-flow-in-the-cameras-process--the-downward-detector-gains-37--flow-keeps-110-frames-a-second-total-cpu-unchanged-2026-11-18)
- [90. RETRODICTION ON THE PI — 4 to 6 % of a core while moving, so it stays off until its benefit is measured (2026-11-18)](#90-retrodiction-on-the-pi--4-to-6--of-a-core-while-moving-so-it-stays-off-until-its-benefit-is-measured-2026-11-18)
- [91. ODOMETRY ARRIVAL — the localiser's 10 Hz never gaps past 105.76 ms, so loop closure refuses odometry older than 0.5 s (2026-11-19)](#91-odometry-arrival--the-localisers-10-hz-never-gaps-past-10576-ms-so-loop-closure-refuses-odometry-older-than-05-s-2026-11-19)
- [92. XFEAT AS ITS AUTHORS RUN IT — +38 % correct matches on warped frames, +8 % on real pairs; semi-dense is removed (2026-11-19)](#92-xfeat-as-its-authors-run-it--38--correct-matches-on-warped-frames-8--on-real-pairs-semi-dense-is-removed-2026-11-19)
- [93. LIGHTERGLUE ON THE ANCHOR'S CPU — better fits, but not inside the 333 ms anchor cycle (2026-11-19)](#93-lighterglue-on-the-anchors-cpu--better-fits-but-not-inside-the-333-ms-anchor-cycle-2026-11-19)
- [94. VISUAL ODOMETRY FROM XFEAT — LK already does it better inside the same solver (2026-11-19)](#94-visual-odometry-from-xfeat--lk-already-does-it-better-inside-the-same-solver-2026-11-19)
- [95. ONE HAILO-8, THREE NETWORKS — XFeat at the anchor's rate costs the detectors nothing, and scheduler priority buys nothing (2026-11-19)](#95-one-hailo-8-three-networks--xfeat-at-the-anchors-rate-costs-the-detectors-nothing-and-scheduler-priority-buys-nothing-2026-11-19)
- [96. STARK-LIGHTNING AS A LADDER RUNG — 6.7 ms a call on the Hailo-8, and no longer a hold than the follower (2026-11-20)](#96-stark-lightning-as-a-ladder-rung--67-ms-a-call-on-the-hailo-8-and-no-longer-a-hold-than-the-follower-2026-11-20)
- [97. MONOCULAR DEPTH ON THE HAILO-8 — no network in the Model Zoo carries the floor's scale, so none can give flow its height (2026-11-20)](#97-monocular-depth-on-the-hailo-8--no-network-in-the-model-zoo-carries-the-floors-scale-so-none-can-give-flow-its-height-2026-11-20)
- [98. THE DETECTOR FAMILY — yolov8n matches yolo11n after INT8 and runs 3.3x faster on the Hailo-8 (2026-11-20)](#98-the-detector-family--yolov8n-matches-yolo11n-after-int8-and-runs-33x-faster-on-the-hailo-8-2026-11-20)
- [99. LOCALIZATION ON A REAL BENCH RECORDING — state, verdict and verbs replayed; 7 cm at rest, ZUPT rate is not the limit (2026-11-20)](#99-localization-on-a-real-bench-recording--state-verdict-and-verbs-replayed-7-cm-at-rest-zupt-rate-is-not-the-limit-2026-11-20)
- [100. HEIGHT FROM A DEPTH CHANGE: passes a flat synthetic floor, fails real water (2026-11-21)](#100-height-from-a-depth-change-passes-a-flat-synthetic-floor-fails-real-water-2026-11-21)
- [101. THE TILE GRATING WITH A LANE LINE IN VIEW: fixed on rendered truth, unproven on real footage (2026-11-21)](#101-the-tile-grating-with-a-lane-line-in-view-fixed-on-rendered-truth-unproven-on-real-footage-2026-11-21)
- [102. ONE TEAM HELD OUT: yolov8n stays, the held-out drop is inconclusive (2026-11-21)](#102-one-team-held-out-yolov8n-stays-the-held-out-drop-is-inconclusive-2026-11-21)
- [103. BRIDGE COMPRESSION: off buys no latency, so it stays on (2026-11-21)](#103-bridge-compression-off-buys-no-latency-so-it-stays-on-2026-11-21)
- [104. THE XFEAT ANCHOR costs each composed detector a third of its rate (2026-11-21)](#104-the-xfeat-anchor-costs-each-composed-detector-a-third-of-its-rate-2026-11-21)
- [105. A TAB SWITCH IN THE DESKTOP APP blocked the page for seconds; Vulkan ends it (2026-11-21)](#105-a-tab-switch-in-the-desktop-app-blocked-the-page-for-seconds-vulkan-ends-it-2026-11-21)
- [106. THE BOARD'S YAW AT REST drifts 0.001 deg/min over ten minutes (2026-11-22)](#106-the-boards-yaw-at-rest-drifts-0001-degmin-over-ten-minutes-2026-11-22)
- [107. DE-ROTATION, FITTED ON A RIGID RIG: 98.5 % of a taped slide, against 63 % off (2026-11-22)](#107-de-rotation-fitted-on-a-rigid-rig-985--of-a-taped-slide-against-63--off-2026-11-22)
- [108. THE CAMERA-TO-GYRO OFFSET IN THE FLIGHT MODE: td = -13.4 ms (2026-11-22)](#108-the-camera-to-gyro-offset-in-the-flight-mode-td---134-ms-2026-11-22)
- [109. THE BOARD'S HEADING UNDER HAND MOTION: 3.5 deg rms AT NINE RETURNS (2026-11-22)](#109-the-boards-heading-under-hand-motion-35-deg-rms-at-nine-returns-2026-11-22)
- [110. ONE HAILO COMPILE, TIMED: 53.8 min, OF WHICH THE GPU OPTIMISE IS 24.5 (2026-11-22)](#110-one-hailo-compile-timed-538-min-of-which-the-gpu-optimise-is-245-2026-11-22)
- [111. COLOUR IN THE DETECTOR BEATS A HUE READER AFTER IT: AP50 0.237 AGAINST 0.179 (2026-11-23)](#111-colour-in-the-detector-beats-a-hue-reader-after-it-ap50-0237-against-0179-2026-11-23)
- [112. THE ANCHOR OFF THE LOCK TICK: NO MEASURABLE LOCK-AGE GAIN (142 -> 87 ms RETRACTED, 2026-11-24)](#112-the-anchor-off-the-lock-tick-no-measurable-lock-age-gain-142---87-ms-retracted-2026-11-24) — *taken back*
- [113. FOUR MORE TEAMS' DATA AND 40 MORE EPOCHS DO NOT TRANSFER: mAP50 0.879 AGAINST 0.882 (2026-11-24)](#113-four-more-teams-data-and-40-more-epochs-do-not-transfer-map50-0879-against-0882-2026-11-24)
- [114. DROPPING SIDEWAYS FLARES FROM TRAINING MAKES THE MODEL WORSE: flare AP50 0.635 AGAINST 0.680 (2026-11-25)](#114-dropping-sideways-flares-from-training-makes-the-model-worse-flare-ap50-0635-against-0680-2026-11-25)
- [115. THE FINAL CAD, READ FROM THE STEP: SEVEN THRUSTERS, RANK 6, AND A HULL SHADED BY ITS OWN NORMALS (2026-12-03)](#115-the-final-cad-read-from-the-step-seven-thrusters-rank-6-and-a-hull-shaded-by-its-own-normals-2026-12-03)
- [116. THE DECXIN PAIR ON KUTUM: 60.06 fps AT 1280x720, AND 1280x720 IS A CROP (2026-12-03)](#116-the-decxin-pair-on-kutum-6006-fps-at-1280x720-and-1280x720-is-a-crop-2026-12-03)
- [117. THE BAR30, REFITTED: HEALTHY, 3 CM STEPS, AND THE 15 MBAR BAR HAS 1.28x MARGIN (2026-12-03)](#117-the-bar30-refitted-healthy-3-cm-steps-and-the-15-mbar-bar-has-128x-margin-2026-12-03)
- [118. THE MONO FLOW CAMERA: ONE-CHANNEL DECODE TAKES 54 TO 63 % OF THE COLOUR PATH, SAME PIXELS; A FLOW-ONLY DOWNWARD PROCESS, RATE NOT YET MEASURED (2026-12-08)](#118-the-mono-flow-camera-one-channel-decode-takes-54-to-63--of-the-colour-path-same-pixels-a-flow-only-downward-process-rate-not-yet-measured-2026-12-08)
- [119. THE VELOCITY UPLINK COSTS 680 BYTES A SECOND, IN THE DIRECTION THAT WAS NEVER FULL (2026-12-08)](#119-the-velocity-uplink-costs-680-bytes-a-second-in-the-direction-that-was-never-full-2026-12-08)
- [120. FREE HEAP ON HENGLA c7e4c0d IS 78 824 BYTES, FLAT (2026-12-14)](#120-free-heap-on-hengla-c7e4c0d-is-78-824-bytes-flat-2026-12-14)
- [121. ESC STARTUP POWER 102/38: EVERY START UNDER 0.42 S, AGAINST STALLS AND 10 S BEFORE (2026-12-14)](#121-esc-startup-power-10238-every-start-under-042-s-against-stalls-and-10-s-before-2026-12-14)
- [122. FIRST WATER: HANDS OFF IT HOLDS LEVEL WITHIN 2.3 DEGREES RMS (2026-12-14)](#122-first-water-hands-off-it-holds-level-within-23-degrees-rms-2026-12-14)
- [123. TILE HEIGHT FROM A TILTED CAMERA: worst error 13.4 % to 0.5 % on rendered floors (2026-12-15)](#123-tile-height-from-a-tilted-camera-worst-error-134--to-05--on-rendered-floors-2026-12-15)
- [124. ARATI'S OWN MISSIONS, UNTETHERED: AUTO HOLDS 0.2 M WITHIN A FEW CENTIMETRES (2026-12-15)](#124-aratis-own-missions-untethered-auto-holds-02-m-within-a-few-centimetres-2026-12-15)
- [125. WHAT IS LEFT OF THE JERK IS THE DEPTH LOOP'S D TERM ON PRESSURE NOISE; FUSING THE ICM CUTS IT 2.6x ON THE SAME DATA (2026-12-16)](#125-what-is-left-of-the-jerk-is-the-depth-loops-d-term-on-pressure-noise-fusing-the-icm-cuts-it-26x-on-the-same-data-2026-12-16)
- [126. THE ESCS RUN HOT, THE TURNS LAG A FEEDFORWARD COULD SUPPLY, AND THE BOARD NOW SENDS ITS VIBRATION (2026-12-16)](#126-the-escs-run-hot-the-turns-lag-a-feedforward-could-supply-and-the-board-now-sends-its-vibration-2026-12-16)
- [127. THE BNO DROPOUTS ARE NOT THE JERK, AND THE 500 HZ LOOP RUNS ON A 200 HZ GYRO (2026-12-18)](#127-the-bno-dropouts-are-not-the-jerk-and-the-500-hz-loop-runs-on-a-200-hz-gyro-2026-12-18)
- [128. THE DIVE PLUNGE WAS THE SURFACE PUSH CARRIED UNDER; A SPEED-CLAMPED CASCADE WITH A SEATED TRIM ENDS IT IN THE MODEL (2026-12-18)](#128-the-dive-plunge-was-the-surface-push-carried-under-a-speed-clamped-cascade-with-a-seated-trim-ends-it-in-the-model-2026-12-18)
- [129. THE SET FLOWN FOR THE SAUVC VIDEO: A SOFTER DEPTH LOOP, FOUR TIMES THE ROLL AND PITCH GAIN, AND A ROLL INTEGRATOR THAT HOLDS THE LEGS LEVEL (2026-12-18)](#129-the-set-flown-for-the-sauvc-video-a-softer-depth-loop-four-times-the-roll-and-pitch-gain-and-a-roll-integrator-that-holds-the-legs-level-2026-12-18)
- [130. THE DOWNWARD CAMERA HANGS 119 MM BELOW THE IMU: ITS LEVER ARM IS A PITCH TERM, NOT A YAW ONE (2026-12-20)](#130-the-downward-camera-hangs-119-mm-below-the-imu-its-lever-arm-is-a-pitch-term-not-a-yaw-one-2026-12-20)
- [131. BOTTOM TRACKING IS SCORED LEG BY LEG AGAINST THE TAPE, WITH THE BARS SET BEFORE THE RUN (2026-12-20)](#131-bottom-tracking-is-scored-leg-by-leg-against-the-tape-with-the-bars-set-before-the-run-2026-12-20)
- [132. THE GYRO MUST COVER A FLOW INTERVAL: GAPS AND CLOCK STEPS MEASURED ON THE WATER RUNS (2026-12-21)](#132-the-gyro-must-cover-a-flow-interval-gaps-and-clock-steps-measured-on-the-water-runs-2026-12-21)
- [133. THE CONTROL FLOW TRACKS THROUGH FRAMES: ONE 0.12 S JUMP ACCEPTED WRONG VELOCITIES (2026-12-21)](#133-the-control-flow-tracks-through-frames-one-012-s-jump-accepted-wrong-velocities-2026-12-21) — *taken back*
- [134. THE CONTROL FLOW WINDOW SLIDES: 30 HZ AT THE NOISE OF THE FULL BASELINE (2026-12-21)](#134-the-control-flow-window-slides-30-hz-at-the-noise-of-the-full-baseline-2026-12-21)
- [135. CONTROL FLOW THROUGH TURNS AND ARCS: THE NODE'S OWN ROTATION FIT, NOT A REFUSAL (2026-12-21)](#135-control-flow-through-turns-and-arcs-the-nodes-own-rotation-fit-not-a-refusal-2026-12-21)
- [136. THE SHELL HULL IN THE CAD: CLEARANCES, FOAM AND WHAT IT DOES TO THE ALLOCATION (2026-12-22)](#136-the-shell-hull-in-the-cad-clearances-foam-and-what-it-does-to-the-allocation-2026-12-22)
- [137. A SPEED MODEL THAT FORGETS IN EVERY DIRECTION IS LOST IN A LONG CRUISE (2026-12-23)](#137-a-speed-model-that-forgets-in-every-direction-is-lost-in-a-long-cruise-2026-12-23)
- [138. POINTS THAT AGREE ON NO MOTION ARE NOT A SPEED, AND A SECOND ESTIMATOR THAT DID NOT EARN ITS PLACE (2026-12-23)](#138-points-that-agree-on-no-motion-are-not-a-speed-and-a-second-estimator-that-did-not-earn-its-place-2026-12-23)
- [139. THE DOWNWARD PICTURE IS NOT A MIRROR: STARBOARD READ AS PORT (2026-12-23)](#139-the-downward-picture-is-not-a-mirror-starboard-read-as-port-2026-12-23)
- [140. THE FLOOR'S DEPTH, MEASURED BY THE DIVE (2026-12-23)](#140-the-floors-depth-measured-by-the-dive-2026-12-23)
- [141. THE HULL'S ACCELERATION WAS ON THE WRONG AXES (2026-12-23)](#141-the-hulls-acceleration-was-on-the-wrong-axes-2026-12-23) — *taken back*
- [142. HOW FULL THE BOARD'S LINK IS (2026-12-23)](#142-how-full-the-boards-link-is-2026-12-23)
- [143. THE FLOOR UNDER AN OBJECT: TWO FLAT PLANES, AND THE FARTHER ONE IS MEASURED (2026-12-23)](#143-the-floor-under-an-object-two-flat-planes-and-the-farther-one-is-measured-2026-12-23)
- [144. A CHANGED THRUSTER IS RELEARNT IN SECONDS, FROM THE SIGN OF THE MISS (2026-12-23)](#144-a-changed-thruster-is-relearnt-in-seconds-from-the-sign-of-the-miss-2026-12-23)
- [145. A DIM FLOOR WAS LOST BECAUSE ITS NOISE READ AS SUN (2026-12-23)](#145-a-dim-floor-was-lost-because-its-noise-read-as-sun-2026-12-23)
- [146. MOTION BLUR DOES NOT COST THE FLOW TRACKER ANYTHING THAT MATTERS (2026-12-23)](#146-motion-blur-does-not-cost-the-flow-tracker-anything-that-matters-2026-12-23)
- [147. THE WHOLE MEASURED MISSION, REHEARSED OVER A DRAWN FLOOR AND SCORED (2026-12-23)](#147-the-whole-measured-mission-rehearsed-over-a-drawn-floor-and-scored-2026-12-23)
- [148. A TURN MEASURES WHERE THE CAMERA SITS (2026-12-23)](#148-a-turn-measures-where-the-camera-sits-2026-12-23)
- [149. EVERY DISTANCE AND SPEED VERB, REHEARSED ONCE (2026-12-23)](#149-every-distance-and-speed-verb-rehearsed-once-2026-12-23)
- [150. LOCALIZATION ON THE BOARD'S OWN VELOCITY STREAM: 7 mm a leg to 1 mm, and `retrodict` buys nothing (2026-12-23)](#150-localization-on-the-boards-own-velocity-stream-7-mm-a-leg-to-1-mm-and-retrodict-buys-nothing-2026-12-23)
- [151. THE VISION VERBS IN A CURRENT, AND A GATE PASSED BY A MEASURED LEG (2026-12-23)](#151-the-vision-verbs-in-a-current-and-a-gate-passed-by-a-measured-leg-2026-12-23)
- [152. THE WHOLE SAUVC RUN REHEARSED, AND A SEARCH THAT GOES SOMEWHERE (2026-12-23)](#152-the-whole-sauvc-run-rehearsed-and-a-search-that-goes-somewhere-2026-12-23)
- [153. A PROP FIX PLACES THE HULL, NOT THE LENS, AND A CUT-OFF PROP GIVES NO RANGE (2026-12-23)](#153-a-prop-fix-places-the-hull-not-the-lens-and-a-cut-off-prop-gives-no-range-2026-12-23)
- [154. THE FLOOR READ THROUGH MOVING LIGHT, FROM THE WHOLE PICTURE (2026-12-23)](#154-the-floor-read-through-moving-light-from-the-whole-picture-2026-12-23)
- [155. THREE FLARES BUMPED, AND THE WHOLE SAUVC RUN IN ONE DIVE (2026-12-23)](#155-three-flares-bumped-and-the-whole-sauvc-run-in-one-dive-2026-12-23)
- [156. THE DRUM FOUND FROM THE GATE, AND THE FLARES BEFORE IT (2026-12-23)](#156-the-drum-found-from-the-gate-and-the-flares-before-it-2026-12-23)
- [157. A CURVE A CURRENT DOES NOT BEND, AND TIMED LEGS THAT LEAN ON IT (2026-12-23)](#157-a-curve-a-current-does-not-bend-and-timed-legs-that-lean-on-it-2026-12-23)
- [158. A FLOOR FAINTER THAN THE CAMERA'S NOISE, READ THROUGH MOVING LIGHT (2026-12-24)](#158-a-floor-fainter-than-the-cameras-noise-read-through-moving-light-2026-12-24)
- [159. A FLARE FOUND FROM 4 M BY ITS LENGTH, WHERE A MODEL NEEDS 0.9 M (2026-12-24)](#159-a-flare-found-from-4-m-by-its-length-where-a-model-needs-09-m-2026-12-24)
- [160. BIG PLAIN TILES, READ BY THEIR JOINTS, AND A TURN THAT BENDS THE PICTURE (2026-12-24)](#160-big-plain-tiles-read-by-their-joints-and-a-turn-that-bends-the-picture-2026-12-24)
- [161. THE HEIGHT FROM TWO OR THREE JOINTS, HELD THROUGH SUNLIGHT AND CHECKED AGAINST THE POOL (2026-12-24)](#161-the-height-from-two-or-three-joints-held-through-sunlight-and-checked-against-the-pool-2026-12-24)
- [162. A SPEED IS NEVER A TILE OFF: TWO PICTURES CLOSE TOGETHER SAY WHICH TILE IT WAS (2026-12-24)](#162-a-speed-is-never-a-tile-off-two-pictures-close-together-say-which-tile-it-was-2026-12-24)
- [163. A DARK SHEET ON THE FLOOR, READ BY ITS CREASES, AND A CROSSING THAT GREW (2026-12-24)](#163-a-dark-sheet-on-the-floor-read-by-its-creases-and-a-crossing-that-grew-2026-12-24)
- [164. Speed and height over any floor, in any light (2026-12-24)](#164-speed-and-height-over-any-floor-in-any-light-2026-12-24)
- [165. The floor's speed beside a working detector: late, so the hull drifted (2026-12-24)](#165-the-floors-speed-beside-a-working-detector-late-so-the-hull-drifted-2026-12-24)
- [166. Detectors judged in pools they never saw (2026-12-25)](#166-detectors-judged-in-pools-they-never-saw-2026-12-25)
- [167. Where the map of the run says a prop stands, against where it stood (2026-12-25)](#167-where-the-map-of-the-run-says-a-prop-stands-against-where-it-stood-2026-12-25)
- [168. The floor read off the tiles is kept by the way covered (2026-12-25)](#168-the-floor-read-off-the-tiles-is-kept-by-the-way-covered-2026-12-25)
- [169. One thing on one line of sight is one place (2026-12-25)](#169-one-thing-on-one-line-of-sight-is-one-place-2026-12-25)
- [170. How a measured leg starts and ends (2026-12-25)](#170-how-a-measured-leg-starts-and-ends-2026-12-25)
- [171. Through a gate and into a pole in one move of the board's (2026-12-25)](#171-through-a-gate-and-into-a-pole-in-one-move-of-the-boards-2026-12-25)
- [172. The finals mission on three arenas (2026-12-25)](#172-the-finals-mission-on-three-arenas-2026-12-25)
- [173. The ball over the drum (2026-12-25)](#173-the-ball-over-the-drum-2026-12-25)
- [174. The whole plan in one run, and what a detector is worth (2026-12-26)](#174-the-whole-plan-in-one-run-and-what-a-detector-is-worth-2026-12-26)
- [175. What a flare is called, and what the map makes of it (2026-12-26)](#175-what-a-flare-is-called-and-what-the-map-makes-of-it-2026-12-26)
- [176. A colour reader that can say none (2026-12-26)](#176-a-colour-reader-that-can-say-none-2026-12-26)
- [177. A lane line that is a flare (2026-12-26)](#177-a-lane-line-that-is-a-flare-2026-12-26)
- [178. The detector of the finals: `sauvc_v8s` (2026-12-26)](#178-the-detector-of-the-finals-sauvc_v8s-2026-12-26)
- [179. A range from two eyes, beside the range of a box's size (2026-12-26, simulated)](#179-a-range-from-two-eyes-beside-the-range-of-a-boxs-size-2026-12-26-simulated)
- [180. Two things that were not worth their cost: 960 pixels, and a model of the whole drum set (2026-12-26)](#180-two-things-that-were-not-worth-their-cost-960-pixels-and-a-model-of-the-whole-drum-set-2026-12-26)
- [181. What the hull does while its bottom camera is blind (2026-12-26, simulated)](#181-what-the-hull-does-while-its-bottom-camera-is-blind-2026-12-26-simulated)
- [182. How near the hull keeps to a drawn line (2026-12-26, simulated)](#182-how-near-the-hull-keeps-to-a-drawn-line-2026-12-26-simulated)
<!-- contents:end -->

---

## 1. Vision — detection

> **Warning: Every `conf` figure below 0.20 is a no-op on `gate_rescue_repair`.**
> Each HEF bakes its NMS score threshold at compile time, and parsing all four
> found one custom model compiled at the stock bar: `sauvc_sim` 0.050,
> `bin_fire_blood` 0.050, **`gate_rescue_repair` 0.200**, stock `yolov11n`
> 0.200. On the gate model the chip emits nothing below 0.200, so `conf` 0.08,
> 0.10 and 0.15 are one configuration and the "real underwater p10 0.167" row
> describes detections it never delivers. The bars below hold on the 0.050
> models and on the GPU/ONNX path. See **B-58**; the fix is recompiling
> `gate_rescue_repair` at 0.05, after which this sweep must be re-run on the
> HEF before these bars are quoted as live for that model.
>
> **Corrected 2026-11-11 (section 79):** the compiled value is a default, not
> a floor. The detector now configures every graph at 0.05 whatever it was
> compiled with, so a model compiled at 0.200 no longer needs a recompile to
> run below it.

| quantity | shipped (file) | measured | bar |
|---|---|---|---|
| detector `conf` floor | `0.10` — `profiles.py` murky/clear | 0.15→0.10 buys **+0.0..+3.0** pts recall, costs **0.0..−8.3** pts precision on 7 labelled held-out pairs; F1 knee 0.25–0.50 in 5 of 7 | **0.08 ≤ conf ≤ 0.15.** Below 0.08 is unmeasured; above 0.15 loses the cross-venue gate. Do NOT move on presence evidence — presence counts a false box as a detection |
| detector `conf` (close work) | `0.15` — `profiles.py` close/fast | same table; every knee ≥ 0.25 | ≥ 0.10 |
| preprocessing | `off` — **all four profiles** | CLAHE never positive in **17** configurations (4 props, 3 venues, 39× sharpness range); gate 30.4 → **1.2 %** | **stays off in every profile.** Guarded: `test_no_profile_enables_preprocessing` |
| tracker `high_conf_det_threshold` | clamped to live `conf` — `roboflow_tracker.py` | real underwater scores p10 **0.167** / p50 **0.258** / p90 0.439; only **0.6 %** cleared the old 0.6 | must be ≤ detector `conf`, or the tracker emits nothing |
| cross-session recall | — (model choice) | same prop, 3 venues, 16× sharpness: **97.5 → 93.3 %**. Same prop, 2 *models*: **73 % vs 29 %** | **≥ 60 % on the WORST held-out session.** Rank with `tools/studies/model_select.py` |

## 2. Vision — continuity (the lock ladder)

Measured at **native frame rate**, 300 consecutive frames × 3 windows × 5 clips,
conf 0.10 — 71 real gaps. A *sampled* sweep cannot measure this at all
(`tools/studies/gap_distribution.py` docstring says why).

    gap  p50 0.155 s   p90 0.651 s   p99 2.418 s   max 4.00 s

| rung | shipped | covers | bar |
|---|---|---|---|
| `VISION_FRESH_ZERO_S` | 0.20 s — `motion_vision/` | 56.3 % of gaps | ≥ p50 (0.155 s) |
| `vision.coast_s` | 0.80 s — `vision_tunables.py` | **91.5 %** | **≥ p90 (0.651 s)** — currently 23 % margin |
| `vision.lost_grace_s` | 1.00 s — `vision_tunables.py` | 91.5 % | > `coast_s` |
| kalman `max_predict_s` | 1.50 s — `tracker_node.py` | 94.4 % | > `lost_grace_s` |
| `track_buffer` | 5.00 s (150 at 30 Hz frames) — `tracker_node.py`; **shipped 2.0 s until 2026-11-06**, below this bar (B-83) | **100 %** | ≥ p99 (2.418 s) |
| `DETECTION_LIVE_S` | 0.098 s (48 ms p95 capture→arrival + one detector interval, observed live by `lock_node`) — `lock_state.py` | below the p50 gap on purpose | a detection older than this has MISSED at least one frame, so a follower on the current frame outranks it (issue #33); the 48 ms is the latency `lock_node` measured, not a gap statistic |

**Verdict: the ladder is correctly sized.** `coast_s` sits just above the p90,
which is exactly what it is for — routine flicker — and nothing in the archive
exceeds `track_buffer`. This is the first time any of it was checked against
footage rather than against the next rung up.

## 3. Vision — pipeline

| quantity | shipped | measured | bar |
|---|---|---|---|
| photon → detections | — | **18.0 ms** median (round 32) B-61 | ≤ 25 ms |
| detection rate, Hailo-8 | — | **80.9 Hz** standalone, **53.9 Hz** through the ROS graph B-61 | ≥ 30 Hz |

> **Caution: The two rows above, and the INT8 confidence figure below, were all
> taken through the HEF path while it fed the chip BGR where the model
> expects RGB (B-61, fixed 2026-09-25).** Timing is probably unaffected —
> a colour swap costs no cycles — but nothing was measured to confirm
> that, and the *accuracy* figures taken on that path are meaningless:
> the detector was answering a different question. Re-take them before
> quoting. Every figure measured through the `.pt`/ONNX path is
> unaffected, because ultralytics converts internally.
>
> **Key point: RE-TAKEN 2026-09-25 on the fixed path**, `hailo_latency.py`, the
> 1 038-frame HEF, on the vehicle:
>
> | queue depth | throughput | box age median | p95 | max |
> |---|---|---|---|---|
> | **1** | **99.0 Hz** | **10.05 ms** | 10.43 ms | 13.25 ms |
> | 2 | 98.9 Hz | 15.87 ms | 20.11 ms | 23.28 ms |
> | 4 | 99.0 Hz | 25.53 ms | 40.07 ms | 42.91 ms |
> | 8 | 99.1 Hz | 45.63 ms | 80.02 ms | 83.03 ms |
>
> Throughput is flat across depth — the chip is the bottleneck, not the
> queue — so **depth 1 is free**: the same 99 Hz at a quarter of the box age
> that depth 4 gives. 99.0 Hz against the old 80.9 Hz standalone figure
> confirms the colour bug cost no cycles, and that the properly-calibrated
> HEF is if anything faster. The through-the-graph number (was 53.9 Hz) has
> NOT been re-taken and still carries the B-61 caveat.
>
> **Key point: HEF vs `.pt` AGREEMENT, re-measured 2026-09-25** on whole clips rather
> than the three frames B-61 was confirmed with — 200 frames each, conf 0.05,
> best detection per frame:
>
> | clip | `.pt` | HEF |
> |---|---|---|
> | `gate.mkv` | 100 % det, `gate` x200, p50 **0.79**, p10 0.70 | 100 % det, `gate` x198 + `rescue` x2, p50 **0.73**, p10 0.63 |
> | `torpedo.mkv` | 100 % det, `gate` x200, p50 **0.59** | 100 % det, `gate` x200, p50 **0.55** |
>
> Same class, same detection rate, and **INT8 costs 0.04–0.06 of confidence**.
> **Key point:** That replaces the retracted "INT8 costs ~0.08" figure, which was measured
> on the swapped-colour path and meant nothing. The two `rescue` frames out of
> 200 are the only class disagreement.
>
> **Warning:** It also confirms **B-60 on the accelerator**, not just on the `.pt`:
> `torpedo.mkv` contains no gate and the HEF reports one on **200/200 frames**
> at p50 0.55. The detector's learned concept is wrong on both paths, which is
> what makes it a model problem rather than a quantisation one.
>
> **Warning: Attempted 2026-09-25 and BLOCKED ON HARDWARE, not on effort.**
> `vision_pi.launch.py` starts `detector_dual_node`, which opens BOTH cameras;
> only one is currently plugged into the vehicle (a single Sonix USB camera,
> `/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_2.0_Camera_SN0001-*`).
> The forward camera opened; the downward retried five times on a
> `/dev/arati_cam_downward` symlink that does not exist, and no detections
> were ever published. Note the udev rules are also absent — the launch's
> documented `device_path:=/dev/arati_cam_<forward|downward>` names symlinks
> this Pi does not have, which is a second thing to fix before a pool day.
>
> **The figure therefore stays unmeasured.** It needs both cameras attached;
> substituting a one-camera number would not be the same quantity.
| `VISION_LOOP_HZ` | 50 — `motion_vision/` | soaked 90 s: **49.86 Hz**, 0.00 % late ticks | ≥ 25 Hz sustained |
| camera FOV | 63.8° air / **46.7° water** ±0.7 | air: 25 views, `calibrateCameraRO`, held-out validated, tape-checked. **Water: Snell from the air figure, n = 1.333 — computed, never measured in water** | ±1.5° |
| frame staleness | — | mailbox **16.9 ms** vs 396 ms on a plain queue | ≤ 50 ms |

## 4. Control — srot link

| quantity | shipped | measured | bar |
|---|---|---|---|
| GCS heartbeat | 2 Hz | vs `GCS_FAILSAFE_MS` 5000 → **10× margin** | ≥ 3× margin |
| `ATTITUDE` rate | 50 Hz | firmware floor `RATE_MIN_MS` 20 ms | ≥ 20 Hz |
| `HEARTBEAT` in rate | 10 Hz (was the board's 1 Hz default) | **Caution: computed, not measured**: MODE and ARMED reach the host only on HEARTBEAT, so at 1 Hz a failsafe SURFACE is invisible for up to a second — long enough for the next leg's `SROT_MOVE` to force AUTO and re-dive | fresh enough for `SrotFC.move` to refuse a leg in SURFACE |
| serial load | — | **18.8 %** of 11520 B/s measured; **+1.6 % computed** for HEARTBEAT 1 → 10 Hz (9 extra frames/s × 21 B = 189 B/s), so ≈ **20.4 %** until it is re-measured on the board | ≤ 60 % |
| `MANUAL_CONTROL` resend | ≥ 10 Hz | authority ramps to zero between `MANUAL_FRESH_MS` 1000 and `MANUAL_DECAY_MS` 1500 | ≥ 10 Hz |
| `DEPTH_P` | 0.5 (read from board) | board answers 0.5; a stale 3.0 fallback **failed open by 6×** on the arming guard | must be READ, never assumed |
| `FW_BEHAVIOUR_REV` | ≥ 10 required | board reports **14** | ≥ 10 |
| board clock jitter | — | `time_boot_ms` period **100.000 ms, sd 0.000, p2p 0.000** over 200 samples | — |
| host arrival jitter | — | **sd 4.741 ms, p2p 30.85 ms** for the same 200 samples | ≤ 1 % of any liveness bar |

### Arrival vs capture on the srot link — measured, and the round-37 plan was WRONG

The plan listed "srot telemetry still stamps on arrival" beside the vision
defects. It is **not** the same defect, and the board settles it: emission is
**exact** (100.000 ms, sd 0.000), so **every millisecond of the 30.85 ms
arrival spread is OURS** — USB, kernel scheduling, Python — not the link.

That splits cleanly by consumer, which is the part worth keeping:

* **Every current consumer is a LIVENESS test** — `link_alive` /
  `_LINK_STALE_S` 3.0 s, `_named_value(max_age_s)`, `get_batteries(max_age_s)`.
  For liveness, **arrival is the correct clock**: the question is "did anything
  reach me recently", not "when was this measured". Worse, a board-side stamp
  would be actively wrong here, because `time_boot_ms` **resets on reboot** —
  which is precisely what `check_for_reboot()` detects by watching it go
  backwards — so a liveness test built on it would break at the one moment it
  matters. **No change made. The claim is retracted.**
* **A future estimator fusing `ATTITUDE` is a different question.** 30.85 ms of
  jitter at 0.65 m/s cruise is ~2 cm of position uncertainty per sample, and it
  is *noise*, not a constant bias, so it does not calibrate out. The board
  already hands us a perfect capture instant for free and we discard it — so
  when item 4 lands, carry `time_boot_ms` (with a reboot-aware offset) rather
  than re-deriving this.

**A correction to round 26's record, which said `ATTITUDE` host inter-arrival
was `sd 0.07 ms`.** Measured here on the vehicle Pi: host **sd 4.741 ms**, 68×
larger, while the BOARD's own period is sd 0.000. A figure that small cannot be
host arrival on this path; it is the board's period. Flagged rather than
silently overwritten — it was taken on a different host, and the distinction it
missed (board clock vs host arrival) is exactly the one this section exists to
draw.

## 5. Known gaps — measured, and open

| gap | evidence |
|---|---|
| **slalom has no model** | 2,102 labelled images in `TASK_2_SALOM`; zero `salom`/`slalom` training runs; `task_slalom.py` expects `red_pipe` |
| **the return leg is untested** | 302 labelled back-side images (`RETURN/backside`, class `gate_backward`); every 2025 gate model scores **0.0 %**; production `gate_rescue_repair` declares `gate/rescue/repair` — no back-side class — and its `.pt` is not on the dev box. **The test set is ready; run it where the weights live** |
| **camera exposure is auto** | `exposure_dynamic_framerate=1` buys brightness with blur *and* a lower frame rate |
| **no blur/rotation augmentation** | none of the 25 archived training configs uses any |

---

## Method rules these bars encode

1. **Percentiles, never means** — a mean rate hides a stream that stopped.
2. **An instrument coarser than the thing it measures returns a plausible
   number and no error.** A sampled sweep reported 307/307 gaps over `coast_s`;
   at native rate it is 6/71.
3. **Read source, never import**, when checking a shipped constant — in a
   worktree an import resolves to another workspace's `install/` tree.
4. **A number implying an implausible mechanism is a bug until proven
   otherwise** — 3.6 % recall was an OBB parser bug; 2.6 % was a real
   forward-vs-downward camera mismatch. Both were worth chasing.
5. **Every guard must be verified to bite** by perturbing what it guards.
6. **Clear `__pycache__` after a perturb/restore verification.** Verifying a
   guard bites means editing a constant, running the test, and restoring the
   file. A same-length edit (`conf=0.10` → `conf=0.03`) restored inside the
   same mtime second leaves a `.pyc` that Python judges **valid** — after
   which the source reads `0.10` and the interpreter loads `0.03`. It cost
   four phantom failures here. Same family as the install-tree import: the
   file you are reading is not always the code that runs.

---

## 6. `range_gain_floor` — measured, and the answer is "leave it off"

Round 35. The knob ships at `1.0` (off) and `vision_tunables.py:56` states the
physics: *"loop gain rises ~1/range, so a kp stable far-field over-drives
close-in and the 20 kg hull oscillates off a small target."* Nobody had measured
what value it should take. Now measured, three ways, and **the answer is not the
one the physics argument predicts.**

### What was measured

Box-centre movement per frame, banded by bbox fill, over archived competition
footage and on the live Pi + Hailo pipeline.

| source | far → near growth |
|---|---|
| archive, **pooled across clips** | 16× (raw), 20× (non-clipped boxes only) |
| archive, **per clip** | **0.6× / 2.1× / 2.9× / 3.0×** |
| **live pipeline** (person, COCO YOLO11n, 7,939 dets) | **1.56×** |

### The 16× is RETRACTED — it was a composition artefact

Pooling across clips manufactured it. `torpedo_up_1` contributed **1,299**
far-field samples at jitter 0.00097 — the lowest of any clip — and **zero** near
samples. That single clip dragged the pooled far-field baseline down ~5× while
contributing nothing to the near bands, so the pooled ratio measured *which
clips landed in which bin*, not what happens as a target approaches.

The pooled table was clean, monotonic across six bands, and wrong. **Per-clip is
the only honest form here**, and per clip the growth is 0.6–3.0× — consistent
with the live rig's 1.56×, measured independently on different hardware, a
different model, and a different subject.

Two things that survived the retraction and are worth keeping: the effect is
**not** frame-edge clipping (excluding every box touching a border leaves it
intact), and box *size* stability degrades alongside centre stability.

### The bar

**`vision.range_gain_floor` stays at `1.0` (off).** A floor of `0.3` — the value
the parameter's own comment offers as "gentle" — would cut close-in authority by
3.3× to fight a 1.6× effect, i.e. it would *cause* the sluggishness it exists to
prevent. Nothing below **0.6** has any measured support, and even that is
marginal.

**If close-in instability appears in water, this is the wrong knob for it.**

### The right knob, which the data does point at

Jitter tracks **detection confidence**, not bbox fill:

| clip | conf p50 | growth |
|---|---|---|
| `octagon_1` | 0.932 | **0.6×** |
| `bin.mkv` | 0.906 | 2.1× |
| `bin_front_3` | **0.211** | **2.9×** |

A marginal detection produces a wandering box at any range. So the lever is
**`vision.ctrl_conf`** — the control-side confidence floor, already implemented
and also defaulting to off — which refuses to steer on boxes the detector is not
sure about. That is a different fix from the one the physics argument suggested,
and it is the one the measurement supports.

### Method note

**Pool only what is compositionally comparable.** Six bands, thousands of
samples, a monotonic trend and a plausible mechanism were all present, and the
result was still an artefact of which clip filled which bin. The tell was
running it per clip — which cost one extra script and reversed the conclusion.

### Strengthened, and checked for the bias it could have had

The retraction above made the per-clip number load-bearing, so it was re-run
across **11 clips at 2,600 frames each**, dropping any clip without ≥80 samples
in *both* bands rather than quoting a ratio built on 39:

    7 clips qualified    growth  min 0.5x   median 1.9x   max 4.1x

Median **1.9×**, against the live rig's 1.56× — and the pooled 16× stays dead.

**The selection this required is itself a hazard**, and it points the flattering
way: requiring both bands keeps only clips where the approach *succeeded*. If
detection degrades close-in, the worst cases lose their near-band boxes and get
dropped, and the survivors would confirm whatever was already argued.

Checked with two probes on the same frames — the detector's own confidence far
vs near, and the miss rate inside the approach segment:

| clip | conf far → near | Δ | miss % in approach |
|---|---|---|---|
| `octagon_2` | 0.944 → 0.965 | +0.021 | 0.0 % |
| `torp_down_1` | 0.946 → 0.965 | +0.019 | 0.0 % |
| `oct_front_1` | 0.923 → 0.935 | +0.012 | 0.0 % |
| `octagon_1` | 0.913 → 0.951 | +0.038 | 3.8 % |
| `octagon_Bottom` | 0.894 → 0.880 | −0.014 | 5.5 % |
| **`bin`** | **0.891 → 0.357** | **−0.534** | **12.1 %** |
| `bin_front_3` | 0.174 → 0.193 | +0.019 | 47.3 % |

**Five of seven show confidence rising or flat close-in with near-zero misses** —
those near-band boxes are genuinely good and nothing is being hidden.

`bin` is a real close-in collapse — and it is also the clip with the **highest**
jitter growth (4.1×). `bin_front_3` misses 47 % but at a confidence that is low
*everywhere* (0.17 far, 0.19 near): uniformly weak, not a range effect.

So the exception proves the rule rather than breaking it: **where confidence
holds, jitter does not grow; where confidence collapses, it does.** An
independent probe arriving at the same conclusion as the jitter data, which is
why `ctrl_conf` and not `range_gain_floor` is the lever.

**One further thing this exposes, unused today:** on `bin` the confidence fell
0.53 *before* the box began wandering. A confidence **trend** is an early
warning the control loop does not currently watch — it reads only an absolute
floor. Worth a look when there is water to validate against.

---

## 7. Confidence-adaptive measurement noise — measured, live and on real data

The lever §6 pointed at, built and verified. `kalman_adaptive_noise`, **ON by
default**.

NSA (GIAOTracker → StrongSORT) scales the Kalman measurement noise by the
detection score. **The published formula is nearly inert for us**, and our own
distributions say why:

| | conf p10 → p90 | R factor | dynamic range |
|---|---|---|---|
| MOT benchmark | 0.55 → 0.95 | 0.450 → 0.050 | **9.00×** |
| our underwater | 0.167 → 0.439 | 0.833 → 0.561 | **1.48×** |

Underwater scores are low because the water is hard, not because every box is
bad. `c` only means something *relative to what this detector produces*, so
`ConfidenceModel.normalise()` maps the detector's own p10..p90 onto [0,1]
first — **16.0× dynamic range** — and the percentiles are **observed at
runtime**, never baked. (Thresholds fitted to one water is exactly what
`underwater.recommend()` did before it was deleted for calling a third venue
wrong.)

### Archive: five competition clips

Deviation of the smoothed track from the raw box, **split by confidence** —
because a plain "smoother output" score is gameable, and infinite smoothing
wins it while lagging for ever.

| clip | fixed R | adaptive | lag on high-conf frames |
|---|---|---|---|
| `bin` | **0.96×** | 1.42× | 0.0397 → 0.0220 |
| `octagon_Bottom` | 1.48× | **3.27×** | 0.0248 → 0.0104 |
| `bin_front_3` | 1.84× | **3.36×** | 0.0312 → 0.0183 |
| `torp_down_1` | **0.64×** | 1.46× | 0.0116 → 0.0049 |
| `oct_front_1` | 1.74× | **3.38×** | 0.0119 → 0.0055 |

### Live vehicle: Pi + Hailo, person target, both arms 80 s

| | adaptive OFF | adaptive ON |
|---|---|---|
| deviation, high-conf (lag) | 0.00668 | **0.00190** |
| deviation, low-conf (rejection) | 0.00522 | **0.01020** |
| **selectivity** | **0.78×** | **5.37×** |

**6.9× better on the live stack**, and the direction of both halves is right:
it follows a good box 3.5× more closely *and* rejects a bad one 2× harder. Not
more smoothing — more **discrimination**.

### The bar

**Selectivity must exceed 1.0.** Below it the filter is *inverted* — following
doubtful boxes more closely than confident ones — which is what the shipped
fixed-R filter was doing on the live rig (0.78×) and on two of five archive
clips (0.96×, 0.64×). That inversion is the failure this fixes, and it was
invisible until the deviation was split by confidence.

### Caveats, stated

The two live arms are human-executed walks, so sample counts (1,367 vs 2,991)
and confidence quartiles (0.628/0.864 vs 0.770/0.890) differ. The effect —
0.78 → 5.37 — is far larger than that variation can account for, and it agrees
in direction and rough magnitude with the archive result measured on entirely
different data, hardware and targets. **In-water validation is still owed.**

---

## 8. The feature backend for the anchor rung — benched, not chosen

Round 36. The anchor rung (hold a target with **no bbox at all**) needs a local
feature. Three candidates, benched on **our own footage** with one protocol:
snap a reference at 40 % of the clip, match **frame-to-reference** at +1/3/5/8 s,
`USAC_MAGSAC` homography, count inliers. A homography needs ~15+ to be trusted.

### ORB is not viable — and this RETRACTS "the anchor dies in murky water"

| clip | ORB ref kp | ORB ok | **XFeat ok** |
|---|---|---|---|
| Mirpur torpedo (murky) | **71** | 0/4 | **4/4** (350→100) |
| Mirpur torpedo_1 | **7** | 0/4 | **4/4** (301→130) |
| Mirpur gate | 111 | 3/4 | **4/4** (753→682) |
| octagon (low texture) | 1205 | 1/4 | **3/4** |
| torpedo (clear control) | 1260 | 4/4 | 4/4 |

An earlier note in this file concluded the anchor **"dies in murky water"** and
proposed a keypoint-count gate on that basis. **That was an ORB limitation, not a
water limitation** — the same frames give XFeat 4096 keypoints and 100–350
inliers. The conclusion is withdrawn; the *gate* survives as a runtime health
check, but it is not a reason to distrust the rung.

### EdgePoint2's published advantage does not transfer to our domain

EdgePoint2 (2025) is documented as **2× faster than XFeat with competitive
IMC2022 results**. At 320×240, top_k 1024, on our clips:

| clip | XFeat | EP2-S64 | EP2-M64 |
|---|---|---|---|
| Mirpur torpedo | **4/4** (86–155) | 3/4 (7–33) | 2/4 |
| Mirpur torpedo_1 | **4/4** (65–190) | 1/4 | 2/4 |
| Mirpur gate | **4/4** (222–260) | 4/4 (90–142) | 4/4 |
| octagon | **2/4** | 1/4 | 1/4 |
| torpedo (clear) | **4/4** (445) | 4/4 (246) | 4/4 |

XFeat carries **2–5× more inliers** and wins or ties every case. IMC2022 is clear
natural imagery; **turbid underwater is a different domain and the ranking does
not survive the move.** Recorded because "2× faster and competitive" is exactly
the kind of claim that gets adopted without a domain check.

### It fits the vehicle — measured on the Pi

ONNX-exported (2.7 MB), `onnxruntime` CPU, with the vision stack running:

| resolution | 1 thread | 3 threads |
|---|---|---|
| 640×480 | 145.6 ms (6.9 Hz) | 88.0 ms (11.4 Hz) |
| **320×240** | **33.1 ms (30.2 Hz)** | 18.2 ms (55.1 Hz) |

And 320×240 **keeps the lock**: every murky clip still 4/4 (56–260 inliers), only
the already-marginal octagon drops 3/4 → 2/4. So the slow rung runs at 30 Hz on
**one core** while the fast rung (LK, 8.0 ms) runs at 125 Hz on another, with the
Pi still 72.8 % idle.

**The bar:** the anchor backend is **XFeat at 320×240**. Any replacement must be
benched on the **Mirpur** clips, not on a public leaderboard — that is where ORB
scored 7 keypoints and EdgePoint2 lost.


---

## 9. Plane tilt from the anchor homography — correct, and only COARSE on real water

`anchor/geometry.plane_geometry()` recovers the matched plane's orientation —
the torpedo shot's actual precondition, which a centred bbox cannot express.

### Synthetic ground truth: exact

| condition | result |
|---|---|
| every tilt 0–65°, noise-free | recovered to **< 0.5°** |
| + 1.55 px matcher noise, ≥ 27 px baseline | p50 **2.2°**, p90 **5.5°** |
| + hull rotation 2° between frames | p90 **6.7°** (5° of rotation → 18°) |
| pure camera rotation (no translation) | **refused** at 1/3/8° — verified |

### Real archive footage (`torpedo_shark_up_1`): coarse only

| | |
|---|---|
| per-frame tilt | p90 frame-to-frame swing **39°** (XFeat) / **47°** (ORB) |
| 31-frame rolling median | p90 swing **1.3°** — *looks* excellent |
| **two independent snaps of the same board** | **disagree 4.7° median, 17.5° p90** |

**The third row is the bar.** Smoothing buys stability and not accuracy: the
per-reference error is a *bias*, not zero-mean noise, so a rolling median
produces a confident, smooth, wrong angle. Reading only the second row would
have shipped exactly that. **The two-snap control is what caught it, and any
future attempt to rehabilitate this number must reproduce that control.**

**Verdict: usable as a coarse "is the board grossly off-square" indicator;
NOT a firing precondition. Not wired to control.**

### Eight causes tested and eliminated — do not re-derive

| hypothesis | measurement | verdict |
|---|---|---|
| insufficient baseline | real median 19–60 px vs a 12 px bar | not it (bar added anyway, justified separately) |
| scene is not planar | inlier reprojection RMS **1.55 px** | the homography fits |
| wrong camera matrix | p90 35–78° across a **6× focal sweep**, no minimum | not it |
| matcher noise | synthetic at 1.55 px predicts 2–5° | does not reach 39° |
| RANSAC re-choosing the plane | inlier overlap 0.48; |Δtilt| 14.0 (low) vs 11.5 (high) | ~2.5°, minor |
| hull rotation | 6.7° at 2°, 18° at 5° | insufficient |
| matcher quality | XFeat 38.9 vs ORB 46.9 p90 | barely different |
| ROI plane isolation | **worse** — 58–73° p90 | fewer keypoints, worse conditioning |

### The baseline bar, separately justified

Tilt is unobservable without translation (`H = K R K⁻¹` carries no plane term).
Measured at 0.5 px noise: p90 error 42.1° at 0.84 px displacement, 13.6° at
6.71, **5.6° at 11.75**, 1.9° at 26.9. `MIN_BASELINE_PX = 12.0`; `baseline_px`
is reported so a firing gate can demand 17 (p90 3°). This is a **precision**
bar — the dangerous degenerate case, pure rotation, is refused by the
decomposition itself.


---

## 10. Optical-flow velocity — measured on the bench, global-shutter camera

The velocity OBSERVATION the estimator was blocked on. `flow_velocity()`:
`v = h * (flow_px/dt - f*omega) / f`, where the asymmetry is the whole design —
translation scales with `1/h`, rotation does not, so rotation is subtracted
**before** scaling.

### Static, camera 0.77 m above a floor — truth is exactly zero

| | |
|---|---|
| intervals | **727** |
| peak raw flow | **0.069 px** |
| velocities reported | **0** |

Zero false positives from the magnitude floor alone. This is the bar: an
unmeasurable interval must not be reported as 0 m/s, because zero is a
*measurement* and a filter fed a confident zero will believe it.

### Moving, 50 cm one-way slide at 0.50 m, global shutter @ 210 fps

| dispersion gate | intervals | net cm | path cm |
|---|---|---|---|
| 0.5 (as first shipped) | 104 | −12.3 | 15.9 |
| 1.0 | 212 | −17.4 | 27.5 |
| 2.0 | 304 | −25.2 | 35.6 |
| 3.0 | 346 | −28.1 | 38.7 |
| **off** | 396 | **−30.9** | **41.6** |

**Cross-axis leakage 2.3–3.5 %** across runs: a straight slide put ~97 % of the
displacement on one axis, which nothing in the pipeline enforces — it falls out
of the projection being right, and is the check that would catch a scrambled
axis mapping before water.

**Scale: 41.6 cm path measured against 50 cm true = 83 %.** Not yet closed. The
leading candidates, in order: the 0.5 m was taped to the housing rather than
the sensor (a 5 cm error is 10 %), and slow ramp-in/ramp-out below the
14.7 mm/s floor is displacement the integral never sees. **Do not treat the
velocity as calibrated until this is closed** — the error is a clean multiplier
and will be invisible downstream.

### A gate justified on contaminated evidence

`MAX_DISPERSION_RATIO` was set to 0.5 to exclude 21 large-flow intervals from a
"static" run. The operator had knocked the camera during it — those were REAL
MOTION, and they sit inside the distribution real motion has (ratio median
0.40–0.89, p90 1.02–3.76, because a downward camera is never exactly
fronto-parallel and tilt makes range vary across the image). At 0.5 the gate
discarded **60 % of a real 50 cm slide**. Now 5.0, and explicitly a sanity
bound rather than the noise discriminator — the static run shows the magnitude
floor already does that job.

**Baseline is not frame rate.** At 210 fps a 0.2 m/s slide moves the image ~1 px
per frame; at 30 fps the same motion moves ~7 px. SNR is set by displacement,
so the reference frame is held until ≥28 ms has passed. Frame rate buys
latency, not accuracy, here.


---

## 11. The inertial data the board actually gives — measured, not assumed

The estimator's architecture turns on one question, so it was checked on the
live board rather than inferred from the firmware docs.

### Rates: 5× available for free, no firmware change

`SET_MESSAGE_INTERVAL` works on this firmware:

| message | before | after |
|---|---|---|
| `SCALED_IMU2` | 10.0 Hz | **51.6 Hz** |
| `ATTITUDE` | 10.0 Hz | **51.6 Hz** |
| `SCALED_PRESSURE2` | 5.0 Hz | **51.6 Hz** |

**Warning: A 100 Hz request ACKed `ACCEPTED` and delivered 50** — the firmware's
`RATE_MIN_MS = 20` floor. The ACK is a claim; the arrival rate is the fact.
Same shape as `REQUEST_MESSAGE` accepting all 190 ids and emitting 7.

### What the inertial sensor is good for, and what it is not

Static, flat, 250 samples at 10 Hz:

| | |
|---|---|
| accel quantisation | **1 mg** (int16 mg on the wire) |
| accel bias (`xacc`) | **−17 mg = 0.167 m/s²** |
| gyro noise | sd **8–15 mrad/s** = 0.46–0.87 °/s |
| ATTITUDE roll/pitch stability | **0.10–0.16°** over 25 s |
| ATTITUDE yaw drift | 0.458° over 25 s |

**Integrating that accelerometer is hopeless, and the number says so:**

| integrated | phantom velocity | phantom position |
|---|---|---|
| 1 s | 0.17 m/s | 0.08 m |
| 5 s | 0.83 m/s | 2.08 m |
| 10 s | 1.67 m/s | **8.34 m** |
| 30 s | 5.00 m/s | **75.05 m** |

A 20 kg hull cruising at 0.65 m/s is buried by its own accelerometer inside
five seconds. **Velocity must be OBSERVED, never propagated** — which is what
RD-VIO (Applied Ocean Research 2023) and DeepVL (ICRA 2025) both conclude for
underwater vehicles, and what the RIEKF's flow aiding is built on (`nav_estimator.py`, retired 2026-09-15).

**The gyro sets the floor on flow de-rotation.** At h = 0.5 m, f = 514 px,
dt = 33 ms, the measured gyro noise costs:

| axis | sd | de-rotation error | velocity error |
|---|---|---|---|
| xgyro | 0.46 °/s | 0.14 px | **4.0 mm/s** |
| ygyro | 0.49 °/s | 0.15 px | 4.2 mm/s |
| zgyro | 0.87 °/s | 0.26 px | 7.6 mm/s |

Our measured static velocity noise floor is ~15 mm/s (the 0.5 px flow floor),
so the gyro is the same order: **de-rotation cannot be better than its gyro**,
and buying a quieter flow measurement past this point buys nothing.

### Why scale survives a constant-velocity cruise

Monocular scale is unobservable without accelerometer excitation, and a transit
at constant velocity has none. Adding a **range** measurement removes scale
from the observability nullspace (Delaune & Bayard, *Range-Visual-Inertial
Odometry: Scale Observability Without Excitation*, RA-L 2021 — the approach
flown on NASA's Ingenuity). Our range is the altitude above the floor. That is
the theoretical reason a cruising velocity estimate is possible here at all,
and it is why the altitude input is not optional.

### Dead-reckoning budget — seconds of blind flight

From a converged filter (velocity fixed to ~0.02 m/s), time until position
sigma passes each bound:

| `q_vel` | 10 cm | 25 cm | 50 cm | 100 cm |
|---|---|---|---|---|
| **0.35** (default) | 0.5 s | 0.9 s | 1.5 s | 2.3 s |
| 0.15 | 0.9 s | 1.6 s | 2.5 s | 4.1 s |
| 0.05 | 1.8 s | 3.3 s | 5.3 s | 8.4 s |

**`q_vel` must be fitted in water from NIS** — a bench cannot produce the
accelerations that decide it, and lowering it without that measurement buys
coast time by asserting the hull is calmer than it is.

---

## 12. De-rotation, calibrated on the rigid camera+IMU rig

The srot board carries the downward global-shutter camera on a rigid mount, so
for the first time the gyro and the camera share a body. Four phases, each run
separately with the operator prompted between them.

**Height is LENS to floor, 0.70 m ("70ish").** Velocity scales linearly with
it, so the ±5 cm uncertainty is a **±7 % floor** under every scale number here.

### The mapping — one axis at a time, or it is not identifiable

| | value |
|---|---|
| excitation | gx 0.637, gy 0.534 rad/s (separate runs) |
| `cond(MᵀM)` | **27.7**, well-conditioned |
| image dx | `gx −1.150` (cross +0.058, −0.085), R² 0.982 (see caveat) |
| image dy | `gy −1.095` (cross −0.064, +0.020), R² 0.990 (see caveat) |
| false velocity, pure rotation | **575.7 → 57.1 mm/s (−90 %)** |

**Read `cond`, not R², as the evidence the fit is identifiable.** The held-out
split is even/odd intervals, so train and test are adjacent 30 ms frames —
near-duplicates during a 1 Hz swing. R² 0.99 therefore partly measures
interpolation, not generalisation across motion. **`cond(MᵀM)` = 27.7 is the
load-bearing number**; the R² values are supporting, not decisive.

**Three earlier attempts failed and all failed the same way.** Swinging by hand
rotates about two axes at once; correlated regressors leave the *split* between
`gx` and `gy` undetermined even though the fit looks fine, so the two gains
disagreed by 2x and swapped which one was well-explained between runs (dx 0.641
/ dy 0.936, then dx 0.785 / dy 0.497). **Excite one axis, then the other, then
fit the pooled data.** Least squares never refuses: with no excitation it
returns plausible +-1 coefficients and no error.

**The gains are −1.12, not −1.00, and the cause is OPEN.** Rotation about
the lens gives exactly `f·ω·dt`, so a 12 % excess needs an owner. Recorded here
because it is a real 12 % and the wrong explanation is easy to reach for:

- **A pivot lever arm was my first answer and its sign was WRONG.** With the
  hand *above* a downward-looking lens, the lens swings opposite to the tilt, so
  translation OPPOSES rotational flow: `f·(1 − r/h)`, a gain **below** 1.0. Only
  a pivot *below* the lens gives a gain above 1, which is possible depending on
  the grip but was not measured. **The r ≈ 8 cm first written here was reverse-
  fitted to cancel the residual, not derived. Retracted.**
- **The gain is a direct measurement of `f`** (no height term), giving
  `f_eff` = 591 px from dx and 563 from dy — **57.6° HFOV, not 63.8°**. Two axes
  agreeing is not noise. But round 25's calibration is the stronger evidence:
  25 views, `calibrateCameraRO`, k-fold held-out, and an external tape check
  that confirmed a *stated prediction* (23.2 predicted vs 23.0 measured).
- **A `dt` bias would do it too** — flow is `f·ω·dt`, so timestamps 12 % short
  inflate the gain identically. Not separable from the above without more data.

**Height cannot reconcile it**: the rotation gain has no height term, so `f` is
over-determined at 514 (calibration) vs 577 (gain), and a height error cannot
move either. Phase 3 then ties them together — `v ∝ h/f` — and is consistent
with **(f 514, h 0.70)** or **(f 577, h 0.78)**, so a careful lens-to-floor
measurement is the cheapest discriminator available.

Independent evidence the gain is too large: the 0.638 rad/s run's rotation
fraction reached **p90 156 %** — fitted rotational flow exceeding total observed
flow, which is what an overshooting correction looks like.

**For the vehicle**: the axis mapping and the method carry over; **this gain
does not**, whatever its cause. Re-derive it on the hull.

### The working envelope — de-rotation has a rotation-rate ceiling

| gyro rms | raw | de-rotated | verdict |
|---|---|---|---|
| 0.090 rad/s (pure translation) | 51.7 cm | 52.8 cm | benign, +2 % |
| **0.638 rad/s** | 69.3 cm (139 %) | **42.7 cm (85.5 %)** | **halves the error** |
| 1.128 rad/s | 30.6 cm (61 %) | 20.7 cm (41 %) | **makes it worse** |

Truth 50 cm in all three. The correction is `f·ω·Δt`, so **a camera↔gyro
time-sync error leaves uncorrected flow proportional to ω**: 5 ms costs 1.6 px
at 0.64 rad/s and 2.9 px at 1.13. **The residual is time-sync-limited, not
mapping-limited** — which is where to look for the next improvement.

### `ROT_FRACTION_MAX = 0.80` is miscalibrated

`flow_velocity.py` refused **533/670** intervals of the 0.638 rad/s run
(rotation fraction median 99 %) — accepting 16 % — while de-rotation on that
same data returned **85.5 % of truth against raw's 139 %**. The threshold was
set before a validated axis mapping existed. **Do not raise it blind**: the
1.128 rad/s row shows a genuine ceiling. A residual-based criterion is the
better shape than a fraction-based one.

Do not read the "gated net 5.1 cm" figure as evidence: it integrates 16 % of
the travel and is not comparable to 50 cm.

### Numbers that replaced earlier ones

| quantity | was | is |
|---|---|---|
| **flow noise floor** | ~15 mm/s | **0.57 mm/s** median, p90 1.25, max 2.38 |
| **flow scale** | 41.6 cm vs 50 (83 %) | **51.7 cm vs 50 (103.4 %)** |

The old floor was **a rig being handled** — two independent untouched runs gave
0.46 and 0.57 mm/s at h = 0.70. The old scale gap was **a height error**, 50 cm
assumed against a ~70 cm lens height. 103.4 % is **consistent with no systematic
bias within the ±7 % height uncertainty** — it does not establish that there is
none, and the focal-length question above is exactly such a candidate.

**Phases 1 and 2 were recorded before height became a parameter and ran at
`HEIGHT_M = 0.50`.** Every velocity from them is restated here at 0.70 (×1.4).
The mapping coefficients are unaffected — that fit has no height term — and so
is the −90 % ratio.
Static flow is 0.01–0.02 px, so `MIN_NET_FLOW_PX = 0.5` correctly refuses every
static interval — verified against real numbers rather than assumed.

### Instrument traps, each of which returned a plausible number

- **A covered lens is not an error.** `goodFeaturesToTrack` still finds corners
  in sensor noise and LK still returns motion: a capped camera produced "11 px
  of flow" at 33 % survival, which was very nearly diagnosed as an optical-flow
  search-window problem. **Retracted** — with the cap off, 16 px of flow tracks
  at 93 %. Every phase now prints brightness / texture / corner count and
  refuses to run below a floor.
- **A motionless bench reports gyro rates of EXACTLY 0.0** — the firmware
  quantises sub-threshold rates away. This looked like a frozen `SCALED_IMU2`
  and was briefly recorded as a third permanent-zero field alongside
  `VFR_HUD.throttle`. **Retracted**: it reads 0.04–0.09 rad/s the moment
  anything moves. A preflight guard requiring *variance* would have refused
  phase 1, whose whole point is that nothing moves.
- **Gyro bias cannot be measured from a static interval on this board** — any
  real bias sits below the quantisation that reports zero.
- **An unattended protocol measures an untouched rig.** One full four-phase run
  was spent on a rig nobody was told to move. Prompt the operator, one phase
  per invocation, and print live feedback so they can correct mid-run.
- `SCALED_IMU2` is `ATTITUDE`'s rates × 1000 — same data, so use `ATTITUDE`.


## 13. The bottom camera AS A DVL — verified live against a tape, 2026-09-07

**Three axes, 30 cm each, real physical slides on the bench rig at
h = 0.72 m lens-to-floor, in air, `f = 513.94` px.**

| axis | measured | error | of truth | angle | implied h | pts | resid |
|---|---|---|---|---|---|---|---|
| lateral | **30.13 cm** | **+0.13** | 100.4 % | +88.4° | 0.72 m | 39 | 0.57 px |
| forward | **31.09 cm** | **+1.09** | 103.6 % | +12.9° | 0.69 m | 22 | 0.58 px |
| back | **31.04 cm** | **+1.04** | 103.5 % | −178.5° | 0.70 m | 24 | 0.62 px |

**Max error 1.09 cm on 30 cm — 3.6 %.** Nortek quote **0.5–1 %** for DVL
bottom-track; Ferrera et al. (Sensors 2019) report **0.89–1.88 %** ATE RMSE
for monocular VO in real turbid water. We are the same order as published
monocular VO and short of a real DVL, **in air, on a hand slide whose own
precision is roughly ±1 cm** — the operator's tape and hand are inside our
error bar, so this is an upper bound on the sensor's error, not a measurement
of it.

**The implied heights are the strongest single result.** Height is recovered
from `h · truth / measured`, and the three runs give **0.72 / 0.69 / 0.70 m**
against the 0.72 m measured with a tape. The scale chain closes independently.

**Cross-axis leakage is small and the angles are clean**: +88.4° for a lateral
slide, −178.5° for a back slide. The forward run's +12.9° is the operator's
line, not the sensor's — the same rig scored −171.8° on a deliberately
diagonal slide and reported its magnitude correctly.

**Synthetic control, same console, same optics, exact truth:** 29.98 / 29.99 /
30.02 cm, max error **0.02 cm**. The gap between 0.02 cm synthetic and 1.09 cm
physical is the hand, the tape and the height — not the algorithm.

### THREE INSTRUMENT DEFECTS, ALL REPORTING A CORRECT SENSOR AS SHORT

Recorded because the pattern is the lesson, not any one bug. In every case the
console's own live trace showed the slide tracked correctly while the CAPTURE
threw the measurement away:

1. **The end-of-move check lived inside `if v.ok:`** and could never fire — a
   move ends with the rig stopping, a stopped rig produces refusals, so the
   stillness that defines the end was exactly the condition under which the
   check was skipped. Traced 29.89 cm, logged nothing.
2. **The capture started at first-motion**, discarding the slow acceleration
   and deceleration — a systematic under-count. Traced 30.3 and 30.5 cm,
   scored 19.6 / 26.3 / 21.6.
3. **Stillness was judged on instantaneous velocity**, and a REFUSED interval
   read as zero speed — so a burst of refusals mid-slide looked like stopping.
   Traced 24.9 and 30.0 cm, scored 12.1 and 8.5.

All three are the same mistake in different clothes: **treating "I could not
measure" as "it did not move."** The fix that ended it was not a better
heuristic — it was a button. The operator knows when they stopped; no window
short enough to be responsive can distinguish a slow hand from a still rig.

### What ships behind these numbers

- **adaptive keyframe baseline** — emit a velocity per ~8 px of accumulated
  displacement, not per frame. At the camera's native 210 Hz a fixed floor
  refuses everything below **0.147 m/s**; adaptive holds **99.9–100.5 %**
  across a 40× speed range (2 → 80 cm/s).
- **planar rigid fit** (`estimateAffinePartial2D`, RANSAC) instead of a median.
  Under 1.5° of rotation a median reports **4.79 px of translation that never
  happened**; the fit, 0.055 px.
- **forward-backward rejection at 2 px**, run only when an interval is ripe.
  Independently the same threshold Ferrera et al. use.
- **LK window 31** (measured 128→164 surviving points across 15→41).
- **de-rotation from the MEAN gyro rate** over the baseline, not a midpoint.
- **`f_water = 741`** in water vs `f_air = 513.94` — measured, ratio 1.44.

---

### WHAT IS AND IS NOT VERIFIED ABOUT THE RECTIFIED PATH

Every velocity number above -- the 30 cm result, the 0.000 % synthetic
recovery -- was taken with **`medium='air'`** or through simulated physics.
`port=RECTIFIED` has been verified to **come up and be selected** on the
vehicle (§17), and the rectifier's maths is verified against a true pinhole
and against the n=1 identity. **The rectified water path has produced NO
MEASURED VELOCITY AT ALL**, because the room went dark before a slide could
be run through it.

So the refactor is verified as **arithmetic**, not as a **sensor**. The
regression check that closes this needs no water and no rig movement beyond
one hand slide: `medium:=air` through the launch, confirming ~30 cm still
comes out of the code path that now contains the rectifier. It is item 23 in
`BUGS.md`, and it is blocked only on light.

## 14. Board-clock stamping — measured on the vehicle, 2026-09-07

The timing round wired four corrections and unit-tested all of them. This is
the first one **measured end to end on the real link**, and it is the one that
needed no rig movement: the hull sat still, the board streamed, and both
stamps came off **one capture** so the two arms cannot differ by link load.

`ATTITUDE` at 50 Hz on `/dev/ttyUSB0`, 4400 frames over 88 s, through the
**shipped** cadence — `ClockMap(window_s=20, min_pairs=40)`, add every sample,
refit every 2.0 s — mirroring `auv_manager_node._imu_rates_tick` rather than a
parallel implementation of it.

**Every sample is held out**: it is scored against the fit in force when it
arrived, *before* being added to the map. Scoring a fit on its own training
data is how the round-25 `calibrateCameraRO` comparison came out invalid.

| stamp error vs the board's own clock, de-meaned | sd | p99 | worst |
|---|---|---|---|
| **arrival** (`time.monotonic()` at drain) | **6.402 ms** | 26.10 | **34.48 ms** |
| **mapped** (`ClockMap.to_host(board_ms)`) | **0.528 ms** | 0.87 | **1.22 ms** |

**12.1× on sd, 28× on the worst single stamp.** Against Qin & Shen's 6 ms
tolerance the arrival stamp was **OUTSIDE it before counting any offset at
all**; the mapped stamp is 11× inside it. The board's own interval is
**exactly 20.000 ms, sd 0.000** across all 4400 frames — its 500 Hz FreeRTOS
loop has no jitter to give, so every millisecond of the 6.4 was transport.

### The number this REPLACES, and why the first one was wrong

A first run held the fit out for 65 s and reported **sd 0.334 ms** — better,
and misleading. `to_host()` is **affine**, so once fitted it adds no
randomness whatsoever: every mapped stamp error is `skew_err · elapsed +
offset_err`, a straight ramp. At the fitted +18 ppm over 65 s that ramp is
1.17 ms p2p, which is *exactly* the 1.158 measured. **That run measured how
stale the fit was, not how much jitter was removed.** The live path never runs
65 s on one fit. The 0.528 ms above is the operational figure, and it is
larger than the flattering one — which is the direction that makes it real.

Two harness bugs came first and both returned plausible numbers rather than
errors: `add()` takes **board SECONDS** and was fed milliseconds, and `fit()`
was never called, so `to_host()` was the identity. The output was a clean
1000× — the same units-and-no-error signature as the `.tlog` little-endian
round trip that made every time wrong by decades.

### Recorded, not a defect

The fitted skew wanders **−88.5 … +107.5 ppm (sd 31.0)** window to window —
the lower-envelope slope absorbs some noise. It costs nothing at this refit
rate (31 ppm × 2 s = **0.062 ms**) and the fit residual is **0.192 ms**, but
the skew term is not stably estimated and should not be quoted as a crystal
measurement.

### What this does NOT cover

The three other corrections — interval midpoint, half-exposure, and the `td`
estimate — are wired and unit-tested and **still unmeasured on hardware**.
`td` in particular has no in-water value: every number for it is
injected-offset recovery, which is why it is now bounded (`time_offset_max_s`
0.15) rather than trusted. The half-exposure term had its **sign** wrong
(issue #34, fixed 2026-10-02): it subtracted, as if every buffer stamp marked
the end of exposure, while `uvcvideo` stamps the START — read as
`V4L2_BUF_FLAG_TSTAMP_SRC_SOE` off a live uvcvideo stream on the dev box. It
was latent only because `exposure_us` defaults to 0 and no launch sets it.
**Caution:** And with `retrodict` off (the default) a flow stamp was **ignored** — a
sample up to 375 ms old was compared with the present (issue #31). On a
constructed truth (0.3 m/s current, 0.5 rad/s yaw, flow 300 ms stale at the
real 1 mm/s σ) that left **4.50 cm/s** of velocity error, exactly |v||ω|·age.
Widening the variance alone left **4.50 cm/s** — flow is the only horizontal
velocity observer, so a bias at any variance wins. Carrying the sample to now
(`RIEKF.body_velocity_now`: rotate by −ω·age, add the specific force) leaves
**0.00 cm/s**.
Measuring the real `td` needs the rig **gently
oscillated about the optical axis** — a *changing* rate, since Li & Mourikis
show constant velocity is degenerate — and is a few seconds of hand movement.

---

## 15. The return leg — RETRACTING "0.0 %", in both directions, 2026-09-07

The carried ledger has said for three rounds: *"every 2025 gate model scores
**0.0 %** on the **302 labelled** back-side images; production
`gate_rescue_repair` declares gate/rescue/repair — no back-side class. One
command decides whether a phase-1 scoring task is silently dead."*

It was finally run. **Three separate claims in that sentence are wrong**, and
the correction goes in *both* directions — the situation is better than
recorded for the production model and much worse for the fix.

### The suspicion that prompted the re-test, and it was half right

The labels carry ONE class, `gate_backward`, which no production gate model
declares. **A score computed by class-name match is 0.0 % by construction** —
it measures the vocabulary, not the optics, and would read 0.0 % even if the
model boxed the gate perfectly. Same shape as the sim scorer grading a board
whose opening list it had wrong: the number was real and about the wrong
thing.

So the test was re-run **class-agnostically** — does the detector fire *any*
box, and does it overlap the label — at three confidences on the 72 labelled
frames.

| model | classes | conf | fired any box | IoU ≥ 0.5 | median IoU |
|---|---|---|---|---|---|
| **`gate_rescue_repair`** (PRODUCTION) | gate/rescue/repair | 0.10 | 52.8 % | **41.7 %** | 0.008 |
| | | 0.25 | 29.2 % | **26.4 %** | 0.000 |
| | | 0.40 | 18.1 % | 13.9 % | 0.000 |
| `robosub_gate` (2025, SAUVC family) | shark/shaw_fish | 0.10 | **0.0 %** | 0.0 % | 0.000 |
| `backside` specialist | gate_backward | 0.25 | 88.9 % | 88.9 % | 0.945 |

### Correction 1 — the production model is NOT blind. It is unreliable.

**41.7 % at conf 0.10**, held out (it was never trained on back-side frames),
firing its ordinary `gate` class on a gate seen from behind. That is genuine
generalisation and the ledger's 0.0 % erased it.

**But at the SHIPPED operating point it is ~26 %.** The Hailo path runs
`conf 0.15` and INT8 scores ~0.08 lower than fp32 (round 24 — RETRACTED,
measured on the swapped-colour HEF path, see B-61), so the
fp32-equivalent bar is ≈0.23 — the 0.25 row. **A scoring task that works one
run in four is not a working scoring task.**

The `median IoU 0.008` beside `41.7 % at IoU ≥ 0.5` is not a contradiction —
it is **bimodal**. When it fires it locks well; more than half the time it
fires nothing. The median lands in the empty half. **Quoting the median alone
would have said "blind"; quoting the hit-rate alone would have said "fine".**

**Only the older SAUVC-family models score a true 0.0 %** — `robosub_gate`
fires *no box at all* at conf 0.10. So "every 2025 gate model" was wrong; the
right sentence names which family.

### Correction 2 — the specialist's 88.9 % is MEMORISATION. Do not deploy on it.

A trained back-side model exists in the archive (`yolov11_n_backside_100`,
5.2 MB, Aug 2025) and scores 98.6 % at conf 0.10, median IoU **0.948**.

**Its `data.yaml` says `val: train`.** It was validated on its own training
data, and the 72 labelled frames scored above **are that training set**. The
number is memorisation and carries **no** information about generalisation.
This is §6's saturated-validation trap exactly — mAP50 0.995 across all 25
archived runs, ranking nothing.

What it *does* prove: the class is learnable and the labels are consistent.
What it does **not** prove: that it would see a back-side gate at the pool.

### Correction 3 — it is 302 images and **72 labels**, not 302 labelled

The other 230 are unlabelled, which is also why this is the scarcest asset in
the archive for the one task nobody has measured.

### What actually follows

1. **The return leg is not dead — it is a coin flip**, and that is worse than
   dead in one respect: dead fails loudly, 26 % fails on the day.
2. **Deploying the specialist on its 88.9 % would be deploying a number that
   does not exist.** It needs a held-out *session* split — never a random
   split, since these frames are consecutive video and neighbouring frames are
   near-duplicates.
3. **Cheapest real fix**: label more of the 230, retrain with a held-out
   session, and evaluate the merged 4-class model against the production 3-class
   one on frames neither has seen.
4. **For the pool**: point the forward camera at the gate from the far side and
   record. Whatever we do about the model, we currently have 72 labelled
   back-side frames from one session and that is not enough to decide anything.

**Method note.** The class-agnostic re-test was worth running even though the
naming-artifact hypothesis turned out only half right: it converted "0.0 % by
class name" — which says nothing — into two different, actionable facts about
two different model families. **A metric that cannot distinguish "wrong
vocabulary" from "sees nothing" should never have been the one carried in the
ledger for three rounds.**

---

## 16. Gyro-aided LK: MEASURED AND REJECTED. Rotation ripeness instead. 2026-09-07

ROUND 38 item 4 proposed feeding the gyro prediction to LK as an initial
guess (pixel-aware gyro-aided KLT, IEEE TIM 2022), aimed at the measured
ceiling in §12: at 1.128 rad/s de-rotation made a 50 cm slide **worse**
(41 % of truth) where at 0.638 rad/s it recovered 85.5 %.

It was built, benched on **real bottom-camera floor texture** warped by exact
known motion, and **rejected on the numbers**.

### It does nothing at our operating point

Real frame, 30 ms baseline, forward-backward at 2 px, plain vs seeded:

| gyro | rotation | plain surv | err | seeded surv | err |
|---|---|---|---|---|---|
| 0.638 rad/s | 1.1° | 180/192 | 0.017 px | 180/192 | 0.017 px |
| 1.128 | 1.9° | 176/192 | 0.021 | 176/192 | 0.021 |
| 3.000 | 5.2° | 165/192 | 0.052 | 165/192 | 0.052 |

**Identical to three decimals** — because the displacement is already inside
LK's basin. With `winSize 31` and `maxLevel 3` the basin is ~120 px; 5.2° of
rotation moves a corner 33 px.

The harness was proven capable of showing a difference before this was
believed (round 28's lesson): the guess differs from the start point by
**96.8 px mean / 177.6 px max**, and at 40° of rotation with the FB gate off
it does move survival — 30 → 63 of 192 at maxLevel 3.

### And where it looked like it helped, the points are WRONG

Those recovered points **do not survive forward-backward validation**. With
the 2 px FB gate applied, at 48.5° the seed takes survivors from **0 → 5 of
192** — not enough to fit, and the "recovery" is bad matches. A seed that wins
back points the quality gate then throws away has bought nothing.

**So §12's 1.128 rad/s failure was NEVER an LK tracking failure.** LK tracks
fine there (176/192, 0.021 px). The failure is in the de-rotation itself,
which points at timing and mapping — the camera↔IMU work, not the tracker.
That reattribution is the most useful thing this experiment produced.

`predict_points` was deleted rather than left default-off. A helper nothing
calls is not a fix.

### What the data DID point at: rotation as a ripeness criterion

Ripeness asked about displacement, track count and TIME. Never rotation. The
baseline stretches when the hull moves **slowly** — station-keeping, the most
common state — so a hull holding position while yawing accumulates the whole
rotation inside one interval: **48.5° at 1.128 rad/s over the 0.75 s cap**,
which leaves **0 of 192 points**.

Survival and translation error vs accumulated rotation, real frames:

| rotation | survival | err | residual |
|---|---|---|---|
| 3° | 82.5 % | 0.014 px | 0.166 px |
| 6° | 74.7 % | 0.040 | 0.358 |
| 8° | 60.5 % | 0.091 | 0.537 |
| 10° | 51.1 % | 0.076 | 0.839 |
| 12° | 37.4 % | 0.191 | 0.797 |
| 20° | 12.4 % | 1.344 | — |

Graceful to ~10°, then a knee. **`max_rotation_deg = 6.0`** sits inside the
graceful region with margin.

### The reassuring argument that turned out to be FALSE

The obvious objection is that rotation inflates the median, so
displacement-ripeness fires anyway — round 38 measured a median inventing
4.79 px under 1.5°. **Measured here, it does not.** With this node's grid
bucketing the corners are spread symmetrically about the principal point, and
the component-wise median of a pure rotation is then ~0: **2.28 px at 6°**
against an 8 px floor. Grid bucketing, added to improve the fit, **removed an
accidental protection nobody knew was load-bearing.**

What remains without the cap is REACTIVE: tracks die, `n_used` falls below
`_MIN_TRACKS`, ripeness fires having already spent the interval.

### What the cap actually buys, stated honestly

Simulated station-keep-while-yawing, 3 s runs through a real floor frame:

| speed | yaw | old: recovered / emitted | new: recovered / emitted |
|---|---|---|---|
| 3 cm/s | 0.000 | 87.9 % / 7 | 87.9 % / 7 |
| 3 | 0.638 | 98.7 % / 19 | 98.6 % / **23** |
| 3 | 1.128 | 102.9 % / 41 | 102.1 % / **45** |
| 10 | 0.638 | 99.9 % / 34 | 99.9 % / 34 |
| 10 | 1.128 | 102.6 % / 59 | 102.8 % / **61** |

**It buys MEASUREMENTS, not accuracy** — +10 to +21 % emitted intervals while
yawing, distance recovery unchanged within 1 %, and exactly nothing when not
yawing. Sold as that, not as an accuracy fix.

### Two harness defects, both caught by controls rather than by reasoning

- **A relative warp against an absolute anchor.** Frames were warped by their
  offset from the *current anchor* while the anchor image sat at its own
  absolute offset, so the displacement LK saw was not the one commanded. The
  **zero-rotation control read 0.1 % of truth** instead of ~100 %, which is
  the only reason it was caught. Fixed to an absolute timeline.
- **The camera went BLACK mid-session** — mean pixel 0.00, and
  `detect_corners` still returned 12–19 "corners" on it. The room lost light
  at ~06:20 local with nobody present. One run (the median-inflation test on
  real frames) was invalidated and re-derived from geometry, which needs no
  camera. **Every frame-based measurement must assert its own frame is not
  black**; a featureless frame produces confident numbers, which is the
  covered-lens finding from §12 all over again.

### Caveat on the whole section

The valid runs had **Laplacian sharpness 50–58**. The archive's gate clip is
321 and the bin clip 1180. This is dim, poorly-textured imagery, so the
absolute survival percentages are pessimistic; the A/B comparisons between
arms are not, because both arms saw the same frames.

---

## 17. The calibration was wired to the WRONG CAMERA, both ways. 2026-09-07

Found while checking that the flat-port rectification (§14 above) would
actually reach the running system — because "a config change that reaches
nothing" is already on this package's record three times, and the round-32
plan wrote down *"assume a fourth."* This is the fourth.

### What was live

`vision_pi.launch.py` shipped:

    fwd_calibration  default  pi_forward_1280x720.json
    dwn_calibration  default  ''

The file's own metadata says
**`camera: pi_test_global_shutter (Microdia USB, bench test unit)`** — USB
vendor **0c45**, which is the **Sonix** unit, which is the **DOWNWARD**
camera. It was captured **2026-09-03**, four days before `f347827` found the
udev rules had the two cameras **swapped**. It was named for the camera the
system then believed it was looking at, and the name outlived the fix.

**Both halves were wrong and neither logged anything:**

| | consequence |
|---|---|
| **forward** (Fantech) | published `CameraInfo` with **fx 1027.87 / HFOV 63.82°** belonging to a different lens. **LATENT, not live — correcting this entry's first version, which said "every pixel→bearing for the srot vision uplink used the wrong focal length."** That overstates it: the sole consumer of `vision_state.calibration()` is `_vision_uplink_tick`, and the uplink is **default-off** (`vision_uplink_camera` defaults to `''`, so the timer is never even created). What actually shipped wrong is the **`CameraInfo` on the forward topic**; nothing consumed it in a default run. The severity is "wrong the moment the uplink is switched on", not "wrong on every mission" — and `bearing.py` exists precisely because a **26 px** principal-point offset is a **+1.264°** aiming bias at frame centre, so wrong intrinsics would make that correction wrong too. |
| **downward** (the DVL) | got **no calibration at all**, so `flow_node` fell back to one focal length and the frame centre — which is exactly the state round 38 measured a **3.08 % axis asymmetry** in and fixed. **The fix was verified in a console tool that passed the path by hand and never reached the launch.** |

So the headline 30 cm result was real, and the code path that produced it is
not the one the vehicle would have run.

### The fix, and the guard

File renamed `pi_downward_1280x720.json`, the two launch arguments swapped,
and the Fantech marked **uncalibrated** explicitly rather than by an empty
default that reads as an oversight.

The durable part: the JSON now carries **`applies_to: ["pi_downward"]`** as
its first key, `Intrinsics.from_json` stops **discarding** that field (it did,
which is why nothing could ever have caught this), and
`test_calibration_binding.py` parses the launch's own defaults and fails if a
calibration is wired to a profile it does not claim. It **reads the files and
never imports them** — a test that imports in a worktree resolves against the
main workspace's stale `install/`, which is how the CLAHE retraction nearly
went the wrong way.

Verified by restoring the original defect exactly: **2 of 3 tests fail.**
Also bites on a missing `applies_to` and on one naming the wrong camera.

### The lesson, stated generally

**A verification that passes a path by hand does not verify the launch.** Every
number in §13 was produced by `flow_console.py --calibration <path>`; the
launch was never in that loop. When a result and a deployment disagree about
where a file comes from, the result is about the tool.

### Still open, and it is not small

**The Fantech forward camera has never been calibrated.** It is the camera the
vision uplink aims with. Until it is, `bearing.py` on the forward path is
running on intrinsics that belong to another lens, or on none. Added to
`BUGS.md`.

**Verified through the launch on the vehicle, 2026-09-07** — which is the
point of this entry, since every §13 number came from a tool passing the path
by hand:

```
[FLOW ] camera='downward' medium='water' f=685.1px (air 513.9 / water 741.0)
        port=RECTIFIED  pool_depth=1.60m
[FLOW ] VELOCITY PATH DISABLED -- pool_depth_m was never set     (flow:=true alone)
[FLOW ] REFUSING: no trackable texture (0/19 points survived)    (the dark room)
```

`flow_node` was **in no launch file at all** — the DVL had to be started by
hand — and now runs as `vision_pi.launch.py flow:=true pool_depth_m:=<m>`,
taking the same `dwn_calibration` the camera takes, by reference. A renamed
data file also needs `rm -rf build/<pkg> install/<pkg>` first: colcon caches
the file list and fails with `can't copy ...: doesn't exist` naming the file
you deliberately removed.

## 18. The launch path reads 106.5 % of truth. Four wrong causes first. 2026-09-07

**RESOLVED. The sensor was right the whole time; the INSTRUMENT was wrong.**
The section below is kept as written, hypothesis by hypothesis, because the
four dead ends are the useful part.

### The answer, measured through the launch

    truth 30.00 cm   measured 31.94 cm   err +1.94 cm   106.5 %
    64 intervals, 16 refused (25 %)
    vx (axial, image-Y)    +4.35 cm
    vy (lateral, image-X) +23.94 cm
    path length |v|        51.72 cm

**§13's result reproduces on the SHIPPED path for the first time** — every
number in §13 came from `flow_console.py` passing the calibration by hand.
`BUGS.md` items 22 and 23's dry half are closed by this.

**AMENDED once there were more slides.** That 106.5 % is ONE slide, taken
with the then-default gyro gains of `(-1, -1)`. Three later slides put that
configuration at a median of **122.3 %**, so 106.5 % was the favourable end
of its own spread — a single hand slide is not a bar. The configuration that
now ships (gains `0`, §21) medians **90.1 %** over three slides.

So the honest headline is: **the launch path measures a 30 cm slide to within
roughly ±10 % on the shipped configuration**, with a hand slide's own ±1 cm
and the ±7 % height uncertainty (§12) inside that. Not 106.5 %.

Read honestly: the projected 31.94 exceeds the raw `vy` integral of 23.94
because the board's heading drifts during a hand slide, so some `vx` leaks
into the projection. Path length 51.72 > 30 because `|v|` never cancels —
a wandering hand and noise both inflate it, and it is an upper bound on
motion, never a distance. The +1.94 cm sits just outside a hand slide's own
±1 cm, and `h = 0.72` is a tape figure the optics dispute (§13 implied
0.7025, which would scale this to 31.05).

### THE CAUSE: two `/arati/state` publishers, disagreeing by 180°

`flow_launch_check` publishes a synthetic `/arati/state` so the node has a
height on a bench with no barometer, and it filled in `yaw_deg = 0.0`. The
MANAGER publishes the same topic with the board's real heading, ~180° here.
The node keeps whichever arrived last.

`DistanceAccumulator` folds `vx·cos(e) − vy·sin(e)` with `e = yaw −
axis_yaw`. A 180° alternation flips `cos(e)` between +1 and −1 **every
interval**, so successive contributions subtract. That is the entire story:
+0.64, +0.81, −1.73, −2.99 cm for 30 cm, the unstable sign, and why three
de-rotation arms measured alike — none of them were the variable.

**Zero is not "unset"; it is a confident claim of due north.** The node
skips NaN, so NaN is the only honest thing a fake state message can say
about a quantity it does not measure. Absence is not zero — and this time I
wrote the zero myself.

### The four causes that were wrong, in order

| hypothesis | how it died |
|---|---|
| **the gyro is noisy at rest** — sd 0.083 rad/s, 17 px of phantom shift per baseline | the operator was MOVING THE RIG during the capture. At genuine rest: **sd 0.0010–0.0015 rad/s, 0.204 px** at a 0.4 s baseline. 55× smaller. Only the operator saying so caught it |
| **the gyro axis mapping is swapped** | measured: `dx←roll −0.770`, `dy←pitch −0.348` are the strongest pairings, which IS the node's convention. Ruled out — and the SLOPES from the same data (978 px/rad vs f=514) are unusable, because hand motion rotates and translates together |
| **de-rotation gains are wrong** | three gain settings on ONE slide, all alike — though this A/B ran on the broken tool, so the refutation is re-measured rather than trusted |
| **the projection axis** | real but partial: lateral read 10 % where axial read 2 %. A slide on image-X lands entirely in `vy`, so AXIAL reads ~0 **by construction** — indistinguishable from a dead sensor |

### What survives as real code findings

1. ~~**A refused interval discarded the travel it covered.**~~ — **WITHDRAWN
   the same day, see §22.** The observation is true and refusals really do
   cluster in the fast part of a move, but the fix for it (holding the anchor
   across a refusal) measured **worse at every refusal rate** and *raised*
   the refusal count, because the widened window still contains the
   disturbance and it cascades. Parameter deleted, behaviour reverted.
2. **The gyro axis mapping is confirmed correct**, which had never been
   checked since the IMU became the srot board. **This is the only finding
   from this section that survived.**

### The method note, because it is the fourth time this round

Every one of the four wrong causes was a statement about the HARNESS
wearing the clothes of a statement about the vehicle. In one session the
instrument published `start` to nobody (QoS), hid the refusal reason, ran
three duplicate copies of every A/B arm, and finally fought the manager for
a field it had no business setting. **The sensor was correct throughout.**

---

## 18b. The original in-progress entry, kept

**Superseded by §18 above; retained because the reasoning is the record.**

Four hand slides against a 30 cm truth, through the launch, with the manager
supplying gyro:

    -8.17 cm    +3.98 cm    +3.38 cm      (one earlier run refused everything)

Short by ~87 %, and one with the sign wrong. §13's 30 cm result came from
`flow_console.py`, which passed the calibration by hand; this is the first
time the LAUNCH path has been slid, and it does not reproduce §13.

### The suspect, named by the node's own refusal

    REFUSING: rotation-dominated (1.43 of the flow)

`rot_fraction > 1` means the de-rotation term subtracted was LARGER than the
total flow measured. That is this project's own recorded failure mode: *"a
bad correction is worse than none -- de-rotation with an unvalidated mapping
destroyed 35.7 cm of real travel."* The §12 gains were calibrated on a rig
where camera and IMU were rigidly coupled in a known orientation; **the IMU
is now the SROT BOARD** and nothing had re-checked its orientation relative
to this camera.

### RETRACTED WITHIN THE HOUR: "the gyro is noisy at rest"

I measured `/arati/imu_rates` for 30 s and reported pitch sd **0.083 rad/s**,
which at a 0.4 s baseline is **17 px** of phantom shift against an 8 px
keyframe threshold -- a complete explanation, and wrong. **The operator was
moving the rig during that capture.** Those were real rotations. The number
says nothing about noise and is withdrawn. A "rest" measurement that nobody
confirmed was at rest is not a measurement, and the only reason it did not
survive is that the operator said so.

### What DOES survive: the axis mapping is not swapped

Image flow (LK, consecutive frames) against each gyro axis, 514 intervals:

| | gx/pitch | gy/roll | gz/yaw |
|---|---|---|---|
| **dx** | +0.643 | **-0.770** | -0.080 |
| **dy** | **-0.348** | +0.232 | +0.125 |

The strongest pairings are `dx <- roll` and `dy <- pitch`, which IS the
node's convention. So the mapping is right and a swap is ruled out.

**The SLOPES from the same data are NOT usable, and the reason is a rule
already in the ledger.** They came out at 978 px/rad against `f_x = 513.9`
(1.90x) and 844 against `f_y = 516.9` (1.63x). Hand motion rotates and
translates together, so translation loads onto the rotation regressor:
*"excite one axis at a time -- correlated regressors leave the split
undetermined while the fit looks healthy."* A 1.9x gain fitted from that
would be fitted to the operator's wrist.

### The experiment that settles it

`tools/bench/flow_derot_ab.py` -- three de-rotation settings measured on ONE slide,
because a hand slide is not repeatable to better than ~1 cm and sequential
arms cannot resolve a difference smaller than the operator. `flow_node` reads
frames off a topic, so extra instances watch the same camera and share one
`distance_control`; every arm sees the identical motion.

    A  shipped   (-1, -1)      B  none  (0, 0)      C  flipped  (+1, +1)

B >> A means de-rotation is destroying travel; C >> A means the signs are
wrong; all alike means rotation is not the cause and the loss is elsewhere.

## 19. De-rotation measured THREE WAYS on the vehicle: OFF wins. 2026-09-07

Three 30 cm lateral slides, three gain settings, **every arm on the same
slide** (extra `flow_node` instances read the same image topic and share one
`distance_control`, so the operator's hand is common-mode rather than a
variable).

| arm | slide 1 | slide 2 | slide 3 | median | spread |
|---|---|---|---|---|---|
| A shipped `(-1,-1)` | 109.4 % | 131.2 % | 103.0 % | **109.4 %** | 30.89–39.37 (**8.5 cm**) |
| **B off `(0,0)`** | 106.0 % | 105.0 % | 97.4 % | **105.0 %** | 29.23–31.80 (**2.6 cm**) |
| C flipped `(+1,+1)` | 94.6 % | 102.0 % | 87.5 % | **94.6 %** | 26.25–30.61 (4.4 cm) |

**A over-reads on every slide, C under-reads on every slide, B sits between
and is 3x more consistent than A.** That brackets the true gain strictly
between −1 and +1 and near zero: the rotation coupling on this mount is far
weaker than the shipped ±1 assumes.

The prediction going in was "C beats A because the sign is wrong". Half
right — C's median error is −5.4 cm against A's +9.4 cm, so **the sign is
indeed wrong** — but the prediction missed that **B beats both**, which the
sign hypothesis alone does not explain. A wrong sign would make C good, not
make zero good.

### DO NOT READ THIS AS "TURN DE-ROTATION OFF"

This slide is **translation-dominated**. §12 measured de-rotation *halving*
the error at 0.638 rad/s (139 % → 85.5 % of truth), and that regime is a
yawing vehicle, which is most of a mission. What this measures is that **the
shipped GAINS are wrong for this mount**, which §12 predicted in as many
words — *"the axis mapping and the method carry over; this gain does not,
whatever its cause. Re-derive it on the hull."* — and which nobody had done.

The gains need **deriving, not deleting**. `tools/bench/flow_derot_calibrate.py`
does it from tilt-only motion with an excitation gate and held-out scoring,
because fitting them from a SLIDE gives 1.90 / 1.63 — numbers fitted partly
to the operator's wrist.

### The rig that made this readable

A hand slide is repeatable to about ±1 cm and the arms differ by less, so
sequential runs cannot separate them. Measuring every arm **on one slide** is
what turns an unresolvable comparison into a clean one, and it is only
possible because `flow_node` reads frames off a topic.

Two instrument defects had to be fixed first, and both produced plausible
tables rather than errors: three duplicate copies of every arm (`ros2 run`
execs the node as a child, so `terminate()` killed only the wrapper), and a
fake `yaw_deg = 0.0` fighting the manager's 180° so the projection sign
flipped every interval. **The first A/B, which said all three arms were
alike, was measured through both and is withdrawn.**

## 20. The de-rotation gains, re-derived on this mount. THE SIGN WAS WRONG. 2026-09-07

§12 said the gains would not carry to the vehicle and asked for them to be
re-derived on the hull. Done, from tilt-only motion, one axis per run,
fitted through the origin with k-fold held-out scoring.

| axis | parameter | **measured** | shipped | held-out rms | vs predicting zero | R² | fold sd |
|---|---|---|---|---|---|---|---|
| roll | `gyro_gain_x` | **+1.058** | −1.000 | 4.231 px | 14.418 px (**3.4×**) | 0.913 | 0.008 |
| pitch | `gyro_gain_y` | **+0.830** | −1.000 | 4.854 px | 10.647 px (2.2×) | 0.789 | 0.031 |

**The magnitude was never the problem — only the SIGN.** Both gains are near
unity, which is what a correct focal length predicts; both are POSITIVE where
the shipped pair is negative.

### CORRECTION, made before this was acted on: I explained the flip wrongly

This entry first said "the mount changed when the IMU became the srot board".
**§12's own opening refutes that**: *"The srot board carries the downward
global-shutter camera on a rigid mount"* — **same board, same camera**. The
mount did not change, and I should have read the section I was citing.

**So there is a real, unresolved contradiction, and it is stated rather than
smoothed:**

- §12 fitted `gx −1.150 / gy −1.095` and MEASURED them working: false
  velocity under pure rotation fell **575.7 → 57.1 mm/s (−90 %)**.
- Today's fit gives `+1.058 / +0.830` on the same hardware, and today's A/B
  ranks the shipped **−1** as clearly WORST.

Both are measurements; they cannot both describe the same convention. The
likely seam is that this tool fits the coupling against **its own
consecutive-frame LK median**, while the node measures with an
**anchor-based planar rigid fit**, a mean rate over the baseline, and a `td`
shift — every one of them added after §12. A sign that flips anywhere in
that chain moves the fitted gain and not the physics.

**Therefore the fit is NOT authority here; the A/B is.** It is the only test
that runs the node's own pipeline end to end and scores it against a tape.
Until it decides, the default stays at `−1.0` and both candidate values are
parameters. Recorded so nobody reads `+1.058` as settled.

### This explains §19's A/B ordering exactly, which is the real confirmation

Residual error scales with `|S + g|`, and `S ≈ −1.058`:

| arm | `g` | `|S+g|` | measured |
|---|---|---|---|
| A shipped | −1 | **2.058** | 109.4 %, spread 8.5 cm — clearly worst |
| B off | 0 | 1.058 | 105.0 %, spread 2.6 cm |
| C flipped | +1 | **0.058** | 94.6 %, spread 4.4 cm |

A is doubly wrong, B half wrong, C nearly right — which is why A stood out
and B/C were close on a slide where rotation is small. Two independent
experiments, one number.

**Caution: A gain that FITS better is not yet a gain that MEASURES better.** These
are fitted against image flow during a tilt; the thing that matters is
distance error on a slide. Validation A/B: shipped vs derived vs off, and
the default does not change until derived wins there. `BUGS.md` §11 item 24.

The excitation gates earned their place: 420 and 446 intervals, rotation
spread 13.0 and 11.4 px sd. A fit from a SLIDE instead gave 1.90 / 1.63 —
same sign, ~2× the magnitude, because translation loads onto the rotation
regressor. Same number, measured two ways, differing by exactly the
contamination the ledger rule warns about.

## 21. The fitted gains were REFUTED by the validation A/B. Default is 0. 2026-09-07

§20 derived `+1.058 / +0.830` and said the A/B, not the fit, was the
authority. The A/B was run, and it refuted them. Recording the refutation
with the same weight as the derivation, because shipping the fitted pair was
the obvious next step and it would have been wrong.

Three 30 cm slides, three gains, **every arm on the same slide**:

| arm | slide 1 | slide 2 | slide 3 | median | median \|err\| |
|---|---|---|---|---|---|
| A shipped `(-1, -1)` | 122.3 % | 143.5 % | 99.4 % | 122.3 % | 22.3 % |
| B **fitted** `(+1.058, +0.830)` | 100.2 % | 70.0 % | 75.5 % | 75.5 % | 24.5 % |
| **C off `(0, 0)`** | 107.4 % | 90.1 % | 84.1 % | **90.1 %** | **9.9 %** |

**The fitted pair OVER-corrects** — it subtracts too much and the distance
under-reads — while the shipped `-1` over-reads by about as much the other
way. The zero crossing sits near `g = 0`.

### Why the fit and the A/B can both be right — §12 named it in advance

The effective gain depends on **where the pivot is**: `f·(1 − r/h)`. The
calibration excites rotation by tilting about the **lens**; the operator's
slide pivots about a **shoulder**. No single constant serves both, so a gain
fitted on one does not transfer to the other. That is also the most likely
reason §12's `−1.150` and this round's `−1.058` coupling cannot be
reconciled — **different pivots, not different physics.**

### What ships, and why zero is a measured choice rather than a surrender

- it is the best of the three on the actual task (9.9 % against 22.3 / 24.5);
- it is the **only value that cannot double the error** — the residual is
  `(S + g)`, so `g = 0` leaves exactly the uncorrected term whatever `S` is;
- `−1.0` was measurably the **worst available value** on this hull, so
  leaving it untouched was the one indefensible option.

### This is NOT "de-rotation does not work"

§12 measured it **halving** the error at 0.638 rad/s, and that regime — a
yawing vehicle — is most of a mission, while every slide here is
translation-dominated. Re-enabling needs a **high-rotation test on this
hull, excited at the pivot the vehicle actually turns about**. `BUGS.md` §11
item 24.

### THE EXPERIMENT'S OWN ERROR FLOOR IS ~8 %, SO 9.9 % RESOLVES ALMOST NOTHING

Stated so the winning arm is not over-read. On a 30 cm hand slide:

| term | size |
|---|---|
| hand slide repeatability | ±1 cm = **±3.3 %** |
| height uncertainty, §12's ±5 cm on 0.70 m | **±7 %** (velocity is linear in h) |
| combined, in quadrature | **~7.7 %** |

The best arm measured **9.9 %**. That is barely outside the floor of the
instrument measuring it, so **this test cannot tell a 10 %-accurate sensor
from a 3 %-accurate one** — it can only rank the arms against each other,
which is exactly what it was built to do and all it should be quoted for.

Getting a real accuracy number needs the relative hand error to shrink:
**2–3 m legs**, which is `BUGS.md` §11 item 8 and a pool. Comparing against
Nortek's 0.5–1 % or Ferrera's 0.89–1.88 % ATE on the strength of a 30 cm
hand slide would be comparing our ruler to their sensor.

The lens-pivot coupling is kept in the source as `_GYRO_GAIN_LENS_PIVOT` so
nobody re-runs the tilt calibration to learn something already measured, and
`TestDeRotationSignConvention` pins `g = -S` in code, exactly and offline, so
the convention cannot drift silently again.

## 22. My own "refused intervals lose travel" fix — MEASURED AND WITHDRAWN. 2026-09-07

§18 recorded this as one of the two real code findings that survived the
instrument debacle. It does not survive its own measurement.

`_process` advances the anchor before `_evaluate` decides, so a refused
interval discards the travel it covered. The fix — hold the anchor across a
refusal so the next interval measures the whole displacement — was put behind
`reanchor_on_refusal`, **default unchanged**, precisely so it could be tested
before it shipped. Tested offline against a chosen truth of 0.5604 m, with
forced rotation-dominated refusals:

| refusals | advance (shipped) | hold (the "fix") | verdict |
|---|---|---|---|
| none | 0.5604 | 0.5604 | equal |
| 1 in 8 | **0.4437** | 0.1868 | holding is worse |
| 1 in 5 | **0.3736** | 0.0934 | holding is worse |
| 1 in 3 | **0.2102** | 0.0467 | holding is worse |

**Holding is worse at every rate, and it RAISES the refusal count** (5 → 7,
8 → 10). That is the mechanism: holding widens `dt`, the widened window
still contains the disturbance that caused the refusal, so the next interval
refuses too and it **cascades**. Deferring a measurement only pays if the
next one is accepted, and a persistent cause guarantees it is not.

**So the parameter is deleted and the behaviour reverted.** Travel lost to a
refusal is the *price* of refusing; the lever that matters is refusing less
often. `TestRefusalTravelIsThePriceOfRefusing` pins it with these numbers.

### Two method notes, both of which nearly cost the result

**The reasoning was good and still wrong.** "Refusals cluster in motion, so
the lost travel is not a uniform sample" is true, and it does not follow that
holding the anchor recovers it. This is the second time in one session that a
mechanism was correctly identified and the fix for it measured backwards —
the first being the de-rotation gains (§21).

**Three refusal triggers were tried and the first two exercised NOTHING while
passing.** Withholding the gyro does nothing, because `integrate_rate`
interpolates across a missing sample; nulling `_depth_m` does nothing,
because `_last_height` is cached. Both left every arm at exactly truth — a
vacuous test agreeing with its own premise. The refusal-count assertion is
now mandatory: **a test about what happens during refusals has to prove
refusals happened.**

## 23. Motion blur: the shutter, not the detector. Measured + SOTA. 2026-09-07

Reported as two problems — "barely finds the board" and "lots of motion
blur". One cause.

### Measured on the forward Fantech, same room, same lens

| setting | mean | clipped | sharpness |
|---|---|---|---|
| **auto (what shipped)** — Aperture Priority, `exposure_time_absolute = 2000` | **26.6** | — | 163 |
| manual exp 50 (5 ms), brightness 150 | **135.0** | 6.5 % | 122 |
| manual exp 50, brightness 255 | 220.2 | 53.5 % | 57 |

**Auto chose a 200 ms shutter.** Blur from rotation is `f·ω·t_exp`, so at
f = 514 and 0.64 rad/s that smears **66 px**. No detector recovers from
that, and the failure presents as *"the detector is bad"*.

**`gain` is INERT on this unit** — 20 / 50 / 100 give identical frames. Only
exposure and brightness do anything, so gain is not exposed as a knob.

**It is the camera, not the room:** the downward camera reads mean 179 in the
same room.

### The detector was already the right one — measured, on 21 real frames

| | hit rate | ms/frame |
|---|---|---|
| **`findChessboardCorners` 480 px** | **76.2 %** | 50 |
| `findChessboardCorners` 640 px | 57.1 % | 89 |
| `findChessboardCorners` full 1280 | 61.9 % | 224 |
| `findChessboardCornersSB` 480 px | 38.1 % | 43 |
| SB `EXHAUSTIVE|ACCURACY` 640 px | 42.9 % | 148 |

Full resolution is **worse** than the downscale, and SB is **half as good** —
confirming the earlier "SB rejected" note with numbers on our own data. The
76 % ceiling is what a 200 ms shutter leaves behind. **The fix was upstream
of the detector**, which is the whole lesson: the obvious move was to change
the detector, and it would have bought nothing.

### What the field does (searched, cited)

- **Zhang, Forster & Scaramuzza, ICRA 2017** — choose exposure by maximising
  a *gradient-based image quality metric*; beats both the camera's built-in
  auto and any fixed exposure.
- **Han et al., IEEE/ASME T-Mech 2023, "Camera Attributes Control for VO with
  Motion Blur Awareness"** — the one that matches our problem exactly:
  quality = weighted gradient + entropy, then **estimate scene motion by
  optical flow and compute the maximum exposure that avoids blur**, and set
  exposure to the smaller of the two. **This is the design we adopted.**
- **DRL-AE (arXiv 2404.01636)** — RL, joint exposure+gain: **+38 % SIFT
  features** (1306 vs 946), converges in **3–5 frames vs 10–30** for built-in
  auto. Notably it **does not** handle motion blur, and says so.
- **Deblurring is the wrong lever here** — inertial-aided deblurring is real
  and real-time, but blind deconvolution "fails frequently for larger blur"
  and assumes *spatially-invariant* blur, which rotation violates. When the
  shutter can be shortened, shorten it. Recorded as a settled negative.

### What shipped

`webcam.py` never touched exposure, so BOTH mission cameras ran on the
driver's auto. It now pins a manual shutter, and `max_blur_px` inverts
`f·ω·t` into a **cap**:

    t_max = max_blur_px / (f_px · ω_max)
    → 1 px at f 514, ω 0.638 rad/s = 3.05 ms

Our departure from Han et al.: they estimate ω from optical flow; we take the
vehicle's expected `max_rate_rad_s`, because a static bound cannot lag the
motion it is bounding. **The live-gyro version is the obvious next step** —
we publish body rates at 50 Hz and the flow node already consumes them.

### AND THE FRAME RATE IS THE CAMERA, NOT THE SOFTWARE

Reported as "10 fps, detect 1568 ms" after the exposure fix, which looked
like the fix had backfired. Two hypotheses, both mine, both refuted by
measurement:

| hypothesis | verdict |
|---|---|
| detection starves the capture thread across all 4 cores | **REFUTED** — A/B with `cv2.setNumThreads(2)`: **15.0 fps in BOTH arms**. Not shipped. |
| the exposure fix slowed detection | **partly** — a bright scene has more edges than a dark one, so a no-board frame costs more. But measured here it is **113 ms**, not 1450; that figure is a busier scene, and it is scene-dependent either way. |

**Raw capture, nothing else running at all: 15.0 fps** while the driver
advertises `CAP_PROP_FPS = 30`. The Fantech's rate wanders — 30.3 / 15.0 /
7.5 measured across sessions — and a **replug** is the known remedy. That is
carried ledger item 9, and no tuning in our code moves it.

**480 px is the optimum, not a compromise**, which also settles the "detect
finer to see more" instinct:

    280px 38.1 %   320px 42.9 %   400px 47.6 %
    480px 76.2 %   560px 71.4 %  1280px 61.9 %

It beats everything smaller and everything larger. `CALIB_CB_FAST_CHECK` is
a wash (306.8 vs 307.4 ms, identical hit rate) and is not used.

Closes `BUGS.md` §11 item 12.

**Method note.** The test for the cap first *reimplemented* the rule, and an
injected defect (a cap that lengthens as well as shortens) left it GREEN.
That is round 33's failure verbatim. The arithmetic is now a module-level
pure function and the test extracts it **by AST from the source file** — no
package import, so no stale-install trap either. Three injections, three
catches.


---

## §24. THE RETURN LEG IS VISUALLY UNSUPPORTED — and three measurements said three different things

2026-09-07, on the vehicle, `gate_rescue_repair.hef` on the Hailo, against
the 72 labelled back-side frames in `datasets/RETURN/backside`.

| conf | preds | R@IoU.3 | R@IoU.5 | R@IoU.7 | classes |
|---|---|---|---|---|---|
| **FULL-FRAME null** | 72 | **100.0 %** | **15.3 %** | **1.4 %** | — |
| 0.05 any class | 108 | 73.6 % | **9.7 %** | 2.8 % | repair 84, gate 24 |
| 0.10 any class | 55 | 52.8 % | 4.2 % | 1.4 % | repair 53, gate 2 |
| 0.25 any class | 23 | 26.4 % | 0.0 % | 0.0 % | repair 23 |
| any conf, **`gate` class only** | ≤24 | **0.0 %** | **0.0 %** | **0.0 %** | — |

**The verdict is the null row.** GT boxes average **41.9 % of the frame**, so a
single box covering the whole image scores **100 %** at IoU 0.3 — the
threshold at which the detector looked like it worked. At IoU 0.5 the null
scores 15.3 % and the detector scores **9.7 %: worse than guessing "the whole
frame"**. The `gate` class specifically is 0.0 % everywhere. The structure is
not being localised; large sloppy `repair` boxes are.

**Warning: Three measurements, three different answers, two of them mine.**

1. `tools/studies/return_check.py` reported **0.0 %** — right, but by accident. It
   name-matches `gate_backward`, which no 2025 model has, so 0.0 % was
   arithmetic. Worse, those `robosub_gate*` weights predict **nothing on the
   FRONT side of this same season's gate data** (0 boxes at conf 0.10 on 6/6
   frames), so they could not have answered the question either way.
2. My class-agnostic re-test on the shipping model reported **73.6 %** and I
   nearly reported the return leg as healthy.
3. The **null baseline** settled it. It cost four lines and it is the only
   row in the table that makes any of the others readable.

**The rule, stated so it is not relearned:** when ground-truth boxes are a
large fraction of the frame, IoU 0.3 is not a detection threshold, it is a
coin toss in the detector's favour. **Always score the trivial model.**

**What this does NOT say.** It does not say the return leg is dead. RoboSub
scores **Return to Home at 300 points** for *"at the end of the run, while
underwater, the AUV passes back through the start gate"* — there is no
requirement to *see* the gate. That is a navigation result (heading + DVL
legs), not a detection one, and it is worth stating before anyone trains a
model for it.

For comparison from the same scoring table: **Avoid Debris (slalom) is up to
800 points** — 200 any + 400 correct + 200 correct-depth — and we hold
**2,102 labelled slalom images and zero slalom model**, against 72 labelled
back-side frames. Points per unit of work is not close.

### §24a. The slalom archive is 651 frames, not 2,102 — and its splits leak

Recorded while deferring slalom (new footage will be collected in water),
because the plan quotes 2,102 labelled images in three places and that is
**3.2x too many**. Measured by MD5 over the image files:

| set | labelled unique frames | overlap |
|---|---|---|
| `salom` | 651 | — |
| `salom_distant` | 400 | **100 % inside `salom`** |
| `salom_closeup` | 251 | **100 % inside `salom`** |
| **union of all three** | **651** | `salom` IS distant + closeup merged |

Two consequences:

1. **The round-35 plan's held-out scheme was self-defeating** — *"train on
   `salom`, validate on `salom_distant`/`salom_closeup` as held-out
   sessions"*. Those are 100 % subsets of the training set, so it would have
   validated on training data and produced an excellent, meaningless number.
2. **`salom_distant`'s own `valid` and `test` are 100 % leaked from its
   `train`** (16/16 and 66/66). `salom_closeup`'s are clean (0 overlap).

Also: `images/` holds a `.npy` beside every `.png`, so a naive `ls | wc -l`
doubles every count. That is where "2,102" came from -- 1,302 + 800 counted
with the sidecars in.

Nothing here changes the deferral. It changes what a future training round
may claim about the data it has.

---

## §25. THRUSTER TELEMETRY: 958 frames, every one exactly zero. 2026-09-07

The question was "how good and how real is the thruster data". It is
**decodable and real as a frame, and empty as a measurement.**

| quantity | measured | how |
|---|---|---|
| `ESC_STATUS` (291) frames recorded | **958** across two bench sessions | `~/arati_runs/*.tlog` |
| CRC-valid | **958 / 958** | the SHIPPED `_decode_esc_status`, `crc_extra = 10` |
| index blocks present | `0` and `4` — all eight slots | both sessions |
| distinct signed rpm values seen | **`{0}`** | every slot, every frame |
| non-zero rpm ever observed | **NONE** | — |
| ESC voltage / current / temperature | **literal zeros at the firmware source** | `mav_stream.cpp:176-200` |

**The bar this sets, and it is a negative one:** *no non-zero thruster value has
ever crossed this wire on this vehicle.* Any result built on ESC telemetry is
untested against real data until thrusters are attached.

### The trap it exposes, which nearly became a shipped defect

The board emits **all eight slots whether or not an ESC is attached.** So on a
hull with no thrusters:

- frames are arriving → a message-count gate says **healthy**
- `len(rpm) == 8` → a completeness gate says **healthy**
- every value is `0` → indistinguishable from a still, armed, healthy hull

`health_reporters.thrusters` was gated on `esc_msgs`, a driver attribute that
**does not exist**, so `getattr(fc, 'esc_msgs', 0)` returned 0 forever and the
answer was a permanent UNKNOWN. **UNKNOWN was the CORRECT answer**; the defect
was arriving at it through a typo rather than a measurement. The obvious repair
— supply the missing counter — would have converted a correct UNKNOWN into a
**permanent false OK on the pre-fire safety gate**, on a vehicle with no
thrusters at all. `test_health.py` asserted that false OK and passed.

The reporter now grades `fc.thruster_health()` — the driver's presence verdict,
built on the board's first-arm announcement — and a message count is not an
input to it.

### The asymmetry the gate must keep

    ok is False -> REFUSE the shot   (reported, then stopped, or turning backwards)
    ok is None  -> ALLOW, log loudly (nothing announced — most sessions)

Refusing on `None` is the tempting symmetric rule and it is worse than the bug
it fixes: `None` is this hull's permanent state, so `fire()` would become a
silent no-op at competition — the SURFACE-mode shape, pointed at the payload.
Pinned by `test_prefire_thruster_gate.py`, verified by injection.

### What would make the data real

**PR F** — `esc_present`/`esc_fault` are already members of `Snap`, in scope at
the packing site, while `ESC_TELEMETRY.count` ships literal zeros. One line,
ESP32 only, no bandwidth. It outranks PR C.

### Also corrected

`esc_status_rpm`'s docstring cited "a recorded dive: 434 of 434 frames decode"
as if it evidenced real telemetry. It was a **bench** session with no thrusters,
and it evidences decodability only. Now says so.

---

## §26. THE SECOND BOARD, AND `KILL = 0` MEANING TWO THINGS. 2026-09-07

Read the firmware for what arati_ws is not using. The answer was a whole board.

### The second board exists and owns two things we care about

`src/second_board/main.cpp` (never read before this round): an ESP32 that lives
with the **thruster** battery. A rotary AS5600 knob drives a MOSFET that makes
or breaks propulsion power, and it reports the **thruster pack voltage** to the
control board over ESP-NOW. The control board's own ADC measures the
**electronics** pack — a different battery.

| quantity | where it is | do we consume it |
|---|---|---|
| thruster pack voltage | `BATTERY_STATUS` **instance 1** | **yes** — `Telemetry.thruster_voltage` |
| electronics pack | `BATTERY_STATUS` instance 0, `SYS_STATUS` | yes |
| kill-switch state | `NAMED_VALUE_FLOAT "KILL"` | read, displayed, **gated nothing** |
| ESP-NOW link liveness | **presence of `BATTERY_STATUS` id 1** | not used until now |

**A PR was drafted and then withdrawn before sending**: I was about to ask them
to put the thruster pack on the wire. It is already there, on instance 1, and we
already demux by id. "What is already there that we are not using" beat "what do
we need them to add" for the second round running.

### `KILL = 0` MEANS "LIVE" **OR** "NOBODY IS TELLING US"

```cpp
kill = f ? s_kill : false;   // link lost -> don't assert kill (display-only)
                             //   fw src/drivers/espnow_link.cpp:49
```

It is **not** display-only: it is packed onto MAVLink (`mav_stream.cpp:846`) and
re-emitted by the ground station from the LoRa flags. `state_types.h:124` still
says `(display-only)`, which is what makes the behaviour look right on review.

**Consequence, and nothing refused it on either side** — the firmware's own
`canArm()` checks IMU, leak and pack voltage and never looks at the kill state.
On a hull whose knob is outside its ON windows: arming succeeds, every motion
verb runs its full profile against unpowered ESCs, the payload fires, and the
mission completes on a motionless vehicle.

**Observed live, in one status row of our own log:**

    BAT main  1.39V | thruster -- | ... | LEAK dry | KILL clear
                      ^^^^^^^^^^^                    ^^^^^^^^^^
                      no instance 1 => no ESP-NOW link at all
                                                     yet we asserted "clear"

### The fix, ours, no firmware change

`BATTERY_STATUS` id 1 is **suppressed rather than zeroed** when ESP-NOW is stale
(`if (s.pm2_present) sendBattery(1, ...)`), so its presence **is** the link
liveness. `Telemetry.kill_switch` is now `Optional[bool]`; the status line reads
`KILL UNKNOWN (no 2nd-board link)`; `arm()` refuses on **known**-engaged only.

**The asymmetry is the same one the pre-fire gate needed** and for the same
reason: a bench vehicle with no second board is ordinary, so refusing on UNKNOWN
would make `arm()` unreachable there.

**PR #12** asks them to apply their own rule (`SCALED_PRESSURE2` is suppressed,
*"Absence is the signal"*) to `KILL`. One line; `s.pm2_present` is a member of
the same `Snap`, 25 lines above. The **LoRa path has no proxy at all** —
`LT_FLAG_THR_LINK` is the *Pico* link, not ESP-NOW, and the GCS never reads it.

### Config defaults that silently disable features

21 board params default to zero. Load-bearing ones: `LEAK_EN`, `ESPNOW_EN`,
`MOT_BAT_V_MAX`, `THR_TRIM_EN`, `MTUNE_EN`, all the feedforward/drag terms.
And **`ARMING_CHECK` (default 1) is referenced nowhere on our side** — set to 0
it makes the firmware skip *every* pre-arm check, including the leak refusal,
and nothing here would notice.

### A gap in our own work, one hour old

`autotune()` polled mode and armed for up to 150 s **in silence** while eight
thrusters ran at full authority. The board publishes `STUNT_PRG` and the live
limit-cycle measurement `AT_N`/`AT_AMP`/`AT_TU`/`AT_OKPCT` for exactly this —
*"so a run can be watched from the GCS instead of only explained after it
aborts"* (`autotune.h:34`). Now surfaced every 5 s; `AT_TU`/`AT_OKPCT` read 0
while collecting, so "gathering" and "stuck" are distinguishable here and
nowhere else.

### The safety-gate audit, run against the real board 2026-09-07

`sp.SAFETY_GATES` + `safety_gate_findings()` (pure, so the table is testable
with no board) + a `== safety config ==` section in `srot_connect`. Measured on
the vehicle's own board the first time it ran:

| param | live | verdict |
|---|---|---|
| `LEAK_EN` | **0** | **CRIT** — leak failsafe AND the leak pre-arm refusal, both off |
| `ESPNOW_EN` | 1 | OK |
| `ARMING_CHECK` | 1 | OK |
| `FS_BAT_ENABLE` | 1 | OK |
| `FS_GCS_ENABLE` | 1 | OK |
| `MOT_BAT_V_MAX` | **0** | WARN — a timed leg is pack-state dependent |
| `THR_TRIM_EN` | **0** | WARN — no per-motor thrust normalisation |

**This converts two carried ledger items from remembered to machine-checked.**
`LEAK_EN = 0` had been written down since 2026-09-03 and nothing looked at it
each session.

And it separates two states that read identically before: `ESPNOW_EN = 1` with
`KILL UNKNOWN` and `thruster --` means the link is **enabled but not
delivering** (second board unpowered or absent), not that the feature is off.

`ARMING_CHECK` is the one to watch — default 1, and at 0 the firmware's
`canArm()` returns true immediately (`arming.cpp:13`), skipping every check
including the leak and battery refusals. It was referenced nowhere on our side
until this round.

---

## 26. The actuator quantum — the bar every control gain is really tuned against

Round 40. Source-derived from `mixer::oneToDshot`, **verified by transcribing the
firmware's own `thstExpo()`/`oneToDshot()` into C, compiling, and comparing — all
10 DShot integers match exactly.** Live parameters read off the vehicle's board.

| quantity | shipped | measured | bar | evidence |
|---|---|---|---|---|
| per-motor demand deadband | — | `t < 0.005` → DShot 1048 (motor stopped) | commands below it are a **silent no-op** | `mixer.cpp` `oneToDshot` |
| smallest non-zero output | `MOT_SPIN_MIN = 0.15` (live) | **DShot 1210 = 16.13 % of band** | the actuator is a **relay**, not continuous | ditto |
| host stick at the cliff | — | **0.714 % of full stick** | do not emit below this | live `PILOT_EXPO 0.30`, `GAIN 1.0` |
| smallest yaw RATE | `PILOT_YAW_RATE = 160` (live, 3.6× default) | **3.20 °/s** | below 2.856 % stick STABILIZE **holds** instead of turning | `attitude_control.cpp` |
| worst mixed-axis direction error | — | **25.6°**, with a **38° jump** for a 0.2 % command change | **never command lat+yaw together in the terminal phase** | `.claude/context/platform/srot-architecture.md` §3b |

**What this bar invalidates:** `vision.range_gain_floor` was measured as
ineffective in round 35 and shipped OFF. It could not have worked — the
quantisation is **downstream of every gain we own**. Do not re-attempt a
host-side gain softener against this actuator; the lever is duty or axis
selection, not amplitude. Filed upstream as `srot-control-board#13`.

## 27. Heading — THE EARLIER ENTRY WAS CONTAMINATED

**Retracted.** The captures behind the previous version of this section were
taken while the board was being handled — the operator confirmed it. Every number
in it is void, including the one it led with.

| claim | status |
|---|---|
| "6.36 ° p2p wander on a motionless board, reproducible to 9 %" | **RETRACTED** — board was not motionless |
| "≈ 10 ° of heading uncertainty over a 15-min run" | **RETRACTED** — built on the above |
| drift +0.027 / +0.377 / +0.306 °/min | **RETRACTED** — contaminated captures |
| "the sign flips between sessions" | retracted earlier the same round (estimator noise) |
| "quarters measure bias, halves measure wander" | retracted earlier the same round (backwards) |

**Verified still** — three 480 s captures, gyro-gated:

| capture | gyro max | quiet | drift | p2p | verdict |
|---|---|---|---|---|---|
| 1 | 0.0224 rad/s | 100.0 % | **+0.006 °/min** | **0.075°** | STILL |
| 2 | **0.2154** | 99.8 % | −0.011 | 0.098° | **NOT STILL — excluded** |
| 3 | 0.0376 | 99.9 % | **−0.009 °/min** | **0.078°** | STILL |

**Bar: |yaw drift| < 0.01 °/min and < 0.08° p2p per 8 min, at rest.** That is
~25× better than the contaminated figure and ~60× better than the firmware's own
stated 0.5-3 °/min.

**Capture 2 is the gate earning its keep** — 99.8 % quiet with a benign-looking
drift, excluded on a single 0.215 rad/s excursion. On average it looked clean,
which is exactly how the contaminated captures got published.

**Caution: AT REST ONLY, and the distinction matters.** A stationary MEMS fusion can
estimate and cancel its own gyro bias, and the BNO085's fusion is a black box to
us — the stillness that makes this clean may be what enables a correction that
will not operate under way. **Drift under motion is NOT established** and needs a
pool run with periodic returns to a known heading. Do not use this bar to justify
trusting an absolute heading late in a mission.

**Warning: THE RULE THIS COST US.** Three separate drift measurements in this project
have been ruined by treating *"it is on a bench"* as evidence of stillness. The
board publishes its own gyro at 50 Hz inside ATTITUDE and we already republish it
as `/arati/imu_rates` — **stillness was always measurable and was assumed
instead.** `tools/bench/yaw_drift_check.py` now gates on it and refuses to report a
drift with no gyro available, because absence of a stillness check is not
evidence of stillness.

**An environmental assumption is a measurement you have not taken.**

---

## Forward camera rate — `pi_forward.fps` 15 → 60 (2026-09-09)

> **2026-11-18: the rate moves within one day.** The same Fantech on Kutum
> gave the forward detector **29.8 Hz** in the afternoon (section 87) and
> **9.5-10.0 fps** of frames that evening under room light, counted by the
> camera node's own fresh-frame publish (`pub=10.0Hz`) and by `vision_check`
> from `camera_info`. Three rates from one unit, 30, 15 and 10, fit a camera
> that lengthens its frame time in low light, which a dim pool would trigger.
> Not yet tested against measured light. Until it is, `vision_check` names
> the camera as the cause when the forward detector is under its bar, and the
> answer for frames is the Sonix forward or the board-triggered sensor below.
>
> **Tested against light, 2026-11-18 evening.** Raw `v4l2-ctl --stream-mmap`
> on Kutum, nothing else on either camera. The Fantech scene measured mean
> grey **28.3** (against 124.5 on 2026-11-10, when it gave 15.0 fps). It gave
> **10.01-10.07 fps** at MJPG 640×360, 640×480 and 1280×720, all negotiated at
> 30/1, in auto exposure and in manual exposure from 0.5 ms to 200 ms, with
> power-line 0/50/60 Hz and gain 5 or 100. Manual exposure is ignored: mean
> grey 28.3-28.7 at every setting. Each camera is on its own USB 2 bus at 480
> Mbit/s, so bandwidth is not the cap. In the same light the Sonix
> global-shutter camera delivered **210.99 / 120.72 / 60.42 fps** for 210 /
> 120 / 60 requested. Brightness 28 → 10 fps, 125 → 15 fps, afternoon → 30:
> the Fantech's rate is set by its own exposure, which the host cannot set.
>
> **Camera assignment, decided on this measurement.** Fantech forward, Sonix
> downward stays. Forward needs colour: the props are told apart by colour
> and the models are trained on colour frames. Downward needs rate and a
> global shutter: optical flow is a velocity sensor, and a rolling-shutter
> 10 fps camera is the worst flow sensor of the two. The swap
> (`fwd_profile:=pi_forward_global_shutter`) buys a 210 Hz mono forward view
> and costs colour and the flow sensor. The forward camera's cost is paid in
> a dim pool: 10 fps, so the lock coasts across longer gaps. The ask that
> removes it is hardware, not software: a colour forward camera whose
> exposure the host can set, ideally global shutter and board-triggered
> (`upstream/pr-w`).

> **NOT REPRODUCED 2026-11-10.** On Kutum, raw `v4l2-ctl --stream-mmap` (no
> OpenCV, no ROS) gave the Fantech **14.97-15.06 fps** at MJPG 640×360,
> requested at 30 or 60, in auto exposure and in manual 5, 30 and 100 ms, with
> the controls set before or during streaming; re-checked once more before
> this note at **14.98**. The driver reports 30/1 back each time, so the
> reported rate is not evidence. The exposure controls are accepted and read
> back but inert: mean brightness **124.5-124.8** at every setting. The 30.18
> below is kept as the record of what was measured then, not as what the
> camera does. Whatever produced it (a different unit on that port, or a
> state of the camera we cannot set) is not known.
>
> What survives is the request: `fps 60` costs nothing when ignored and takes
> what a better unit offers, so the test pins the request, not a delivery.
> A forward camera that delivers more is the Sonix looking forward
> (`fwd_profile:=pi_forward_global_shutter fwd_device_path:=/dev/arati_cam_downward`, MJPG 640×360 @ 210 measured on
> the same unit downward), and in the end a board-triggered global-shutter
> sensor (`upstream/pr-w`).

**Bar: the forward camera must not be capped below its measured ceiling.**
`CAMERA_PROFILES['pi_forward']['fps'] >= 30`, pinned by
`test_camera_profiles.py::test_the_pi_profiles_carry_the_MEASURED_rate` and
`test_camera_profiles_yaml_matches_code.py`.

**What was wrong.** `config.py` said the Fantech is *"a flat 15.00 Hz in every
format… this is the CAMERA's ceiling… nothing in software will raise it"*, and
a test asserted 15 was "the MEASURED rate". The 15 was the config line itself;
each artefact defended the other.

**How it was measured.** Counting DISTINCT `header.stamp` values, not
`ros2 topic hz` — a topic rate cannot separate a real frame from a republished
one, which is precisely how a self-imposed cap reads as hardware.

| requested fps | true capture |
|---|---|
| 15 | 14.63 Hz |
| 30 | 28.03 Hz |
| 60 | **30.18 Hz** |
| 90 | 30.18 Hz |

Identity confirmed against the calibration's USB VID/PID and serial
(1d6c:0103, YGR80PU1200F23081120) — the Fantech answering, not the Sonix.

**The bar that justifies the change** is not frame rate but *staleness*: the
20 Hz vision loop decays its translational command by `sample.age_s`, so the
detection-to-detection gap is what it consumes.

| profile fps | mean gap | p95 | max |
|---|---|---|---|
| 15 | 68.1 ms | 69.3 ms | 71.5 ms |
| 60 | **33.3 ms** | 36.2 ms | **37.7 ms** |

Worst-case staleness halves and the tail stays tight — the higher rate
introduced no stalls. Cost: CPU idle 95.5 % → 89.3 %, memory unchanged
(683 vs 680 MB of 3983).

**End to end through bringup defaults:** image 5.00 → 29.93 Hz, detections
5.00 → 29.12 Hz, and `CameraInfo.k[0]` 0.0 → 425.61. The 5.00 Hz baseline was
the `forward` (Jetson) profile, which declares no `fourcc` and negotiates
YUYV.

**Superseded 2026-09-09 — that measurement was of the WRONG STACK.** `bringup`
included `vision.launch.py` (single camera, no calibration wired), so the
425.61 above is a generic focal, not this vehicle's. `bringup` now defaults to
`vision_stack:=pi`. Measured through the documented command
(`bringup.launch.py vision:=true`) on the Pi:

| | forward | downward |
|---|---|---|
| detections | **30.026 Hz** | **37.610 Hz** |
| calibration | `pi_forward_1280x720.json` fx **851.2** HFOV **73.9°** | `pi_downward_1280x720.json` fx **1027.9** HFOV **63.8°** |
| model | `gate_rescue_repair.hef` 640×640, 3 classes | `bin_fire_blood.hef` 640×640, 2 classes |
| `conf` | 0.15 | 0.15 |

`conf` through bringup was **0.30** before this — a CUDA-path number, double the
top of the bar in §1, on the one path operators are told to run. Both models are
resident at once and the chip logs `has taken the activation 20 times --
another detector is competing for the chip`: that is the 2-group SRAM ceiling,
still open.

> **CORRECTED 2026-09-17.** Not a ceiling: `detection/hailo.py:611-626` records three
> network groups (`yolov8n_seg` + `gate_rescue_repair` + `bin_fire_blood`) configuring
> together with no SRAM error (2026-09-11), and the earlier `SRAM_MEMORY_FULL` was
> configure-on-every-swap, a leak since fixed. The "activation 20 times" line is the
> two detectors TAKING TURNS on one chip (4.15 ms per swap), which is expected.
> Where the real ceiling is has still not been measured.

## Tool aim, and the Ruckig feasibility numbers (2026-09-10)

### The tool is not at the camera's optical centre

An align centres the target on the CAMERA axis; a tool acts along a PARALLEL
axis. **The miss equals the offset, at every range** -- it does not shrink as
the hull closes in.

| offset | angular err @1.0 m | @1.5 m | @2.5 m | miss at any range |
|---|---|---|---|---|
| 5 cm | 2.9° | 1.9° | 1.1° | **5 cm** |
| 10 cm | 5.7° | 3.8° | 2.3° | **10 cm** |
| 20 cm | 11.3° | 7.6° | 4.6° | **20 cm** |

A torpedo opening is r = 4.75 cm (small) / 7.0 cm (large), so a 10 cm offset
**always** misses. The correction is `du = fx*x/Z` -- **range-dependent, LARGE
up close**: 68.7 px at 1.5 m vs 128.7 px at 0.8 m for the same mount.

**Caution: Every tool in `tool_geometry.yaml` ships `unmeasured: true`, reading as
zero** = today's behaviour. The numbers do not exist in the repo. Measuring is
a tape-measure job: camera optical centre to tool bore centre, hull upright, mm.

### Ruckig on the ESP32 -- MEASURED, and it reverses "port Ruckig"

Built for `esp32doit-devkit-v1`, `-O2`, `gnu++17`:

| quantity | measured |
|---|---|
| Flash (marginal) | **+416,088 B (406 KiB)** |
| Static RAM | **+10,324 B** |
| allocations in `update()` | **0** over 999 ticks (instrumented `operator new`) |
| Hengla rev 14 baseline | 935,429 B = **29.7 %** of the 3 MB partition |
| with Ruckig | **43.0 %** -- it fits |

**Warning: But Ruckig is `double` and the Xtensa LX6 FPU is single-precision only.**
From `xtensa-esp32-elf-nm` on a hot-path object: the complete libgcc soft-double
set (`__adddf3 __subdf3 __muldf3 __divdf3 __eqdf2 __nedf2 __ltdf2 __ledf2
__gtdf2 __gedf2`) and **zero** `*sf*` hardware helpers. **The paper's 19.8 µs
for 7 DoF is a desktop number and does not transfer.**

**Bar: any on-board shaping must be `float`.** Recommended ArduPilot
`AP_Math/SCurve` instead (float, fixed 23-segment table, MCU-proven incl. an
ESP32 port). Not measured: on-target µs -- that needs a flashed board and ours
is flying the vehicle.

## The standoff feature and its validity bound (2026-09-10)

`_fill('area')` = `sqrt(w_frac*h_frac)` is **Corke & Hutchinson's sqrt(area)
Z-axis feature** (IEEE T-RA 17(4) 2001, p.512) -- already correct, now pinned.
Three reasons it is that and not raw area: scalar; **rotation invariant**
(decouples roll from Z); and it "has the dimension of length ... thus a similar
magnitude control gain" as the pixel features.

**Caution: Dropping the sqrt makes the feature ~1/Z^2 instead of ~1/Z** and squares the
loop gain across an approach -- calm at 3 m, unstable at 1 m.

**Bar (theirs, not ours): valid while the target normal is within ±35° of the
optical axis.** Past it the area under-reads and a one-sided forward term drives
CLOSER, past the standoff. Guarded by `standoff_max_tilt_deg` (0 = off).

**Warning:** Its fail direction is the OPPOSITE of `fire_max_tilt_deg`: **no pose =
unguarded**, not blocked. A pose needs lock_node + calibration + a committed
width, so "no pose" is the ordinary case and failing closed would disable
forward drive on every mission without one.

## The UPLINK bearing is a WATER bearing (2026-09-10)

`bearing.py` computed the ray angle inside the housing. A flat port refracts:
`sin(air) = n*sin(water)`. Measured on `pi_forward_1280x720.json`
(fx 851.2, cx 675.4):

| px from cx | air (was sent) | true water | error |
|---|---|---|---|
| 100 | 6.70° | 5.02° | **+1.68° (+33.4 %)** |
| 300 | 19.41° | 14.44° | **+4.97° (+34.5 %)** |
| 640 | 36.94° | 26.80° | **+10.14° (+37.8 %)** |

**Bar: ~33 % everywhere off-axis, not an edge effect** — near the axis
`sin x ~ x`, so it is the refractive index applied to the whole angular scale.
For scale, the same code already warns about the 2.5° linear approximation and
the 1.264° off-axis principal point.

* `n_medium = 1.0` is the **exact** identity (bench/air).
* angular **size refracts per EDGE then differences** — refracting the
  difference reintroduces the eccentricity error the edge form avoids.
* the index lives in `arati_vision.optics` and is passed IN;
  `arati_control` must not depend on `arati_vision`.

## The companion link and the board clock (2026-09-10)

**Link utilisation.** Read-only probe: open the port, send nothing, count bytes.
Hull idle, disarmed, nothing commanded.

| quantity | measured | bar |
|---|---|---|
| inbound bytes | 5969 B/s of 11520 (115200 8N1) | — |
| **inbound utilisation** | **51.8 %** at idle | this is why 0.6 exists |
| headroom | 5551 B/s ~= **93 LANDING_TARGET/s** | under what a 500 Hz consumer needs |
| at 1 Mbaud | same telemetry = 6.0 %; 74 B frame 6.4 ms -> 0.8 ms | firmware PR #17 |

**Caution: Baud is a TWO-SIDED constant.** Changing it on one side does not raise — the
port opens, the UART clocks in noise, every frame fails CRC, and the symptom is
`BAD_DATA` with no heartbeat. Host pins `SROT_BAUD` against the firmware's
`MAVLINK_BAUD` by parsing the header, failing in both directions
(`test_srot_protocol_drift.py`).

**Board vs host clock**, ATTITUDE at the pinned 50 Hz:

| clock | interval | sd | p2p |
|---|---|---|---|
| board (`time_boot_ms`) | 20.00 ms | **0.00 ms** | — |
| host arrival | 20.00 ms | **6.67 ms** | **35.12 ms** |

All of that jitter is transport. `ClockMap` fit on the vehicle:
`ready=True pairs=102 skew=-39ppm **resid=0.36 ms**`.

**Bar: any stream carrying a BOARD measurement is stamped on the board clock.**
`/arati/imu_rates` already was; `/arati/state` (yaw, depth) was not, and
`flow_node` differenced those arrival instants into a vertical speed. Both fixed.
A board sample older than **0.2 s** (10 periods at 50 Hz) is refused rather than
applied to a fresh message.

**Pi power.** `vcgencmd get_throttled` = **0x0** across a 12 h uptime spanning
dual-camera + Hailo load. The map's `0x50000` is stale. A clean reading is
**not a load test** — the thrusters were not drawing, and the sticky bits only
record what has already happened. Graded by `bringup_check` section L2.

## Flat-port refraction in the METRIC POSE path (2026-09-09)

`lock_node` fed raw pixels and the in-air `K` into `target_pose`. Ray-traced a
0.30 m square through 6 mm of acrylic (n_glass 1.49, n_water 1.333, d0 15 mm)
and solved for its range — the trace is not the model under test, so this cannot
pass by sharing the model's approximation.

| Z | air `K` (was shipped) | rectified (now) | bar |
|---|---|---|---|
| 0.5 m | 0.353 m (**−29.5 %**) | 0.506 m (+1.2 %) | on-axis error **< 3 %** |
| 1.0 m | 0.741 m (**−25.9 %**) | 1.005 m (+0.5 %) | — |
| 2.0 m | 1.497 m (**−25.1 %**) | 2.004 m (+0.2 %) | — |

Pixel error of the shipped "scale f by n" model vs the ray trace, downward
camera (`fx = 1027.9`):

| field | Z=0.3 m | Z=1.0 m | Z=2.0 m |
|---|---|---|---|
| 8.0° | −1.5 px | −0.0 px | +0.3 px |
| 16.0° | +0.4 | +3.7 | +4.4 |
| 23.9° | +10.2 | +15.9 | +17.2 |
| 31.9° (corner) | **+34.0** | **+43.8** | **+46.0** |

With the exact central map the corner residual falls to −14.2 / −4.4 / **−2.2 px**.
**~90 % of the error is the central Snell mapping, not port geometry**: d0 from
5 mm to 30 mm moves the corner by only ~4 px of ~46. That is the measured reason
Pinax's LUT is NOT ported — it buys the remaining non-central term, needs a
millimetre-accurate `d0` we have never measured, and assumes a fixed scene
distance (arXiv 2403.08640).

**Pairing bar:** rectified points MUST be solved with `f_ref = fx·n`, not `fx`.
Pairing them with the air `K` is a clean 1/n error — every range 25 % short,
plausible, unwarned. Guarded in `test_refraction_in_the_pose_path.py`.

## SAUVC constants — DERIVED FROM THE RULEBOOK, and two that are NOT measured (2026-09-09)

Rounds 5 and 6 added the first SAUVC missions. Most of their numbers are
**rulebook arithmetic**, not measurements, and they are listed here so nobody
later mistakes a derivation for a bar.

**Derived (safe to cite, with the derivation):**

| constant | value | derivation |
|---|---|---|
> **Warning: RE-DERIVED 2026-11-05.** The rulebook published 30 Oct 2026 moved the
> venue from the one-off 25 × 16 m pool to an olympic 50 × 25 m pool (floor
> 1.28 m for 1.8 m off the qualification wall, 2.0 m from 17.5 m; field
> dimensions ±5 %). Superseded values, kept on record: `SAUVC_MAX_DEPTH_M`
> −1.0 (1.2 m pool ends), `SAUVC_GATE_PASS_DEPTH_M` −0.85 (1.00 m gate on a
> ~1.49 m floor), `SAUVC_BLIND_TRANSIT_S` 45 (16 m). Venue file:
> `courses/sauvc_olympic.yaml`.

| constant | value | derivation |
|---|---|---|
| `SAUVC_MAX_DEPTH_M` | −1.35 m | shallowest main-arena floor ~1.66 m at its 10 m edge (where the Surfacing Square floats), 1.57 m less 5 %; 0.2 m clearance |
| `SAUVC_GATE_PASS_DEPTH_M` | −1.0 m | 1.50 m gate on the 2.0 m floor → opening ~0.4–1.9 m worst case; hull 0.17 m tall fits both sides; biased high because a gate touch is −2 (and no longer fails the task) and a bottom touch is −5 |
| `SAUVC_DRUM_HOVER_DEPTH_M` | −0.7 m | drum mouth now ~1.7 m down (0.30 m drum on the 2 m floor) → ~1.0 m above it. Unchanged from the old venue, where it was 0.2 m above the mouth's depth margin; lowering it waits on the downward camera's in-water footprint |
| `SAUVC_QUAL_PASS_DEPTH_M` | −0.5 m | qualification gate hangs ~1.00 m (0.95 m worst) from the surface; surfacing and a bar touch both FAIL, so centred: ~0.41 m to the surface, ~0.36 m to the bar |
| `SAUVC_QUAL_MAX_DEPTH_M` | −1.0 m | the lane is the pool's shallowest water: 1.28 m at the wall, 1.22 m less 5 %; 0.2 m clearance |
| `SAUVC_NAV_BUDGET_S` | 300 s | `(900 − RUN_TIME) × 0.03` → 18 bonus points at 300 s, more than the 15-point task. The bonus needs **two** tasks completed, and `sauvc_navigation.run()` surfaces and disarms, so navigation alone scores 20 with **no** bonus — the 18 becomes earnable only with the Round 7 combinator. Mission budgets currently sum to **255 s of 300**. |

**NOT measured — do not treat these as bars:**

1. **`SAUVC_BLIND_SPEED_MPS = 0.35`** and **`SAUVC_QUAL_STANDOFF_S = 8`**. The blind legs
   are distances since section 152 (`SAUVC_NAV_REACH_M = 14.0`, `SAUVC_QUAL_REACH_OUT_M = 11.2`,
   `SAUVC_QUAL_REACH_BACK_M = 4.9`) swum on the downward camera. Only a board that refuses
   measured legs swims them on a clock, at this assumed speed. **This hull's straight-line
   speed at gain 40 has never been timed.** Time a straight leg against a tape before
   trusting that.

2. **The DOWNWARD camera's in-water FOV.** Unknown, which is why
   `SAUVC_DRUM_DESCEND_FILL` ships at `0` (descent OFF) and a guard test fails if
   it is raised. A fill-to-depth map built on a guessed FOV dives an unknown
   distance toward a −5 bottom touch. The forward camera was measured
   (§ "Camera FOV measured + verified", 63.8° air / 46.7° water); the downward
   one was not, and they are different cameras.

**And one finding that closes a scoring question rather than opening it:**
`drum_red_pinger` (50 points) is identified **acoustically** — "RJE
International Pinger Model No. ULB-362B/45 kHz" — with **no visual marking in
the rulebook at all**. Our detector separates the class only because the
simulator paints a yellow emissive band on that model. No hydrophone is fitted,
so **every red drum is worth 10** and no mission may steer on that class;
`test_sauvc_target_acquisition.py` sweeps every SAUVC mission to enforce it.

## §28. Phase correlation DELETED — the low-texture regime does not exist on real water (2026-09-09)

`flow_math.phase_correlate_motion` (Fourier-Mellin, ~100 lines + a log-polar
helper) was built as the low-texture fallback for the bottom-camera DVL, on the
argument that Lucas-Kanade needs corners and a real floor stops providing them.
It had **zero callers and zero tests** and is now removed. The evidence is kept
here because the code carried it and the code is gone.

### Why it was already not shipped — its own bench, against LK

| case | LK err | LK pts | PHASE err | LK ms | PC ms |
|---|---|---|---|---|---|
| translation 8 px | 0.014 | 171 | 0.012 | 12.1 | 84.8 |
| translation 3 px | 0.008 | 175 | 0.013 | 11.1 | 79.1 |
| translation 0.5 px | 0.015 | 177 | 0.057 | 11.1 | 78.4 |
| trans 8 px + rot 2° | 0.019 | 165 | **6.029** | 11.8 | 82.1 |
| pure rotation 2° | 0.007 | 168 | **6.001** | 11.7 | 78.4 |
| blur+noise, trans 8 px | 0.011 | 182 | 0.021 | — | — |

Seven times slower, and **translational phase correlation has no rotation
term**, so 2° of yaw injects 6 px of phantom translation. The log-polar stage
recovers the rotation but does not correct the translation for it.

### The new number that closed it — REAL downward footage

Its docstring left one honest opening: *"a frame yielding under 8 corners cannot
support a 4-DOF fit, and this needs none. It should be reached for on evidence
of that regime, never on the assumption of it."* That evidence was never taken.
Taken now, against `heading_down_test_vid.mp4` — real downward camera, 640×480,
29.96 fps, **898 frame pairs** — through the shipped `detect_corners` +
`calcOpticalFlowPyrLK` (win 31) + `solve_planar_motion` path:

| quantity | min | p05 | median | max |
|---|---|---|---|---|
| corners detected | **185** | 192 | 192 | 192 |
| LK tracked | 184 | 190 | 192 | 192 |
| RANSAC inliers | 37 | 71 | 100 | 145 |

**Frames below the 8-corner threshold: 0 of 898 (0.00 %). Solver refusals:
0 of 898.** The worst frame in the clip carries 185 corners — 23× the
threshold, not marginal.

**Caution: Scope, stated so it is not overclaimed:** one clip, one environment, real
water but not a competition pool floor. If a venue floor is ever measured to
push `solve_planar_motion` into its `only N tracked points, need min_points`
refusal, that refusal is the trigger to reconsider — and the reconsideration
must start from the bench table above, which says the replacement is 7× slower
and breaks under rotation.

---

## Hailo segmentation decode (2026-09-11, vehicle, `yolov8n_seg` 640×640)

| quantity | measured | conditions | bar |
|---|---|---|---|
| chip inference | 6.28 ms | HAILO8, HailoRT 4.24, Single Context | — |
| host decode, boxes only | **0.93 ms** | 80 classes, no gating | — |
| host decode, boxes only | 0.62 ms | gated to 3 classes | — |
| host decode, with masks | **2.98 ms** | **6 detections**, 80 classes | — |
| end to end, with masks | **11.74 ms (85.2 Hz)** | 6 detections, incl. letterbox | ≥ 30 Hz |
| end to end, boxes only | **8.82 ms (113.3 Hz)** | 80 classes | ≥ 30 Hz |
| detection path, seg resident | **95.1 Hz** | vs 95.3 Hz seg-absent | no regression |
| letterbox into the bound buffer | **1.265 ms** | was 2.054 ms; 810×1080 source | — |

The last row lifts every Hailo backend, not just segmentation: the detection
path measured 85.4 Hz before it and 95.3 Hz after. The two end-to-end rows
above are the post-fix figures; pre-fix they were 77.1 and 103.5 Hz.

**Caution: Mask cost is LINEAR in detection count and the figures above are SIX
detections.** Measured on the same frame: 1 detection 10.2 ms end to end,
6 detections 12.5 ms, i.e. ≈0.45 ms per mask on this image. `max_det` defaults
to 100, so a cluttered scene costs proportionally more. Never quote 2.98 ms
without the count.

**Why these are so far below the earlier 31.5 ms:** the decode is done in the
quantised domain. The class head is already a probability (zp 0, scale 1/255)
and both the class threshold and the mask threshold commute with the affine
dequantisation, so the comparison is exact on raw bytes. Reasoning and
injection-verified tests: `detection/seg_decode.py`,
`test/test_seg_decode.py`, `.claude/context/perception/hailo-vision.md`.

**Retracted by this measurement:** "80 COCO classes cost 58× what 3 do, so the
seg model must be ours for CPU reasons." Gating buys 0.3 ms. The accuracy
argument for our own classes stands; the CPU one does not.

## Dense-field motion estimation (2026-09-11, vehicle, 300 pairs)

`heading_down_test_vid.mp4`, real downward camera, against the shipped
Shi-Tomasi + LK + `solve_planar_motion` RANSAC similarity fit on identical
frame pairs. Agreement with that path, not with ground truth.

| field + estimator | 2-D median error | wall cost / pair |
|---|---|---|
| Hailo mask prototype, 32-ch L2, phaseCorrelate | 1.034 px | 14.75 ms (6.28 on chip) |
| **plain grey at 160×160, phaseCorrelate** | 1.413 px | **1.551 ms** |
| reference: LK + RANSAC similarity | — | 11.89 ms |

**The prototype-as-free-descriptor hypothesis is disproved by its own
control**: 0.38 px better for 9.5× the wall time. Phase correlation is
TRANSLATION ONLY and this clip has median |image rotation| 0.270°, max 0.970°
— the rotation limitation is untested, not cleared. Do not treat the 1.551 ms
figure as a replacement for the similarity fit, which also returns yaw rate
and scale rate.

## Mask coefficients as an identity descriptor (2026-09-11, vehicle)

`yolov8n_seg` on the chip, INT8 coefficients. Ground truth from a known affine
warp of a real frame — a tracker cannot supply it, because a tracker's own
associations are what is under test. Rank-1 = does the true match score highest
among all same-class candidates.

**The primary evidence is the cosine gap**: within-object **0.93–0.98**
against across-object **0.65–0.82**, on every row.

| displacement | rank-1 IoU | rank-1 coefficients |
|---|---|---|
| 4–60 px | 1.00 | 1.00 |
| 120 px | 0.50 | **1.00** |
| 200 px | 0.50 | **1.00** |

**Caution:** With 2–4 same-class candidates per row, **chance is 0.50** — the same value
IoU scores when it fails. Read the rank-1 column as beating a coin flip, not a
strong baseline. The gap survives
+5° rotation, ×1.15 scale, ×0.85 exposure, noise and JPEG 70 — the control
that matters, because a pixel-identical translated copy matches trivially.

**Caution: n = 2–4 pairs per row, one scene, street imagery.** A demonstration that
the mechanism works, not a statistic, and the COCO head is not our head. The
gate on using it for association is one clip with two instances of the SAME
prop visible together for ≥100 frames.

## Flow front-end: three estimators against TRUTH (2026-09-11, vehicle)

Round 1 compared a cheap estimator against `solve_planar_motion` and measured
AGREEMENT, which cannot rank two estimates. Here a real downward frame is
warped by a KNOWN (dx, dy, θ, scale), so all three are scored against truth on
the same 25 frames per case.

Median error, worst case in the swept range (shift 30 px, rotate 15°, zoom ×1.20):

| estimator | translation | angle | scale | cost/pair, Pi | returns |
|---|---|---|---|---|---|
| **LK + RANSAC similarity (shipped)** | **0.006–0.40 px** | **0.002–0.05°** | **≤0.001** | 12.34 ms | dx dy yaw scale |
| Fourier-Mellin, grid 128 | 0.15–9.5 px | 0.02–2.1° | 0.001–0.04 | 16.87 ms | dx dy yaw scale |
| Fourier-Mellin, grid 256 | as above | as above | as above | 48.30 ms | dx dy yaw scale |
| grey 160×160 phase correlation | 0.4–0.8 px shift only; **10.5 px at 5°, 13.8 px at ×1.05** | — | — | 2.86 ms | dx dy only |

**Warning: Fourier-Mellin is BOTH slower and less accurate than what ships.** The
idea was that rotation and scale are a translation in the log-polar magnitude
spectrum, so one cheap estimator could replace the whole fit. It works — and
at 16.87 ms against 12.34 ms it costs more for 10–30× the error. **Closed.**

**Warning: RETRACTS round 1's side result.** That round reported grey-160 phase
correlation as agreeing with the flow fit "to ~1.4 px at 7.6× cheaper" and
framed it as a candidate front-end. Against truth the shipped fit is accurate
to **0.01 px**, so that 1.4 px was the phase correlation's OWN error, not a
mutual disagreement — and it returns no rotation and no scale, which is what
the flow node uses. It is ~40× less accurate, not comparably accurate.

**And the shipped estimator is vindicated**: sub-0.4 px and sub-0.05° through
15° of image rotation and 20 % of zoom, where both challengers fail.

**Warning: DO NOT QUOTE 0.006 px AS LK's ACCURACY.** `warpAffine` resamples the SAME
pixels that LK then tracks, so the correspondence is noise-free by
construction — no new content entering frame, no motion blur, no parallax off
a non-planar floor, no illumination change. That figure measures the absence
of independent noise in the test, not the error the estimator achieves on
consecutive real frames. The table RANKS the three and proves each stage
works; it does not give any of them a field accuracy.

**Caution:** Synthetic warps are the EASY case — no new content entering frame, no
illumination change, no motion blur, no parallax off a non-planar floor. Read
these as a RANKING and as proof that the rotation/scale stages work, not as
the error either estimator achieves on consecutive real frames.

### Method note: three of my own sign/axis bugs, each with a plausible table

Every one produced a full table of believable numbers rather than an error.
1. `getRotationMatrix2D(+a)` builds `[[c, s], [-s, c]]`, so the estimator's
   `atan2(M[1,0], M[0,0])` returns **−a**. Signature: the reported angle error
   was exactly 2× the command at every angle (2.0 at 1°, 10.0 at 5°, 30.0 at 15°).
2. `cv2.warpPolar` puts log-radius on **x** and angle on **y**; reading them
   swapped made Fourier-Mellin recover zero rotation and unit scale for every
   pair. Signature: sweeping the grid size 128→1024 left the error flat at
   exactly the commanded value — an estimator returning nothing, not one
   returning something imprecise.
3. `phaseCorrelate(a, b)` reports the shift taking **B onto A**. Signature:
   recovered scale was exactly 1/s (error 0.097 for a commanded 1.05).

## Do contours cost the pipeline anything? (2026-09-11, vehicle)

Live A/B through the real launch, `contours:=true` twice and `false` once:

| arm | detections rate | frame age at infer-start |
|---|---|---|
| contours on | 15.129 Hz / 15.091 Hz | 8.9 / 9.3 ms |
| contours off | 15.127 Hz | 8.6 ms |

The parameter works (0 contour topics when off) and nothing regressed.

**Caution: THAT A/B PROVES LESS THAN IT LOOKS.** All three arms sat at 15.09–15.13 Hz
because the bench camera caps there — a **66 ms** frame period against a
1.21 ms worst case. There was ~55 ms of slack, so the run could not have
detected a 50 ms cost, never mind a sub-millisecond one. It shows the switch
works and nothing broke; the in-process column below carries the verdict.

| detections | build | + message | % of 10.5 ms (one model) | % of 26.74 ms (two) |
|---|---|---|---|---|
| 1 box | 0.025 ms | 0.075 ms | 0.7 % | 0.3 % |
| 3 boxes | 0.071 ms | 0.185 ms | 1.8 % | 0.7 % |
| 1 mask | 0.103 ms | 0.171 ms | 1.6 % | 0.6 % |
| 3 masks | 0.297 ms | 0.464 ms | 4.4 % | 1.7 % |
| 8 masks | 0.779 ms | 1.210 ms | 11.5 % | **4.5 %** |

**Warning: Read the right budget.** 10.5 ms is the DETECTOR-ALONE frame. Masks only
exist when a segmentation model is loaded, and the merged two-model frame is
**26.74 ms** — so the mask rows should be read against that column. Quoting
11.5 % for eight masks is pessimistic by 2.5x.

`publish()` itself is 0.023 ms and a 3-mask message is 114 uint16 points.
`contours:=false` turns the topic off if an operator wants it gone.

## The mission launch ran BOTH detectors (2026-09-11, vehicle)

Live dual-detector run, `fwd_models:=gate_rescue_repair,yolov8n_seg`,
`fwd_active:=yolov8n_seg`, downward on `bin_fire_blood`:

```
[HAILO] yolov8n_seg.hef has taken the activation 20 times -- another detector
        is competing for the chip. Each swap costs ~4 ms
```

| configuration | rate |
|---|---|
| one resident model, steering one camera | 95.3 Hz |
| two models alternating | 37.5 Hz per pair |

**The cause was a launch argument contradicting its own description.**
`vision_pi.launch.py` — the launch `bringup.launch.py` includes for a mission —
declared `paused` with `default_value='false'` and a description reading
*"Start both detectors paused ... leaving BOTH live makes them compete for the
chip (~35 Hz each instead of ~98)."* Both halves were written in the same
commit (`ba44858`), so it was never a deliberate flip. `vision_dual.launch.py`
said `true` all along, and `test_camera_exclusivity.py` calls `paused:=false`
"a stray launch" — three files agreeing against the one that runs on the hull.

**Warning: AND THE DEFAULT COULD NOT SIMPLY BE FLIPPED**, which is the part worth
keeping. Every query — `detected()`, `wait_for()`, `where()`,
`where_offset()` — funnels through `_pump_detections`, and none of them reached
`_activate_camera`; only `use_camera` and the vision verbs did. So against a
launch that starts both paused, `while not arati.detected('gate')` polls a
detector that will never infer: an empty cache, forever, no error and no
timeout. The mission searches and never finds. Flipping the default alone would
have traded a 60 Hz loss for a mission that hangs.

Fixed at the query instead: `_pump_detections` activates the camera it reads on
the FIRST query only. A later query naming the OTHER camera must not switch —
a mission polling both would pay `_CAM_SWITCH_SETTLE_S` (1.5 s) every
iteration, and a query is not a statement about which camera the mission steers
on. `use_camera` still is.

Bar: `paused` defaults `true` on the three mission-path launches
(`vision_pi`, `vision_dual`, `bringup`) and `false` on the three operator
surfaces (`vision` single-camera, `mission_web` console, `video` replay).
`test_paused_default_is_one_truth.py` freezes that table and fails on a new
launch that declares `paused` without a stated reason. All three guards
injection-verified.

## The stack over the real frame archive (2026-09-11, vehicle, 200 frames)

Two sets of 100 real 640x480 frames (`~/hailo_bench/frames`, `~/hailo_bench/eval`).
**No control data**, so this is a census and a smoke test, not a score.

| | frames | eval |
|---|---|---|
| corners seeded (median) | 200 | 200 |
| tracks surviving LK (median) | 199 | 134 |
| robust flow, px/pair (median) | 5.87 | 15.05 |
| pairs below the 6-track floor | **0 / 99** | **0 / 99** |

**The flow front end would not have refused once on either set.** That matters
because it is the exact failure another team reported as their showstopper
(below). These are bench frames, not a pool floor -- the texture that
defeats optical flow is a repeating tile pattern under water, and this archive
does not contain one. The number says our front end is healthy on this
texture, not that it is healthy on the venue's.

Detection, same frames: `gate_rescue_repair` found **nothing in 200 frames**
and `yolov8n_seg` found 4 `person` at conf 0.21-0.28. The archive is
bench/calibration footage with no props in it, so the detector result is a
statement about the data. What it does prove is that the whole path runs on
real imagery: the 4 detections carried masks, and the contour stage produced
15-20 point polygons from them rather than box corners.

One number worth keeping: on real frames the **80-class segmentation model
infers FASTER than the 3-class detector** -- 6.9 ms median against 9.2 ms.
Consistent with the earlier retraction that class count is not the cost.

## Scouting: nemo_auv (2026-09-11) -- ADOPT NOTHING, KEEP THE FAILURES

`ishani-narwankar/nemo_auv`, a 10-week AUV waypoint-navigation project, read in
full because the headline is a capability we want.

**What actually runs is not waypoint navigation.** Depth hold, manual control
and waypoint navigation are each marked "coming soon" in the repository.
What exists is an ORB-SLAM2 port to ROS 2 Iron plus in-air and in-water camera
calibration files. Ask what runs before admiring what exists.

**Their three measured failures are the valuable part, and two are ours:**
* pool tiles are a repeating texture that obscures features;
* monocular SLAM needs a long initialisation in feature-sparse scenes;
* map generation fails in darker water.

They fixed it by **adding physical obstacles to the pool** -- available in
practice, never at a venue.

**Decision: do not adopt ORB-SLAM2, and this strengthens the standing "no
generic SLAM" line rather than challenging it.** A capable person spent ten
weeks and monocular SLAM did not reach waypoints underwater. BumblebeeAS, who
win, reach the same capability without SLAM at all: odometry plus a per-course
prior map, dead-reckoned to roughly where a prop should be, with perception
taking over at the end -- and they shipped plain waypoints past the slalom,
the task where perception was hardest.

Their one transferable practice: they calibrate in air AND in water
separately. We derive water from air analytically through Snell in `optics.py`,
which is cheaper and testable without a pool. Their empirical version is the
cross-check if we ever get a calibration session in water.

## The detector's floor, and where the standoff should be (2026-09-11, vehicle)

Shrink a frame with a real detection until the class drops out: an object at
scale s looks s times smaller, i.e. 1/s times further away. `yolov8n_seg` on
the Hailo-8 at conf 0.20, four real `person` detections:

| frame | full-scale box | smallest box still detected |
|---|---|---|
| e0005 | 10x16 px | **10.1 px** |
| e0016 | 10x15 px | **10.3 px** |
| e0069 | 9x12 px | **9.3 px** |
| e0072 | 11x16 px | **11.4 px** |

**It is a cliff, not a fade.** One scale step below, every one was gone, and
all four survivors sat at conf 0.21-0.28 against a 0.20 threshold. So ~10 px of
box width is the physical floor and detecting AT it is a coin toss, which is
why a standoff aims at 4x that.

**Caution:** Measured on `person` with a COCO model. Each competition model needs its own
run; the METHOD is the deliverable, not the constant.

**What it implies, and the second number is the surprise.** A prop of width `w`
makes a box of `f*w/Z` px, so at the measured in-water focal (741 px at 640
wide, derived from the 46.7 deg FOV and independently reported by `flow_node`):

| prop | width | pixel-limited range | standoff at 6 m visibility |
|---|---|---|---|
| gate | 3.000 m | 154 m | 6.00 m (water binds) |
| torpedo board | 0.600 m | 30.8 m | 6.00 m (water binds) |
| bin | 0.335 m | 17.2 m | 4.30 m (pixels bind) |
| slalom pipe | 0.033 m | **1.7 m** | 0.80 m (pixels bind) |

> **CORRECTED 2026-09-17 — the ranges above used the wrong focal.** They work out to
> f ≈ 514 px, the downward camera's AIR focal at 640 wide, not the 741 px the
> sentence claims. A flat port also has no single focal: the in-water focal is
> smallest at the image centre (`optics.RefractiveRectifier`), and the camera
> matters. Pixel-limited range at the 10 px floor, CENTRE of frame, 640 wide,
> from the committed calibrations (`fx·n·640/1280`):
>
> | prop | width | forward (567 px) | downward (685 px) |
> |---|---|---|---|
> | gate | 3.000 m | 170 m | 206 m |
> | torpedo board / drum | 0.600 m | 34.0 m | 41.1 m |
> | bin | 0.335 m | 19.0 m | 23.0 m |
> | slalom pipe | 0.033 m | **1.9 m** | 2.3 m |
> | SAUVC orange flare | 0.150 m | 8.5 m | 10.3 m |
> | golf ball on a bump flare | 0.043 m | 2.4 m | 2.9 m |
> | **SAUVC bump flare pole** | **0.016 m** | **0.91 m** | 1.10 m |
>
> The conclusions stand (slalom pipes are near-field; water binds for big props) and
> one is new: **a SAUVC bump-flare POLE is detectable only inside ~0.9 m** on the
> forward camera. The golf ball on top doubles that. Plan the Task 4 approach from
> course priors, not from a detection at range. The 10 px floor itself was measured
> on COCO `person` and must be re-run per competition model.

**Key point: A slalom pipe is detectable from 1.7 m and no further, whatever the water
does.** No prior map can put a hull "in detection range" of one from across the
pool: you arrive nearly on top of it or you do not see it at all. That is very
likely why the team that wins dead-reckons past the slalom rather than
perceiving their way through it, and it is a mission-design fact rather than a
tuning problem.

**Key point: And for anything large the detector is not what runs out first, the water
is.** A standoff chosen from optics alone parks a gate approach 38 m out. The
crossover between the two regimes is computable per prop: take the minimum
of the two, with a visibility figure that is NOT ours to assume. 6 m is an
optimistic competition-pool default; measure it at the venue. (The
`standoff_for` helper that computed this drove by distance, which the board
refuses, and was removed with it; the arithmetic above is the record.)

---

## SROT sensor health: the zeros that are not a reading (2026-09-11)

Measured on the hull over USB-C at 115200, after a bad boot, then again after
the operator power-cycled the board.

| field | bad boot | after power cycle |
|---|---|---|
| `SYS_STATUS.health` | `0x2408` | `0x240b` (gyro+accel set) |
| `ATTITUDE` roll/pitch/yaw | `0.0 / 0.0 / 0.0` | `0.015 / -0.277 / -2.949` rad |
| `ATTITUDE` rates | `0.0 / 0.0 / 0.0` | `0.004 / 0.359 / -0.123` rad/s |
| `SCALED_IMU2` accel | `0, 0, 0` mG | `-27, -179, 978` mG |
| `SCALED_IMU2` gyro | `0, 0, 0` mrad/s | `9, -11, -3` mrad/s |
| `MAGACC` / `COMP_SEEN` / `YAW_REF` | `0.0` / `0.0` / `0.0` | — |

**The bar: an accel magnitude of 0.995 g is a live sensor; exactly 0 is not.**
The firmware packs accel as `(s.lx + s.grx)` (`mav_stream.cpp:230`), so gravity
is included and a level hull at rest owes ~1000 mG on one axis. All-zero is
therefore detectable, and it is the only distinguishing feature — `0.0 rad` of
yaw is a perfectly legal heading.

`0x2408` clears `MAV_SYS_STATUS_SENSOR_3D_GYRO` (0x01) and `..._3D_ACCEL`
(0x02) while `present` (`0x80203c0b`) sets both, so **the board reported the
fault correctly on a field nothing read**, and kept streaming ATTITUDE at
10 Hz and SCALED_IMU2 at 50 Hz regardless.

Gate shipped on our side: `SrotFC._ahrs_healthy()` — tri-state, exactly like
`_baro_healthy()`, so a firmware revision that never sets the bits still
passes. `get_attitude()` returns NaN yaw/roll/pitch with **depth intact** (the
Bar30 is independent and is usually fine); `get_angular_rates()` and
`get_imu()` return `None`. The consumer half is in
`_effective_yaw_deg`, which used to pass NaN straight through on srot because
that backend has no second AHRS to fall back to.

Requested upstream as `upstream/pr-x-sensor-health-and-time.md`, filed as
[srot-control-board#76](https://github.com/RakibulIslam1/srot-control-board/issues/76).

### Inertial data we had been discarding

`SCALED_IMU2` arrives at 50 Hz and this stack read exactly one field off it —
`temperature`, for the water-temp readout. Six axes of accel and gyro were
decoded by pymavlink and thrown away every frame. Same shape as the ESC-RPM
finding. Now published as `sensor_msgs/Imu` on `/arati/imu`, stamped through
the same `ClockMap` mapping as `/arati/imu_rates` (the board's ATTITUDE
interval has sd 0.00 ms against 6.67 ms of host arrival jitter).

## The invariant filter on the vehicle, stationary rig (2026-09-11)

Manager + `localization_node` on the Pi against the live SROT board, hull on
the table, ~95 s per run. No thrusters, no water.

| configuration | horizontal position | rejects | lockout breaks |
|---|---|---|---|
| companion propagates its own attitude | **7.1e6 m** in 35 s | — | — |
| board attitude consumed, filter starts at identity | 0.42 / 0.75 m | 345 | 1 |
| board attitude consumed, first sample ADOPTED | **0.04 / 0.02 m** | 8 | 0 |

Final run: `imu=2924 att=2924 zupt=58 depth=1540 gaps=0`, yaw held at
**−168.3°** matching the board, `/arati/imu` at **50.001 Hz** (sd 0.44 ms).

**The bar: a stationary hull must stay under 5 cm.** Each row is one change.

**Warning: AND THE CONTROL, WHICH OVERTURNS THE OBVIOUS READING OF THE TABLE.** The
same 95 s run with `zupt:=false`, everything else identical:

| | horizontal position after 95 s | rejects |
|---|---|---|
| `zupt:=false` (control) | **635.77 / 289.92 m** | 342 |
| `zupt:=true` (treatment) | **0.07 / 0.04 m** | 7 |

So **4 cm is ZUPT's number, not the propagation's.** The filter was never
shown to dead-reckon well; it was shown to hold still when something told it
it was still. Stated plainly because the three-row table above reads like a
filter-quality result and is not one.

Why it must be so, rather than being a defect: with only attitude and depth,
HORIZONTAL VELOCITY IS COMPLETELY UNOBSERVED. Depth constrains z, attitude
constrains R, and nothing at all constrains vx/vy -- so accelerometer bias and
attitude residual integrate twice, without bound. That is textbook unaided
INS behaviour on a MEMS sensor, and 635 m in 95 s is the right order.

The consequence for the vehicle: **the filter requires a velocity channel to
be meaningful, and has exactly two** -- downward optical flow in water, ZUPT
when the hull is still and flow is absent. Neither is optional. A run with the
downward camera unable to see the floor and the hull moving has NO velocity
aiding, and the position output must not be trusted; the `flow=` counter in
the `[LOCAL]` line is how an operator sees that.

**Bar30 noise, measured the same session:** n=617 over 28 s, mean 1.1977 m,
**sd 0.0164 m**, p2p 0.0620 m. `depth_sigma` defaults to 0.02, which is just
conservative of the measured sd -- correct direction. The ~0.2 % gated
rejection rate is consistent with a 99th-percentile gate, not a mis-set
parameter.

* **Row 1 → 2.** An unaided inertial attitude error grows through the gravity
  coupling, the accelerometer's gravity component leaks into horizontal
  acceleration, and the depth update's gain pumps it into x and y. The board
  fuses the same quantity at 500 Hz to under 0.01 °/min. Propagating it again
  on the companion is strictly worse, and the divergence is the proof.
* **Row 2 → 3.** Starting at identity against a hull at −168.3° is a large
  standing innovation: 345 gated rejections, one lockout break, and ~0.9 m of
  position laid down during the transient. That error is PERMANENT until a
  position fix arrives, because nothing else observes horizontal position. An
  estimator with no prior should adopt its first measurement.

ZUPT fired 58 times in 95 s with flow absent. Stillness is measured from the
gyro and the peak-to-peak of specific force, never from mission intent — a
hull station-keeping against a current is commanded still and is not.

**Caution: But the IMU test alone also passes a hull cruising at constant velocity**
(issue #25, 2026-10-02): heading held, no acceleration, |a| = g — and flow
drops out mid-transit. Since then the thruster demand is a **veto**: the ZUPT
needs it known and centred (the board's own `CENTRE_EPS` 0.005) for
max(1 s, 3 τ). Unknown vetoes too — on srot it is unknown exactly while the
board runs a move. A disarmed board now reports its demand as a known (0, 0),
so the bench run above (disarmed, demand streaming) keeps its ZUPT. The 3 τ
is a chosen settle, not a measurement.

**Caution: `pkill -f auv_manager` matches nothing**; the executable is `start`. An
orphaned manager held `/dev/ttyUSB0` and kept publishing the pre-attitude
message format, so new code read as broken while never having run. Same family
as the orphaned trackers: `ros2 run`'s child outlives its parent.

## Sun caustics on the floor: flow tracks the waves (2026-09-15, real archive)

**Harness:** REAL caustics (RoboSub 2025 downward `robosub/clips/octagon/octagon_1.mp4`,
58-62 s, a plain-concrete crop, normalised by a 25 px blur) multiplied over three REAL
floors (`final_run/bin.mkv`, `octagon_Bottom.mkv`, `Salom_red.mkv`) moved by a KNOWN
13.4 px baseline (B = 6 frames). 27 pairs per row, the production `detect_corners` + LK +
`robust_flow`.

| floor | raw | erode 3 | erode 5 | erode 7 | no caustics |
|---|---|---|---|---|---|
| tiles | 11.19 px | 2.40 | 0.18 | **0.09** | 0.000 |
| octagon mat | 1.01 | 0.22 | 0.14 | **0.11** | 0.000 |
| slalom floor | 13.31 | 12.82 | 12.86 | 12.47 | 0.000 |
| plain (synthetic) | 13.13 | 13.48 | 13.07 | 14.10 | refuses |

**Zero refusals in every caustic row.** Shipped: grey erosion 7x7, applied per anchor only
when the frame is caustic. **NOT fixed:** a floor with no dark texture of its own (slalom,
plain) still reports the waves. Patch NCC after erosion separated those on the composites
(0.41-0.42 bad vs 0.52-0.61 good) but real caustic clips read 0.87-0.96, so there is no
real-data threshold yet. **Refusal added the same day (real data, provisional):** median NCC of
the tracked 15x15 patches after erosion, on the SAME RoboSub sun frames (`octagon_1.mp4`,
B = 2 and 6): plain-concrete region p50 0.53-0.58, max **0.646**; lane-tile region p10 0.797;
whole sun frames (4 segments, props or lanes in view) min **0.774**; whole shaded frames min
0.950. Refuse below **0.71**, in sun only. One clip carries the plain side of the gap.
Composites read lower (0.41 bad / 0.52-0.61 good) and were NOT used to set it; a refused good
fix costs a measurement, and an accepted bad one costs a position.

**Detector:** top-hat(9x9) mean / frame mean, one frame every 5 s:
caustic-free (Mirpur indoor x3, final_run x5) max **0.051**; RoboSub downward in sun
min **0.090**, up to 0.21. Threshold **0.07** (replaced on 2026-12-23: it read sensor noise as sun, §145). RoboSub FORWARD clips read 0.04-0.06, so
the threshold is for the downward camera only. Cost 1.24 ms (dev) and 4.73 ms (Pi) per 640x480,
once per anchor.
**Rejected:** grey opening (5 or 9 px) is worse than erosion at full strength (6.93 / 3.62 px on
tiles), because opening restores the dark gaps between filaments. Black-hat energy rose
with caustics too, so it cannot flag a textureless floor.

---

## 10. The actuation chain — measured on the board, and `VISION_YAW_MIN_PCT` is the WRONG MODEL

**Measured 2026-09-22.** Board armed, STABILIZE, **nothing attached to any ESC**,
`MANUAL_CONTROL` held at 20 Hz on one axis at a time, per-motor result read off
the RP2350's own USB console — the only place the board's `out` exists today.
Raw: `workbench/data/mixer_ladder.json`, `workbench/data/mixer_armed.json`.

### The bars

| bar | value | where it is used |
|---|---|---|
| **smallest commandable output** | **15 % of full scale** (`MOT_SPIN_MIN`) | `actuation_model.min_fraction()` |
| output at the smallest demand tried (0.02) | **18.1 %** of 999 | the floor is real, not extrapolated |
| chain model error vs the board | **0.30 %** worst (3 counts of 999), at saturation; **< 1 count** elsewhere | `actuation_model.demand_to_fraction` |
| mixer entries, all horizontal axes | **exactly ±1** | confirms the 41 % surge/sway overstatement |
| `MOT_THST_EXPO` / `MOT_SPIN_MIN` / `PILOT_EXPO` | 0.65 / 0.15 / 0.30, read live | the model's defaults |

### What it retracts

**Warning: `VISION_YAW_MIN_PCT = 5.0` is not an under-measured constant. It is the wrong
shape.** It exists to push a demand across an assumed ESC deadband. There is no
deadband: `mixer.cpp:127` lifts every non-zero demand into `[spin_min, 1]` on
purpose, so output cannot go *below* 15 % at all. A 5 % demand does not produce
5 % of anything — it produces about 22 %.

**No host-side gain fixes this**, which also explains a null result already in
§6: `vision.range_gain_floor` was measured to do nothing and disabled. It could
not have worked — the quantisation is downstream of every gain we own. §6's
conclusion stands; this is the mechanism behind it.

### What it does NOT give

**Caution: No newtons.** Every number here is a DShot command fraction. `k_n_per_rpm2`
still has no value, so nothing here converts to force, and no column of that
matrix is a thrust. The *physical* stiction floor — where a real motor starts
turning — is a different measurement and still needs a motor ([`BENCH` B-2](workbench/BENCH.md)).

### The trap that produced a confident wrong answer first

**Bidirectional DShot is two half-bands, not a signed range around 1048.** 48–1047
and 1048–2047 each count upward from their own floor. Decoded as a deviation from
1048, a 0.02 demand reads −819 on M1 when the truth is −181 — and the heave row
grows a 3 % imbalance that does not exist. Guarded by `test_dshot_decode.py`,
which includes a test that fails if the decoder ever regresses to the midpoint
reading.

### Method note — how the attitude loop was removed

Driving a single axis is not enough: in STABILIZE the vertical group is always
holding trim (M6 sat at +190 and M7 at −811 in *every* horizontal row).
Differencing the **+demand and −demand** runs cancels any constant the controller
was holding and leaves the demand response alone. Without that step the matrix
looks asymmetric and unreadable.

This is a **truth test, not an agreement test**: the model was transcribed from
the firmware source (`srot-control-board`, `mixer.cpp` + `task_control_loop.cpp`)
and then compared against the board. Agreement to under one count means the
transcription is right; comparing the model against itself would have proved only
that the arithmetic is self-consistent.

---

## 11. Hailo-8 throughput — the models we actually fly

**Measured 2026-09-22**, `hailortcli benchmark`, Pi 5 + Hailo-8, all inputs
640×640×3. Raw: `workbench/data/hailo_bench_20260922.txt`.

| model | classes | FPS (hw_only) | latency (hw) |
|---|---|---|---|
| `bin_fire_blood` | 2 | **98.45** | 8.308 ms |
| `sauvc_sim` | 11 | **98.36** | 8.315 ms |
| `gate_rescue_repair` | 3 | **97.92** | 8.340 ms |
| `yolov11n` stock | 80 | 92.53 | 7.794 ms |
| `yolov11s` stock | 80 | 42.65 | 19.727 ms |

**Caution: No end-to-end ladder is claimed from this.** `hw_only` excludes host pre- and
post-processing; the 80.9 Hz standalone and 53.9 Hz through-the-graph numbers
elsewhere in this tree were measured in another session on an unrecorded model
and harness. Chaining them into "the graph costs 45 % of the chip" would compare
three measurements of different quantities — the same fault that disqualified the
`yolov8s` figure below. **That attribution is OWED**, and it needs one run
measuring silicon, standalone and in-graph on a single model in a single session.

Class count buys throughput (80 → 3 is +5.8 %, via NMS output bandwidth);
backbone size dominates (n → s halves it). Our three models clustering within
0.5 % is **not** a pipeline ceiling — `yolov11s` demonstrates the silicon scales
with model cost.

**Warning: Discarded:** `yolov8s.hef` reported 466 FPS at the same input and output
shapes as `yolov11s` at 42.65. Not physically consistent; the artifact is suspect
and the number is used nowhere.

---

## 11. The closed-loop bench — the plant, and what `MOT_SPIN_MIN` really costs

**Built 2026-09-23.** `tools/bench/control_bench/plant.py` + `flight.py`. Until now the
bench was OPEN LOOP — stick in, DShot out, no feedback — so it could say what the
board commands and nothing about what the vehicle then does.

```
stabilize / acro   FIRMWARE, compiled from the checkout   attitude -> torque
  -> allocator     OURS (geometric_allocation)            torque  -> 5 demands
  -> oneToDshot    FIRMWARE, per thruster                 demand  -> DShot
  -> plant         Fossen 6-DOF                           force   -> motion
  -> gyro + AHRS                                          motion  -> back in
```

**Warning: The firmware mixer is deliberately NOT in that chain.** `mixer.cpp` allocates
for `vectored_6dof` — eight T200s at 45° — and the CAD hull has five orthogonal
thrusters. Pushing one through the other simulates a vehicle that does not exist.
`stabilize`/`acro` (attitude error → torque, no geometry) and `oneToDshot` (one
demand → one DShot value) are hull-INDEPENDENT and stay real firmware; the mixer
is the one hull-specific piece and the one we replace. That substitution is also
the measurement that turns [ask K](upstream/pr-k-the-mixer-is-for-a-different-hull.md)
from an argument into a number.

### 11.1 What the plant is validated against

**Caution: Nothing in the plant is validated against the vehicle, because the vehicle has
never been wet.** It is validated against the exact analytic properties the
equations of motion are *required* to have:

| property | why it is exact |
|---|---|
| `νᵀ C(ν) ν == 0` | `C` is skew-symmetric: Coriolis moves energy between axes, never creates it |
| terminal speed `= √(F/q)` | constant force against quadratic drag, closed form, mass-independent |
| roll period `= 2π√(I/(BG·W))` | small-angle restoring pendulum |
| undamped principal-axis spin is held | Euler's equations |

**Key point: And one that rehearses a pool day.** `test_free_decay_recovers_the_drag_we_put
_in` runs the planned Round 4a experiment against a plant whose drag we *chose*,
and checks the fit returns it (to 1 %). If the procedure cannot recover a known
answer on a noiseless plant it will not recover an unknown one in a pool — and it
would return a plausible number while failing.

### 11.2 The frame seam, and the runaway it caused

The allocator reads `hull_geometry.yaml` and therefore works in the **CAD frame**;
the plant is **Fossen** (x fwd, y stbd, z DOWN). The map `body = (cad.y, cad.x,
-cad.z)` is a proper rotation (det +1), so moments follow forces and **exactly two
axes negate: heave and yaw.**

The first wiring missed it. Yaw feedback became positive and the hull ran to
**−1988° in six seconds.** A runaway was the *lucky* outcome — at a lower gain
the same sign error gives slow convergence that looks like a tuning problem, and
costs a pool day. The conversion is now a named function with a test;
injection-verified, its removal fails 7 tests.

### 11.3 What `MOT_SPIN_MIN` costs in closed loop — and a correction to our own ask

Yaw hold, live board gains, CAD hull, `MOT_SPIN_MIN` inside the loop. Steady state,
last 2 s of a 10 s hold, peak-to-peak:

| commanded step | quantised (the vehicle) | ideal (no floor) |
|---|---|---|
| 30° | 0.1055° | 0.0043° |
| 10° | 0.1051° | 0.0001° |
| 3° | 0.1051° | 0.0001° |
| 1° | 0.1052° | 0.0000° |
| 0.5° | 0.1050° | 0.0000° |

The floor cannot be held at zero, so the hold hunts. **The amplitude is constant —
independent of step size.**

**Robustness, swept across every unmeasured term:**

| term | effect on the limit cycle |
|---|---|
| drag, `Cd` 0.15/0.80 → 0.30/1.20 | **Key point: none, to 1e-6.** The cycle lives near zero velocity where quadratic damping vanishes. The plant's *largest* unknown does not touch this result |
| thrust 8→40 N, mass 8→13.6 kg | **Caution: 0.0022° … 0.1520°, a 70× spread** |

So the honest number is an **order of magnitude — a tenth of a degree — not a
measurement.** Quoting three significant figures off this bench would be wrong.

**On rev 20 (4ec820c, 2026-12-10) the same flight measures 0.0026° with the
quantiser (0.129° on rev 16, 34ffecd); which change in revs 17 to 20 removed the hunt
is not identified.** `test_the_spin_min_floor_no_longer_makes_the_yaw_hold_hunt`
holds it.

**Warning: AND IT PARTLY REFUTES OUR OWN UPSTREAM ARGUMENT.** [Ask I](upstream/pr-i-spin-min-relay.md)
and [ask M](upstream/pr-m-thruster-requirements-from-control.md) both lean on
`MOT_SPIN_MIN` hurting precision alignment. At ~0.1° peak-to-peak that is **3.5 mm
at 2 m range**, far below the pixel tolerances the vision servo works to. The
floor's real cost is **not** steady-state pointing jitter — it is the **16.22 %
lurch** when a small correction finally crosses the gate, and the 4.06:1 usable
yaw range. The asks should argue the lurch, and a test carries this correction so
it is not quietly forgotten.

---

## 12. Round 5 — INDI measured against the tuned cascade, and NOT CHOSEN

**Measured 2026-09-23** on the closed-loop bench. The plan's falsifier was explicit:
*"INDI must win on the bench before it is ever proposed for the board. If it cannot beat a
well-tuned PID on our own plant, it does not fly — and that is a publishable result either
way."* **It does not fly.**

Both controllers tuned on the nominal plant, then the plant changed and **nothing retuned**:

| plant change | cascade settle / burst dev | INDI settle / burst dev |
|---|---|---|
| nominal | 0.480 s / 0.394° | 0.364 s / 1.423° |
| drag ×3 | 0.498 / 0.393 | 0.372 / 1.423 |
| drag ×0.3 | 0.466 / 0.394 | 0.364 / 1.423 |
| mass ×1.6 | 0.432 / 0.390 | 0.392 / 0.680 |
| drag ×3 + mass ×1.6 | 0.492 / 0.389 | 0.400 / 0.680 |
| **drag ×0.3 + mass ×0.6** | 0.470 / 0.394 | **Warning: NEVER** / 2.506 |

**Where INDI wins:** the clean step. ~24 % faster settling (0.364 vs 0.480) and a 2.4×
smaller limit cycle. It is also barely affected by the `MOT_SPIN_MIN` quantiser (0.366
quantised vs 0.364 ideal) where the cascade degrades 0.370 → 0.480.

**Where it loses, and why that decides it:**

1. **Warning: Disturbance rejection is 3.6× worse** (1.423° vs 0.394°) — the *opposite* of the
   quadrotor result that motivated trying it (7× lower gust deviation).
2. **Warning: It destabilises when the inertia estimate is wrong.** At mass ×0.6 — controller `I`
   1.7× too large — it never settles. The cascade is fine at every corner, moving 21 %
   end to end across a 10× drag and 2.7× mass swing.
3. **Its headline advantage does not pay here.** INDI needs no drag model; neither does the
   cascade on this vehicle, because §11's Round 3a result showed the yaw axis is
   **rate-limited**, not drag-limited. Swing drag 10× and the cascade moves < 7 %. An
   advantage over a problem we do not have is not an advantage.

### 12.1 The blocker was misidentified, and that is the durable finding

The plan listed INDI's third prerequisite as *"increments the actuator can express — blocked
on PR I; the 15.8 % floor means there is no such thing as a small increment."* **Measured,
that is not the binding constraint** — INDI is *more* tolerant of the quantiser than the
cascade is.

The real prerequisite is the `I` in `τ = τ_applied + I(ω̇_des − ω̇_meas)`. Ours is a
**uniform-body guess**, and a real hull is a shell with its battery placed deliberately.
**INDI is blocked on inertia identification (Round 4a free-decay), not on actuator
resolution.**

### 12.2 Two INDI design rules this bench discovered by breaking them

- **Warning: Never point an incremental law at an unactuated axis.** Run INDI on roll — which this
  hull cannot actuate, B being rank 5 of 6 — and the increment winds to its clamp because no
  acceleration is ever coming, then Euler coupling drags yaw off target. A cascade survives
  the same mistake because its output is a bounded PID the allocator simply refuses.
- **Warning: Limit the increment to ACHIEVABLE torque, not ±1.** The allocator delivers 0.35 in yaw;
  clamping at 1.0 lets the increment run 3× past anything the hull can do.

### 12.3 What would reopen this

Honest limits: this is a from-scratch INDI, swept over `k_rate` and filter cutoff but not
exhaustively; the plant has no sensor noise, which would punish INDI's differentiated-gyro
acceleration estimate *harder* than the cascade; and the comparison is attitude-only.
**Round 4a's free-decay inertia measurement is the thing that would change the answer** — and
it is worth running anyway, because §12's failure mode is specifically an inertia error.

---

## 13. Live-board checks, 2026-09-23 — a reported catastrophe RETRACTED, and two IMU traps

Run with the board on USB and the Pi + Hailo up, while the operator was away.

### 13.1 The parameter capture has not drifted

All **37 of 37** parameters re-read off the board and compared against
`workbench/data/board_params_20260923.json`: **every value identical**, live
`GAIN` still 1.0. So §11 and §12's bench results keep their footing — the
capture they were computed against is still what the vehicle runs.

### 13.2 Two traps that produced a false catastrophe

A script was written to feed the board's own `SCALED_IMU2` straight into the
filter. It reported a position of **2.8 × 10¹⁵ m** and the observability gate
flipping **110 times in 30 s**. Both were the script's fault, and both are easy
to repeat:

| trap | what actually happens |
|---|---|
| **the accel is in SENSOR axes** | `SrotFC._accel_in_vehicle_frame` rotates it 180° about x=y before anyone should use it. At rest the raw message reads `zacc = +989.8 mG`, while the filter expects `-GRAVITY`. Fed raw, the filter **falls upward** — exactly what `RIEKF.predict`'s docstring warns about |
| **`SCALED_IMU2` defaults to 10.1 Hz** | the documented 50.05 Hz is a rate the MANAGER requests (`auv_manager_node.py:127`, `SET_MESSAGE_INTERVAL`). Without the manager running, the board sends its own default |

**Key point: Neither is a defect, and the chatter was a symptom of the first.** Reproduced
on the bench: with the correct accel, ZUPT at 50/20/10/5 Hz gives **zero** gate
flips; with the sign inverted it flips. The 110 flips were the inverted sign
compounding on real noise.

**Caution: The lesson is about method, not about the filter.** A bespoke MAVLink script
that bypasses `SrotFC` bypasses every frame convention the stack has established,
and it will produce numbers that look like findings. Read the IMU through
`/arati/imu` with the manager running, or through `SrotFC.imu()` — not off the
wire.

### 13.3 Still open

The observability gate (B-56) remains validated **only against synthetic noise**.
Validating it properly needs the manager and localization node running together
so the rate and frame are the stack's own. That is a bring-up task, not a script.

**Caution: It could latch shut** (issue #28, 2026-10-02). It summed all three velocity
variances, but only depth observes z and depth was refused while the gate was
shut, so after a long enough flow dropout (120 s from a settled filter) it never
reopened. It now gates on the **horizontal** pair only. Bench, 30 s, 1 m launch
error, before → after: no-flow 4.935 → 4.935 m, fix 0.50 / 0.01 m 0.201 / 0.003
→ 0.199 / 0.003 m, healthy 0.1015 → 0.1015 m. **Applying depth uncoupled while
shut** (`update_position`'s rule) was tried and **diverges: 1.4e14 m** on the
no-flow run with either gate — the dropped coupling survives in P.

**The board's attitude at rest (issue #36, 2026-10-02).** SROT board on the
bench, disarmed for the whole run (`base_mode` 81), `ATTITUDE` read directly
at 50 Hz for 600.0 s, 29 953 samples, no reboot:

| | drift | p2p | Allan dev, tau 0.1 / 1 / 10 / 60 / 120 s |
|---|---|---|---|
| yaw | **0.001 deg in 10 min** | 0.043 deg | 0.0011 / 0.0018 / 0.0011 / 0.0011 / 0.0008 deg |
| roll | — | 0.091 deg | 0.0026 / 0.0077 / 0.0057 / 0.0047 / 0.0029 deg |
| pitch | — | 0.078 deg | 0.0022 / 0.0059 / 0.0032 / 0.0031 / 0.0019 deg |

**Caution: This does NOT size the attitude update's sigma, and must not be quoted as
if it did.** At rest the BNO's own stillness handling holds heading; the 0.5 deg
per-sample sigma is two orders above this noise either way. #36's defect is a
CORRELATED error -- a magnetic disturbance, an unlocked yaw reference, error
built up under motion -- counted as 50 independent samples a second. None of
that exists on a still bench. Sizing it needs the board MOVING against a
reference: a turntable or an optical heading truth, then the pool.

**Camera <-> gyro time offset `td`, on the vehicle's own hardware (2026-10-03).**
Pi 5, the downward Microdia global-shutter camera taped to the SROT board, the
manager running (ClockMap ready, residual 0.12 ms, board clock -555 ppm), the
rig twisted by hand about the optical axis, 62 s per run. `tools/bench/td_measure.py`
correlates the node's planar-fit image yaw against all three gyro axes; its
`--self-test` recovers injected offsets of +23 / -11 / +4 ms to within 0.3 ms
and refuses a steady turn. Image yaw matched **gyro z, sign -**, peak 0.86-0.95.

| run | whole-run td | 15 s windows | spread |
|---|---|---|---|
| A, auto exposure | **-10.37 ms** | -10.08 / -11.18 / -9.08 / -10.55 | 2.10 ms |
| B, auto exposure | **-11.86 ms** | -13.44 / -9.49 / -8.40 / -10.39 | 5.04 ms |
| C, exposure LOCKED 10 ms | **-11.57 ms** | -12.44 / -11.58 / -9.91 / -13.41 | 3.49 ms |

**Caution: NOT MEASURED by the bar written before the run** (every 15 s window
within 2.0 ms), and the bar is not moved after the fact. What the data does
say: (1) locking exposure did NOT shrink the scatter -- the auto-exposure
hypothesis is falsified; (2) the scatter falls as 1/sqrt(window): sd 1.83 /
1.63 / 1.27 / 0.84 ms at 7.5 / 15 / 30 / 60 s, sd*sqrt(W) flat at 1.3-1.8 --
estimator noise around a CONSTANT offset, not a drifting one. Best estimate
**td = -11.3 ms, sd 0.84 ms over three 60 s runs**. To clear a 2 ms bar per
window, a window needs roughly a minute of motion, not 15 s.

**Key point: The sign is physical evidence.** td < 0 means the scene in a frame appears
~11 ms AFTER its stamp. A camera cannot record ahead, so it is the GYRO path
that is late: the board's ATTITUDE rates (BNO fusion) are stamped after the
motion they describe. The flow node estimates td online and stays inside its
150 ms bound, so it absorbs this; anything else that pairs ATTITUDE rates with
camera frames must too.

**Covariance consistency, by Monte Carlo (issue #26, 2026-10-02).** 400 noisy
propagations of a hull 10 m from the origin at 0.5 m/s, scored against the TRUE
right-invariant error; a consistent filter's mean NEES is the state dimension,
9. Rotating only the two diagonal noise blocks: **9.94 / 64.1 / 379** at
σ_a 0.1 / 0.01 / 0.003. Mapping the noise through the adjoint Ad_X: **8.99 /
9.47 / 12.7**. The traces matched either way — the correlations did not. Bench
B-56 numbers unchanged (healthy 0.1015 → 0.1022 m).

---

## 14. "The Hailo is running our models at a fifth of its capability" — RETRACTED the same hour

**Claimed, then refuted, both on 2026-09-23.** Kept in full because the way it
was wrong is more useful than the claim was.

### 14.1 What was claimed

`hailortcli benchmark`, batch 1 flag, all models 640×640×3:

| model | FPS (hw_only) | contexts |
|---|---|---|
| `sauvc_sim` — ours | 97.79 | 3 |
| `grr_lowth` — ours | 98.07 | 3 |
| `yolov8s` — stock | **477.85** | 1 |

Six of our models compile to **3 contexts**; both stock models are **single
context**. Multi-context means the network does not fit on-chip in one pass, so
weights swap three times per inference. Ours is *smaller* (7.1 MB against
11.3 MB) and needs *more* passes. The conclusion drawn was a **4.9× throughput
opportunity** in the compilation step.

### 14.2 Why it is wrong

Run end to end — frame → letterbox → chip → NMS decode → boxes, batch 1:

| model | contexts | infer | **loop** |
|---|---|---|---|
| `sauvc_sim` — ours | **3** | 9.48 ms | **97.47 Hz** |
| `yolov8s` — stock | **1** | 9.22 ms | **99.73 Hz** |

**Identical.** The 4.9× exists only in `hw_only` mode, which keeps many frames
in flight. At batch 1 both are dominated by the **PCIe round trip, ~9.3 ms**, and
the multi-context penalty is invisible because the host is waiting on the round
trip anyway.

**Caution: `hw_only` FPS is not a rate a vehicle can have**, and the bench script's own
docstring says so: *"Batch 1 because a live AUV cannot batch; batching is exactly
how the published figures flatter this chip."* It was read after the claim was
written.

### 14.3 What actually survives, measured end to end at batch 1

| model | loop | Hz | |
|---|---|---|---|
| `yolov8n` — stock | 7.99 ms | **125.14** | **Key point:** 28 % faster than ours |
| `yolov8s` — stock | 10.03 ms | 99.73 | |
| `grr_lowth` — **ours** | 10.20 ms | 98.01 | |
| `sauvc_sim` — **ours** | 10.26 ms | 97.47 | |
| `yolov11n` — stock | 12.11 ms | 82.61 | |
| `yolov11s` — stock | 23.49 ms | **42.57** | **Warning:** below the graph's current rate |

**1. The ROS graph is the lever, not the model.** Ours run at ~98 Hz standalone
against **53.9 Hz through the ROS graph** — the graph costs **45 %**, and that
dwarfs anything model choice offers.

**2. A yolov8n-class model would buy ~28 %** (125 vs 98 Hz), and that is a real
accuracy trade rather than free throughput. It is the only model-side lever worth
discussing.

**3. yolov11 is refuted, and this part was right for the right reason.**
`yolov11s` measures **42.57 Hz end to end** — *below* the 53.9 Hz the graph
already achieves — so it would cap the pipeline in hardware beneath where it runs
today. `yolov11n` at 82.61 Hz is also slower than what we fly.

### 14.4 THE RETRACTION IS ITSELF RETRACTED — §14.1 was right

**Measured again, 2026-09-23, through HailoRT's modern `create_infer_model` API
instead of the older `InferVStreams` path `e2e.py` uses:**

| model | contexts | sync (1 in flight) | **async (8 in flight)** | gain |
|---|---|---|---|---|
| `yolov8n` — stock | **1** | 153.31 Hz | **419.68 Hz** | **2.74×** |
| `yolov8s` — stock | **1** | 112.72 Hz | **479.60 Hz** | **4.25×** |
| `sauvc_sim` — ours | **3** | 98.44 Hz | 98.44 Hz | **1.00×** |
| `grr_lowth` — ours | **3** | 98.21 Hz | 98.21 Hz | **1.00×** |
| `yolov11n` | **3** | 91.16 Hz | 92.78 Hz | 1.02× |
| `yolov11s` | **3** | 43.02 Hz | 43.02 Hz | 1.00× |

**Key point: The correlation with context count is perfect.** Single-context models
pipeline 2.7–4.3×; every multi-context model is flat at 1.00×. That is the
mechanism: a multi-context network must swap weights between contexts, so it
serialises and there is nothing to overlap. A single-context network keeps its
weights resident, so the host round trip overlaps with compute.

**Why §14.2 got it wrong.** `e2e.py` uses `InferVStreams`, which adds ~7 ms of
host-side overhead — it reported `yolov8s` "infer 9.22 ms" for a model the chip
runs in **2.09 ms**. That overhead is the same for every model, so it flattened
them all to ~98 Hz and looked exactly like a shared PCIe bound. It was not.

**So the standing conclusion is §14.1's: our models are multi-context and that is
a real 4.3× penalty in chip time** — 10.16 ms against yolov8n's 2.38 ms.

### 14.5 And the value is LATENCY and HEADROOM, not frame rate

We do not need 480 Hz detection — the camera tops out at 210 Hz and the control
loop wants ~50. What single-context compilation actually buys:

| | today | single-context + async |
|---|---|---|
| chip time per frame | 10.16 ms | ~2.4 ms |
| **freed Hailo time** | — | **~7.8 ms per frame** |

1. **Photon-to-decision drops by ~7.8 ms**, which is the number the control loop
   feels.
2. **Key point: ~7.8 ms of free chip time per frame is room for a SECOND network** — an
   XFeat, a depth model, a flow network — on the same accelerator. That is the
   difference between "we have one detector" and "we have a perception stack".

**Caution: Still not attempted.** The lever is the compilation step, and whether our
network *can* be made single-context depends on its architecture — but `yolov8s`
is larger, has 80 classes, and is single-context on this same chip.

### 14.6 The method lesson

Three corrections in one session, and the third corrected the second.

§13's IMU catastrophe came from bypassing `SrotFC` and its frame conventions.
§14.2 then over-corrected: it read `hw_only` FPS as unreachable, when the real
problem was that the *measuring tool* (`InferVStreams`) added 7 ms and hid the
difference.

**Key point: The lesson is not "distrust benchmarks" — it is that a measurement is only
as good as the API path it went through.** `hw_only` was flattering because it
batches; `e2e.py` was flattening because its API is slow. Neither described the
chip. The one that did was the API the production code would actually use.

---

## 15. The depth loop, closed for the first time

**2026-09-23.** CLAUDE.md's largest standing unknown is *"the depth loop has
never run closed"* — every `SROT_MOVE` primitive closes it, including a plain
`move_forward`, and an in-air move proves nothing because at ~0 m the target and
the measurement agree. The board's own `depth_control.cpp` now runs against the
Fossen plant. **Not water, but the first time the code has run with feedback.**

### 15.1 The sign convention flips at the MAVLink boundary

Three attempts flew the hull to **+20 m** before this was found:

| where | convention |
|---|---|
| **inside the firmware** | depth is **POSITIVE metres DOWN** — `s_target` is clamped `>= 0`, and `SURFACE` sets it to `0` |
| over `VFR_HUD` | **negative** below the surface |
| Fossen / the plant | z positive **down**; `Plant.depth_m` flips it to the outward convention |

So a caller of `depth::update` must pass **positive-down**, while everything it
reads off the wire is negative-down. Passing the outward convention inward makes
every sub-surface target unreachable and drives the hull straight up.

**Key point:** The firmware's own comment corroborates the output sense three independent
ways — `THRUSTER_MAP.md`'s axis table, `DEPTH_LOST_ASCENT` applied positive, and
MANUAL passing the pilot's throttle through — and records that this exact sign
was inverted once before.

### 15.2 It closes, and the integrator earns its keep

| target | final | steady error |
|---|---|---|
| 0.5 m | 0.517 m | 17 mm |
| 1.5 m | 1.517 m | 17 mm |
| 3.0 m | 3.016 m | 16 mm |

**Key point: `DEPTH_I` rejects net buoyancy completely.** A real hull is never exactly
neutral; at **±2 N** of standing force the loop still settles at **1.500 m, error
0.000 m**.

### 15.3 THE MISSION NUMBER: overshoot is a fixed DISTANCE, not a percentage

| target | overshoot | peak descent |
|---|---|---|
| 0.5 m | 0.202 m | 0.42 m/s |
| 1.0 m | **0.307 m** | 0.53 m/s |
| 2.0 m | **0.307 m** | 0.65 m/s |
| 5.0 m | **0.307 m** | 0.68 m/s |

The hull accelerates to a drag-limited descent and then needs a fixed distance to
stop, so a 5 m step overshoots exactly as far as a 1 m one. The 0.5 m case
undershoots that because it never reaches terminal descent.

**Across the whole unmeasured band** — drag `Cd` 0.80–1.20, thrust 8–40 N, mass
8–13.6 kg, 18 corners — the overshoot is **0.263 … 0.391 m**, a 1.5× spread.

> **Warning: Leave at least 0.4 m of clearance below any commanded depth**, and the
> same above it when rising. A `set_depth` that lands 0.3 m from the floor will
> touch it.
>
> **Key point: rev 17 doubled this, and 3c44008 restored it.** On 4ec820c (rev 20,
> 2026-12-10) a 2 m step overshot **0.649 m**: rev 17 bounded the integral's
> contribution and the depth loop's limit of 1.0 was not rescaled
> (srot-control-board#154). Bisected 2026-12-14: every commit before 3c44008 gives
> 0.649 m, every commit from it 0.306 m. Re-measured on 4c8fd61: 0.183 m at 0.5 m,
> 0.305–0.306 m at 1, 1.5, 2, 3 and 5 m, and 0.275–0.362 m over the drag and mass
> corners (Cd 0.80/1.20 × 8.0/13.6 kg; thrust is not a parameter of this run).
>
> **Caution: these are STEP targets**, which the vehicle sees only on entering
> DEPTH_HOLD. An AUTO `set_depth` ramps the target at `MOVE_DEPTH_RATE` (0.2 m/s), a
> different path; its numbers are section 15.6.

**Caution:** Settling to ±0.05 m takes **7.5 s at 0.5 m and 11–16 s at 1.5–5 m.** A mission
that commands a depth and immediately acts on it is acting during the overshoot.

### 15.4 A forward move does NOT disturb the depth hold

The scenario CLAUDE.md warns about directly: `SROT_MOVE` enters AUTO and **every**
primitive there closes the depth loop, including a plain `move_forward`. Held at
2.0 m, then surge applied at t = 20 s:

| surge demand | depth error | peak pitch |
|---|---|---|
| 0.00 | 0.0250 m | 0.000° |
| 0.10 | 0.0250 m | 0.845° |
| 0.35 | 0.0250 m | 0.911° |
| 0.50 | 0.0250 m | 0.970° |

**Depth error is unchanged from the stationary case at every surge tried, and
pitch stays under 1°.**

**Caution: And the allocator's parasitic-pitch compensation is NOT why.** *(Retracted
2026-10-02, issue #9: the 8.1 mm was the A2212's bounding box, pulled by its
bracket; the prop hub is at +0.12 mm, so on the real geometry there is almost
nothing to compensate. The finding below stands for an off-axis thruster.)* The
run modelled the axial unit 8.1 mm off the centreline, so pure surge also pitched; the geometric
allocator answers by firing the vertical pair at ∓0.0078. Run with that
compensation deliberately removed — the axial demand passed straight through —
the result is **identical**: 0.0250 m and 0.906°. The attitude cascade and the
depth PID absorb it either way.

**Key point:** So the open-loop compensation is correct and worth almost nothing here. **The
closed loops dominate**, which is the more useful thing to know: do not spend
effort on feed-forward corrections the feedback already handles.

**Warning: This says nothing about the shipped firmware.** The run uses our geometric
allocator on the CAD hull. `mixer.cpp` allocates for eight T200s at 45° and would
distribute a surge command completely differently — so *"a forward move holds
depth"* is established for the hull in CAD and the allocator in
[ask K](upstream/pr-k-the-mixer-is-for-a-different-hull.md), and is **untested for
the frame the board actually mixes for.**

### 15.6 The vehicle's path, the thrust curve, and the gains that win everywhere

**2026-12-14, firmware 4c8fd61.** Sections 15.3 and 15.4 drive a STEP target with no Bar30
stamps. The vehicle never runs that path: the Bar30 task stamps every sample (21 Hz, 60 ms
worst gap, measured on the board for srot-control-board#164), which selects the pressure-rate
derivative, and an AUTO `set_depth` ramps the target at `MOVE_DEPTH_RATE` (0.2 m/s).
`test_depth_loop.dive_auto` runs that path, one process per run, because once stamped
`depth::update` never takes the other branch again.

Scored over 60 cases (goals 0.5, 1, 2, 3, 5 m; Cd 0.80/1.20; 8.0/13.6 kg; net buoyancy
−2/0/+2 N), 60 s each, Bar30 noise 2 mm, in two thrust models: the bench's own (DShot
fraction drives a linear plant, so `MOT_THST_EXPO` 0.65 and `MOT_SPIN_MIN` 0.15 become the
nonlinearity) and a linear one (the board's compensation matches the thruster). Worst
overshoot, AUTO ramp / step:

| gains P / I / D | ESC curve, no lag | ESC curve, 0.3 s lag | linear, no lag | linear, 0.3 s lag |
|---|---|---|---|---|
| shipped 0.5 / 0.1 / 0.01 | 0.104 / 0.409 m | 0.493 / 0.612 m | 0.455 / 0.564 m | 0.541 / 0.658 m |
| 2.0 / 0.1 / 1.0 | 0.036 / 0.042 m | 0.172 / 0.177 m | 0.146 / 0.144 m | 0.182 / 0.210 m |

**Key point: 2.0 / 0.1 / 1.0 beats the shipped gains in every model and both paths**, and
settles on every run where the shipped gains settle on few. No gain set stays under 0.05 m
in every model, because the answer turns on two things nobody has measured.

**Warning: with the ESC curve and a 0.3 s thruster lag every gain set limit-cycles** (about
±7 cm, period ~6 s at 2 m). Making thrust linear removes it (0.15 m to 0.007 m
peak-to-peak); noise, sample delay and the integral do not. So the real thrust curve
against `MOT_THST_EXPO` / `MOT_SPIN_MIN`, and the real thruster lag, decide whether the
vehicle hunts. Measure both before tuning further.

A firmware variant that damps the rate ERROR (pressure rate minus the target's own rate)
and holds the integral while the target moves took the linear AUTO worst case from 0.146
to 0.115 m and did not remove the limit cycle: not worth a firmware change before water.

### 15.5 What this is not

The plant's drag is a guess, buoyancy is modelled as a constant force, and there
are no currents or thermoclines. **These are statements about the CONTROL CODE
with feedback, not about the vehicle in water.** Round 4a replaces the drag; the
overshoot number should be re-measured then, and confirmed on the first pool day
with a depth well clear of the floor.

---

## 16. `DEPTH_LOST_ASCENT` — the escape, and the ballast limit it implies

**2026-09-23, on the closed-loop bench.** When the Bar30 goes unhealthy the board
abandons the depth PID and pushes an open-loop `DEPTH_LOST_ASCENT = 0.35` heave
(`config.h:621`, applied at `task_control_loop.cpp:219`). **This failure is live
on the bench right now** — `bringup_check` reports the Bar30 unhealthy.

**Key point: And `config.h:647` independently confirms §15.1's sign finding**, in its own
words: `#define FS_SURFACE_DEPTH_M 0.25f // m — "at the surface" (positive-down)`.

### 16.1 It works, and the rate is reasonable

From 3.0 m to the `FS_SURFACE_DEPTH_M` threshold of 0.25 m:

| net buoyancy | time to surface | ascent rate |
|---|---|---|
| neutral | 5.66 s | 0.524 m/s |
| 5 N buoyant | 4.97 s | 0.597 m/s |
| 5 N heavy | 6.76 s | 0.439 m/s |
| 15 N heavy | 17.57 s | 0.169 m/s |
| **25 N heavy** | **Warning: never** | — |

### 16.2 THE BALLAST LIMIT, and it is a simple law

Bisected on the maximum negative buoyancy the escape can still overcome:

| thruster max | escape limit | as mass | of a 10.2 kg hull |
|---|---|---|---|
| 8 N | 6.5 N | 0.67 kgf | 6.5 % |
| 20 N | 16.6 N | 1.69 kgf | 16.5 % |
| 40 N | 33.3 N | 3.40 kgf | 33.2 % |

**The limit is ≈ 83 % of one thruster's maximum thrust**, across the whole range —
so it is a property of the `0.35` command and the thrust curve, not of the hull.

> **Warning: With 20 N thrusters the vehicle can escape a depth-sensor failure while up
> to ~1.7 kgf heavy. Beyond that it cannot surface and will sit on the bottom
> with its thrusters running.**

### 16.3 The two failures are correlated, which is the part that matters

A flood that kills the Bar30 is also what makes the hull heavy. **1.7 kgf is
1.7 L of water inside the pressure vessel** — not an implausible ingress for a
hull this size. So the margin is not against a random mis-ballast, it is against
the *specific* failure that triggers the escape in the first place.

Two consequences worth acting on:

1. **Key point: This is a third argument for thruster sizing**, alongside
   [ask M §2.1](upstream/pr-m-thruster-requirements-from-control.md) (resolution)
   and §6.1 (cruise throttle). Escape margin scales **linearly** with thruster
   thrust: 8 N buys 0.67 kgf of margin, 40 N buys 3.40 kgf. It is not a
   performance number, it is a **recovery** number.
2. **`DEPTH_LOST_ASCENT = 0.35` is not the maximum.** At 1.0 the margin would be
   far larger. Whether 0.35 is deliberately conservative — to avoid breaching
   hard, or to leave authority for attitude — is a question for the firmware
   team, and worth asking before a pool day rather than after an incident.

### 16.4 What this is not

Plant drag is a guess, so the ascent *rate* carries that uncertainty. The
**limit** is a force balance — thrust against buoyancy — and depends on drag only
weakly, which is why it is quoted and the rate is not. Neither is a substitute for
the float test in [Round 4a §2.1](platform/pool-day-round-4a.md), which measures
the vehicle's actual net buoyancy — the very number this margin is consumed by.

---

## 17. The camera chain, measured end to end — and "the ROS graph costs 45 %" RETRACTED

**2026-09-23**, Sonix global-shutter USB camera on the vehicle, Hailo-8 live.

### 17.1 What the camera can actually do

| mode | raw `v4l2-ctl` | **our `V4L2MailboxCamera`** | OpenCV `webcam` |
|---|---|---|---|
| 640×360 MJPG @210 | — | **211.0 Hz** | 118 Hz |
| 640×400 MJPG @210 | 204.98 Hz | — | 118 Hz |
| 1280×720 MJPG @120 | 118.99 Hz | **120.4 Hz** | 60.3 Hz |

**Key point: Our own mailbox class gets the full rate.** That is the path both vehicle
profiles use (`source: 'v4l2'`), so the flight path is not losing frames.

**Caution: YUYV is not an option**: 10 fps at 720p against MJPG's 120. The
`config.py` note that "MJPG is not a preference, it is 6×" is confirmed.

### 17.2 But the OpenCV fallback halves the rate, and the cause is one line

`cameras/webcam.py:87` sets `CAP_PROP_BUFFERSIZE = 1` with the comment
*"avoid stale frames"*. Measured, same camera, same mode:

| | bufs = 1 | bufs = 4 |
|---|---|---|
| 640×400 @210 | 117.2 Hz | **209.9 Hz** |
| 1280×720 @120 | 59.8 Hz | **119.8 Hz** |

**A 1.8–2.0× loss.** And it is not MJPG decode — `read()` (which decodes)
matches `grab()`-only (which does not) at 4 buffers, and CPU sits at 22 % of one
core.

**Caution:** `v4l2_mailbox.py` already says *"BUFFER COUNT IS NOT A LEVER"*, and that is
**not a contradiction**: it measured **staleness** (flat across 2–8 buffers) at a
62.5 Hz camera mode. This measures **throughput**, at 120–210 Hz. Both hold. The
pump fixes staleness; the buffer count decides whether frames arrive at all.

**Warning: The risk is the fallback path.** `_build_v4l2` falls back to `webcam` when
the device is not a real V4L2 node — and a vehicle camera that fell back would
run at **half rate, silently**, since nothing downstream checks the achieved
frame rate against the profile's request.

### 17.3 RETRACTED: "the ROS graph costs 45 %"

§14.3 concluded the ROS graph was the lever, from ~98 Hz standalone against a
recorded 53.9 Hz through the graph. **Measured with a real ROS node, real camera,
real Hailo, publishing a real `Detection2DArray` on the real topic:**

| | rate |
|---|---|
| Hailo standalone, from files | 97.47 Hz |
| **real ROS node + real camera** | **94.11 Hz** (p95 10.75 ms) |

**The graph costs 3.4 %, not 45 %.** A correctly-written node keeps essentially
all of the chip. So if our own detector delivers 53.9 Hz, the loss is **in our
node**, not in ROS — which is a completely different and much more tractable
problem. The 53.9 Hz figure needs re-measuring against the current code before
anything is built on it.

### 17.4 And a number in `config.py` that deserves a second look

`pi_forward` records *"fps 60 → image 30.03 Hz, detections 27.11 Hz"* and reads
it as *"the request saturates at the ceiling"* — i.e. that 30 Hz **is** the
camera's limit. That is exactly the 2:1 pattern measured above.

**Caution: It may still be correct**: `pi_forward` is a different unit from the Sonix
(the note says the forward camera "is indifferent to" format), and only the
Sonix is connected. **But it should be re-checked with `v4l2-ctl --stream-mmap`
before 30 Hz is accepted as that camera's ceiling**, because the same reading has
now been wrong once.

---

## 18. DINOv2 on the Pi, finally measured — 3 seconds per frame

**2026-09-23.** Every DINO verdict in the SOTA sweep was an estimate, and one
dossier flagged why that was avoidable: **`depth_anything_v2_small.onnx` has been
sitting in our own tree** (`arati_vision/depth/models/`), it **is** a DINOv2
ViT-S/14 encoder, and **nobody had ever timed it.**

`onnxruntime`, CPU provider, 518×518 input, median of 8 after 3 warm-ups:

| threads | median | rate |
|---|---|---|
| 1 | **5263.6 ms** | 0.19 Hz |
| 4 | **3064.4 ms** | **0.33 Hz** |

**Warning: Three seconds per inference.** For scale, our detector does 640×640 on the
Hailo in **10.16 ms** — DINOv2 ViT-S on this CPU is **~300× slower**, against a
control loop that ticks at 50 Hz.

**Key point: This is not "DINO is marginal on edge hardware". It is closed**, and it is
now closed by a measurement on our own hardware with our own runtime rather than
by reading Jetson figures. Any future proposal involving a ViT-S-class backbone
on the Pi CPU starts from 3 s/frame.

**Caution: What it does NOT close**: the Hailo route. The dossier's separate evidence
there is the Hailo zoo's own table — `vit_small` 309 FPS against `resnet50`
1372 at batch 8, a **4.4× attention penalty on the same silicon**, and those are
PCIe ×4 batch-8 numbers we cannot have. Different argument, same verdict.

---

## 19. Feature front-ends priced on OUR hardware — the incumbent wins on speed

**2026-09-23**, Pi 5, live camera frames at 640×360 grey, `cv2.setNumThreads(1)`,
median of 20 after a warm-up.

| front-end | median | rate | keypoints |
|---|---|---|---|
| ROOT-SIFT (`nfeatures=1000`) | 103.66 ms | **9.6 Hz** | 446 |
| ORB (`nfeatures=1000`) | 10.08 ms | 99.2 Hz | 735 |
| **Shi-Tomasi — what our LK uses** | **6.79 ms** | **147.4 Hz** | 483 |
| *XFeat, for reference* | *33.1 ms @ 320×240* | *30.2 Hz* | — |

**Key point: The incumbent is 15× faster than ROOT-SIFT and 1.5× faster than ORB**, while
returning a comparable keypoint count — consistent with §28's 165–185 tracked
points on real footage. **ROOT-SIFT at 9.6 Hz is below the 50 Hz consumer**, so
it is not a candidate on this vehicle whatever its accuracy.

**Caution: Every published feature timing needs repricing before it is quoted here.**
The XFeat paper's CPU figure is an i5-1135G7 at VGA, and this Pi measures
**2.4–4× slower than it** on the same graph.

### 19.1 The accuracy control, finally run — the murky clips are NOT easy

**2026-09-23.** The reason to bench ROOT-SIFT was never speed. It was a
**control**: if the literature's best classical underwater front-end also scores
4/4 on our murky archive clips, then XFeat's 4/4 says *the clips are easy*, not
that XFeat is special. That is a truth test rather than an agreement test, and
until today it was owed — the archive clips had been reported absent from both
the dev box and the vehicle.

They are present. `tools/studies/feature_murky_control.py`, same protocol as §8:
reference at 40 % of the clip, frame-to-reference at +1/3/5/8 s, `USAC_MAGSAC`
at `RANSAC_PX = 3.0`, a pass needing 15 inliers, mutual-nearest-neighbour
matching to mirror the anchor's own matcher, RootSIFT normalisation
(L1 then sqrt).

#### The fingerprint, because the XFeat column cannot be regenerated here

`xfeat.onnx` is not on this box, so ROOT-SIFT is being compared against a
**recorded** column. That only counts if the frames match, so ORB was run first
on the same extracted frames and had to reproduce its recorded reference
keypoint counts. Those counts — **71** and **7** — sit far below any `nfeatures`
cap, so they depend on the pixels and nothing else:

| clip | ORB ref kp, recorded | ORB ref kp, today |
|---|---|---|
| Mirpur torpedo | 71 | **71** |
| Mirpur torpedo_1 | 7 | **7** |
| Mirpur gate | 111 | **111** |

**Exact on all three murky clips.** Same frames, confirmed.

#### The result

| clip | XFeat (recorded) | **ROOT-SIFT** | ROOT-SIFT ref kp | inliers @ +1/3/5/8 s |
|---|---|---|---|---|
| Mirpur torpedo | 4/4 | **0/4** | 66 | 10, 0, 8, 0 |
| Mirpur torpedo_1 | 4/4 | **0/4** | **3** | 0, 0, 0, 0 |
| Mirpur gate | 4/4 | **2/4** | 51 | 21, 6, 25, 5 |

**Key point: The control fails to reproduce XFeat's score, so XFeat's win is real.** On
the murkiest clip ROOT-SIFT finds **three keypoints in an entire 640×480 frame**
— fewer than ORB's seven. The 4/4 is not the clips being easy; it is a property
of the descriptor, and the published *ROOT-SIFT > SIFT > ORB* underwater ranking
does not carry to this water.

**Caution: It also does not rescue ROOT-SIFT on speed**, which was already settled at
9.6 Hz against a 50 Hz consumer. Nothing about the shipped anchor changes. What
changes is what we are entitled to claim: previously "XFeat beats ORB", now
"XFeat beats the best classical underwater front-end on our own turbid frames".

#### And the XFeat column, regenerated rather than quoted

The comparison above rests on a **recorded** XFeat column. On 2026-09-24 that column was
re-measured on the same frames, through the shipped `anchor/xfeat_onnx.py` at the shipping
320×240, `top_k` 1024, so what is scored is what the vehicle runs:

| clip | +1 s | +3 s | +5 s | **+8 s** | today | recorded |
|---|---|---|---|---|---|---|
| Mirpur torpedo | 189 | 65 | 134 | **24** | 4/4 | 4/4 |
| Mirpur torpedo_1 | 69 | 43 | 51 | **12** | **3/4** | **Caution:** 4/4 |
| Mirpur gate | 195 | 36 | 237 | **31** | 4/4 | 4/4 |
| octagon | 182 | 115 | 73 | **18** | 4/4 | **Caution:** 3/4 |
| torpedo (clear) | 355 | 199 | 121 | **88** | 4/4 | 4/4 |

**Caution: `torpedo_1` is 3/4, not the recorded 4/4** — its +8 s frame carries **12 inliers against the
15-inlier bar**. The margin on the murkiest clip is thinner than the stored table implies, and
that is now the number of record. `octagon` moves the other way, 3/4 → 4/4.

**Key point: The stronger finding is the shape of the rows, not the pass counts.** Every clip's minimum
is its **+8 s** column, and the worst case falls **189 → 24** on `torpedo`. A reference does not
fail suddenly; it decays with elapsed time, and at 8 s it is close to worthless.

**Warning: That was a defect in `lock_node.py` — the single-reference snap the checkpoint bank later replaced — and this is its measurement.** The anchor reference
is snapped once — the guard is literally `not self._anchor.has_reference` — and is never
refreshed while a reference exists. The decay above is what that costs. It is not an XFeat
limitation: the same frames, matched against a *fresh* reference, are the +1 s column.

#### Two rows that did NOT fingerprint, and are therefore not comparable

The `octagon` and clear-control `torpedo` rows read 4096 and 2152 ORB reference
keypoints today against 1205 and 1260 recorded. Nine candidate octagon/torpedo
clips and seventeen other archive clips were fingerprinted and **none** returns
1205 or 1260, so the original run used a source or a setting that is not
recoverable. Their ROOT-SIFT scores today are 2/4 and 4/4, **recorded but not
compared** — a number that looks like an answer and is not.

Both rows are outside the question anyway: §19.1 asks about the *murky* clips,
and those three fingerprint exactly.

---

## 20. How big can the checkpoint bank get? Measured, not assumed

**2026-09-24.** `CheckpointBank` shipped a capacity of **5**, ported from a
prototype gallery (`dino_idea_v12.py:463`) rather than measured. The operator
asked the right question — why five? — and the honest answer needed two numbers:
what a larger bank costs, and whether a larger bank can be *searched*.

### 20.1 Cost: the limit is the match, and it is linear

`tools/studies/bank_scaling_bench.py`, dev box, top_k 1024, 64-D, 2 threads, median of 7.
Each reference is one 1024×1024×64 similarity matrix plus a mutual-NN pass.

| bank | looped | batched | **shortlist(5)** | descriptors |
|---|---|---|---|---|
| 1 | 14.4 ms | 10.1 ms | 10.8 ms | 0.3 MB |
| 5 | 56.8 ms | 27.6 ms | 55.8 ms | 1.3 MB |
| 10 | 122.9 ms | 82.7 ms | **43.0 ms** | 2.6 MB |
| 20 | 231.9 ms | 164.6 ms | **44.1 ms** | 5.2 MB |
| 50 | 509.8 ms | 345.1 ms | **49.1 ms** | 13.1 MB |
| 100 | 853.2 ms | 582.4 ms | **57.0 ms** | 26.2 MB |

**Warning: Memory was never the constraint** — 100 references is 26 MB. **Looped
matching blows the anchor's 333 ms budget at ~30 references**, and batching the
bank into one GEMM buys only 1.5–1.7× and still blows it at ~55. Both are
linear; batching changes the constant, not the shape.

**Key point: A shortlist is flat.** Rank references by a cheap signature, match only the
top 5, and 100 references cost what 10 do.

### 20.2 But does the shortlist retrieve the RIGHT reference?

The above is a speed result on random descriptors and proves nothing about
correctness. `tools/studies/bank_shortlist_accuracy.py` answers the other half on the
**real archive clips**, with ground truth obtained the expensive way: match the
query against *every* reference, see which truly yields the most inliers, then
ask whether a signature ranking puts it in the top-k.

The signature is the one we can afford: **the L2-normalised mean of a
reference's XFeat descriptors — 64 numbers, already computed.** No second
network. (DINOv2 is closed here at 3064 ms/frame, §18.)

24 references per clip at a 4 s stride, every frame queried against the others:

| clip | r@1 | r@3 | r@5 | inlier loss @5 |
|---|---|---|---|---|
| mirpur_torpedo | 37.5 % | 75.0 % | 87.5 % | 1.3 % |
| mirpur_torpedo_1 | 62.5 % | 87.5 % | 91.7 % | 2.2 % |
| mirpur_gate | 79.2 % | 83.3 % | 91.7 % | 3.0 % |
| octagon | 41.7 % | 75.0 % | 95.8 % | 0.1 % |
| torpedo (clear) | 33.3 % | 70.8 % | 91.7 % | 2.9 % |
| **all, 120 queries** | **50.8 %** | **78.3 %** | **91.7 %** | **1.9 %** |

**Caution: Recall@1 is 50.8 %, and that is fine** — because ranking the single best
reference is not the job. **The load-bearing number is the last column: when
the shortlist does not contain the true best, the best of its top-5 still
returns 98.1 % of the true best's inliers.** Several references are nearly as
good, so being "wrong" costs ~2 % of yield rather than the lock.

### The bar

**A bank may hold as many references as memory allows, searched by a 5-wide
signature shortlist**, at a measured cost of **~57 ms at 100 references** and
**1.9 % of inlier yield**. The capacity of 5 is withdrawn as a *limit*; it
survives only as a default.

**Caution: Not yet measured:** these are dev-box timings. The Pi is 2.4–4× slower on
this class of work (§19), so the Pi's own curve is owed before a large bank
ships. And the signature was tested on FORWARD-camera clips; on a tiled floor
the sweep expects place recognition to alias badly, so the downward camera
needs its own number rather than this one.

### 20.3 A better signature, and the downward number 20.2 owed (2026-11-19)

`tools/studies/bank_shortlist_accuracy.py --set both --signatures mean,vlad16,vlad64`,
`xfeat_320x240.onnx`, 24 references per clip at a 4 s stride, ground truth
the expensive way as above, now over the forward clips AND the two downward
ones. A VLAD vocabulary (K words, k-means on the pooled descriptors; each
descriptor's residual to its nearest word summed per word, normalised per
word, square-rooted, normalised) is learnt on the OTHER clips only, so no clip
is ranked by words it taught.

**Bar, written before the first run (bead po7.15.4):** a signature replaces
the mean when, pooled over the forward clips, Recall@1 rises by at least 10
points with the lower 95 % bound of the paired bootstrap above zero, the
downward Recall@1 is not lower by more than 2 points, and loss@5 does not
rise.

| signature | forward r@1 / r@5 / loss@5 (120 queries) | downward r@1 / r@5 / loss@5 (48 queries) |
|---|---|---|
| mean (shipped to now) | 52.5 % / 87.5 % / 3.1 % | **47.9 % / 87.5 % / 6.2 %** |
| VLAD, 16 words | **65.8 % / 93.3 % / 0.8 %** | **77.1 % / 97.9 % / 1.3 %** |
| VLAD, 64 words | 61.7 % / 95.8 % / 0.7 % | 75.0 % / 95.8 % / 1.7 % |

Paired difference to the mean, Recall@1, 95 % interval: VLAD-16 forward **+13.3
points (+5.8 to +20.8)**, downward **+29.2 (+14.6 to +43.8)**; VLAD-64 forward
+9.2 (+2.5 to +16.7), downward +27.1 (+12.5 to +41.7). VLAD-16 passes every
clause and **replaces the mean**; VLAD-64 misses the 10-point clause and is
not chosen.

**Result.** The mean was worst exactly where it was never measured: on the
tiled floor 20.2 predicted would alias, Recall@1 was 47.9 % and a missed
shortlist cost 6.2 % of the inlier yield. The shipped path now ranks by
VLAD-16 (`anchor/place_signature.py`, `config/vlad16.npz`, 1024 numbers per
reference). It costs 0.95 ms a call on the dev box and 1.43 ms on Kutum
against 0.05 ms for the mean, and ranking 100 references is 0.014 ms: 0.4 %
of the 333 ms anchor cycle. A bank saved under the mean (version 3) is
refused, with the reason.

**Caution: what this does not show.** The shipped vocabulary is learnt on all
seven clips, so it is unmeasured on a scene none of them resembles; the
leave-one-clip-out vocabulary above is the honest estimate, and the pool's
own footage is where it gets re-learnt (`--write-vocab`). Recall@1 here is
retrieval inside one clip, seconds to minutes apart; the revisit across runs
is measured in 20.5. The IMU-rotated query (XFeat
is not rotation invariant) cannot be scored on these clips, which carry no
IMU, and waits for a recorded bag.

### 20.4 A learned signature against VLAD-16 (2026-11-19)

`tools/studies/bank_shortlist_accuracy.py --set both --signatures vlad16,cosplace
--against vlad16`, the same clips, references and truth as 20.3. CosPlace
ResNet-18 (CVPR 2022, 512-D, trained on street views) sees the whole frame
instead of XFeat's descriptors; grey frames go in as three equal channels.

**Bar, written before the first run (bead po7.15.4):** CosPlace replaces
VLAD-16 only if it clears the same four clauses as 20.3 against VLAD-16
(forward Recall@1 up at least 10 points with the lower 95 % bound above
zero, downward not lower by more than 2 points, loss@5 not up) **and** a
signature costs at most 50 ms on Kutum: 15 % of the 333 ms anchor cycle,
paid once per relocalisation query. Failing either keeps VLAD-16, which
needs no second network.

| signature | forward r@1 / r@5 / loss@5 (120 queries) | downward r@1 / r@5 / loss@5 (48 queries) |
|---|---|---|
| VLAD, 16 words (shipped) | **65.8 % / 93.3 % / 0.8 %** | **77.1 % / 97.9 % / 1.3 %** |
| CosPlace ResNet-18 | 64.2 % / 93.3 % / 1.0 % | 47.9 % / 83.3 % / 9.1 % |

Paired difference to VLAD-16, Recall@1: forward **-1.7 points (-9.2 to +5.8)**,
downward **-29.2 (-43.8 to -14.6)**, loss@5 +7.8 points on the floor (the bin
clip alone loses 17.2 % of its inlier yield). **Rejected on accuracy**; the
cost clause was not reached. VLAD-16 reproduced 20.3 to the digit, so the
harness change did not move the incumbent.

**Result.** A network trained on street views is as good as VLAD forward and
much worse on the floor, which is the camera relocalisation leans on: the
tiled pool bottom and the bin are textures, not places, and whole-image
appearance cannot tell one tile from the next where XFeat's local words can.
A learned signature would have to be trained on our own floor footage to
compete, and nothing here says it would then beat words already learnt from it.

### 20.5 The current best retrievers, on the same footage (2026-11-19)

The 2024-2025 leaders all sit on a DINOv2 backbone: MegaLoc (ViT-B + SALAD,
CVPRW 2025, the best published across benchmarks), BoQ (CVPR 2024, also a
ResNet-50 form a Hailo can run as a CNN), and AnyLoc (RA-L 2023: DINOv2
patch features + VLAD, untrained, the only one scored underwater, where its
ViT-S beat its ViT-G). Each is scored as 20.4 scored CosPlace: `--signatures
vlad16,megaloc,boq_r50,anyloc_s --against vlad16`. `anyloc_s` is DINOv2
ViT-S/14 last-layer patch tokens through the same 16-word VLAD, words learnt
on the other clips.

**Bar, written before the first run (bead po7.15.4):** the 20.4 bar, for
each candidate separately. Four candidates are tried, so a pass with the
lower bound within 2 points of zero is re-run at a different stride before
it counts. A candidate that clears the accuracy clauses but not the 50 ms
on Kutum is parsed for the Hailo-8 before it is set aside.

**The revisit, which 20.3 owed.** Retrieval inside one clip is seconds to
minutes apart. `--revisit` builds the bank from one run and queries it with
frames of ANOTHER run past the same props: Mirpur torpedo and torpedo_1,
octagon 1 and 2, bin_front 1/2/3, octagon_front 1 and 2, torpedo_shark_up
1/2/3. Truth is the same expensive match; a query counts only when its best
reference reaches `MIN_INLIERS` (15), the bank's own "same scene". VLAD words
are learnt on clips outside the pair. **Bar, written before the first
revisit run:** a candidate adopted on the in-clip bar must not lose more
than 2 points of revisit Recall@1 to VLAD-16; a candidate that failed in-clip
but gains at least 10 revisit points with the lower bound above zero is
re-examined rather than set aside, because the revisit is the job.

In-clip, against VLAD-16 (120 forward / 48 downward queries; ms a frame on
the dev-box CPU, 12 threads):

| signature | forward r@1 / loss@5 | downward r@1 / loss@5 | Recall@1 vs VLAD-16, forward; downward (95 %) | ms |
|---|---|---|---|---|
| VLAD-16 (shipped) | 65.8 % / 0.8 % | **77.1 % / 1.3 %** | -- | 1 |
| MegaLoc | 63.3 % / 1.3 % | 66.7 % / 3.9 % | -2.5 (-10.8, +5.8); -10.4 (-25.0, +2.1) | 442 |
| BoQ ResNet-50 | 68.3 % / 0.9 % | 62.5 % / 3.2 % | +2.5 (-5.8, +10.8); **-14.6 (-27.1, -2.1)** | 168 |
| AnyLoc ViT-S | 52.5 % / 2.9 % | 41.7 % / 7.5 % | **-13.3 (-22.5, -4.2); -35.4 (-52.1, -18.8)** | 139 |

The revisit, 18 bank/query run pairs, 368 queries whose place is in the bank:

| signature | r@1 | r@5 | loss@5 | Recall@1 vs VLAD-16 (95 %) |
|---|---|---|---|---|
| VLAD-16 (shipped) | 21.5 % | 54.3 % | 8.7 % | -- |
| CosPlace | 21.5 % | -- | 10.0 % | +0.0 (-5.2, +5.2) |
| MegaLoc | 19.8 % | 51.1 % | 10.0 % | -1.6 (-6.5, +3.0) |
| BoQ ResNet-50 | 19.6 % | 59.0 % | 8.5 % | -1.9 (-6.2, +2.4) |
| AnyLoc ViT-S | 17.4 % | 51.1 % | 9.1 % | -4.1 (-9.0, +0.8) |

What the lock feels on a revisit is whether the shortlist still holds a
reference that verifies. Of the queries whose best reference reaches the
threshold, the share whose top-k by signature still does:

| VLAD-16, revisit | k=1 | k=2 | k=3 | k=5 | k=8 |
|---|---|---|---|---|---|
| a match, `MIN_INLIERS` (368) | 82.3 % | 89.1 % | 93.2 % | 96.2 % | 96.7 % |
| identity, `IDENTITY_INLIERS` (190) | 71.1 % | 82.6 % | 87.9 % | 91.6 % | 94.7 % |

(BoQ: identity 79.5 / 85.8 / 90.0 / 92.6 / 94.7 %, inside the noise of VLAD.)

**No candidate passes; VLAD-16 stays.** None clears the in-clip bar, none
gains on the revisit, and three of the four are significantly worse on the
floor. The 50 ms and Hailo clauses were never reached, so nothing was
compiled.

**Result.** Two things were learnt, and the second matters more. First, the
2024-2025 leaders are trained on city streets and judge the whole frame;
the pool floor and the props on a black wall are textures and small objects,
and words learnt from our own descriptors rank them better at 1/150th of the
cost. Second, the revisit is hard for every signature: across runs the top
reference is right about one time in five, against two in three within a
run. The design survives it because the shortlist is verified, not trusted:
XFeat geometry over the top 5 keeps identity for 91.6 % of revisit queries.
On Kutum the time budget affords k = 4 (31.4 ms a match, 45 % of a 333 ms
cycle), so a revisit keeps identity about 90 % of the time; matching all 8
when the lock is lost would buy about 5 points. That is a lever, not a
defect, and it is measured on the ladder before anything is changed.

**Caution.** The revisit clips are runs minutes to a day apart at the same
venue; different venues, seasons and turbidity are not measured. 3 of 18
pairs hold fewer than 20 queries. A learned signature fine-tuned on our own
footage was not tried; nothing above suggests it would gain, and it would
need water footage the archive does not hold.

---

### 20.6 Whole-image language-vision encoders (2026-11-20)

CLIP and SigLIP2 are in the Hailo Model Zoo's image-encoder category, so they
are the last retrievers on hand that the chip could run. Both as their
authors run them, through open_clip: `ViT-B-32-quickgelu` (OpenAI weights) and
`ViT-B-32-SigLIP2-256` (WebLI), the L2-normalised image embedding as the
signature, scored by the same tool and footage as 20.5 against VLAD-16.
**Bar:** the 20.5 bar, unchanged, written down before the runs.

| signature | in-clip forward r@1 | in-clip downward r@1 | revisit r@1 | Recall@1 vs VLAD-16, forward; downward; revisit (95 %) |
|---|---|---|---|---|
| CLIP ViT-B/32 | 46.7 % | 31.2 % | 14.1 % | **-19.2 (-28.3, -10.0); -45.8 (-64.6, -27.1); -7.3 (-12.2, -2.4)** |
| SigLIP2 ViT-B/32 | 46.7 % | 41.7 % | 12.0 % | **-19.2 (-29.2, -9.2); -35.4 (-52.1, -18.8); -9.5 (-14.7, -4.3)** |

**Both fail, on every clause, with every interval below zero; VLAD-16
stays.** They lose more than the 20.5 candidates did, which fits 20.5's first
lesson: an encoder trained to say what a whole image shows ranks a floor
texture and a small prop worse than words learnt from our own descriptors.
Nothing was compiled. The scorer was a copy of `bank_shortlist_accuracy.py`
with two signatures added; it is not shipped, and the logs are on the dev
box under `~/attic/2026-11-20/clip_siglip/`.

## 21. A reference does NOT decay to death — and a correction

**2026-09-24.** §20 and the bank's own docstring were written around a claim
that needs withdrawing.

### 21.1 The withdrawal

§19.1 sampled four offsets (+1/3/5/8 s), found every clip's minimum at +8 s, and
I read that as *"a reference decays with elapsed time; by 8 s it is close to
worthless."* `tools/studies/anchor_lifetime.py` sweeps the offset every second to 30 s,
median over four start times per clip:

| clip | half-life | T(<40 inliers) | T(<15 inliers) | inliers @ 1/5/10/20/30 s |
|---|---|---|---|---|
| mirpur_torpedo | 29.0 s | 30.0 s | **never** | 114, 26, 98, 35, 38 |
| mirpur_torpedo_1 | 12.0 s | 26.0 s | **never** | 94, 30, 88, 36, 22 |
| mirpur_gate | 6.0 s | 20.0 s | **never** | 210, 136, 58, 34, 24 |
| octagon | 6.0 s | 6.0 s | **never** | 56, 56, 16, 20, 16 |
| torpedo (clear) | 7.0 s | never | **never** | 318, 243, 102, 120, 68 |

**Warning: No clip's reference ever falls below the 15-inlier bar and stays there,
out to 30 seconds.** The curves oscillate — `mirpur_torpedo` reads 114 → 26 →
98 → 35 → 38 — because the target leaves and re-enters view as the vehicle
moves. **The +8 s column was a trough, not a trend**, and the decay claim is
withdrawn.

### 21.2 What is true instead, and it is a better reason for the bank

At any *instant* a single reference can sit deep in a trough (24 inliers), and a
different viewpoint would not be. So the bank's value is **viewpoint diversity,
not reference freshness** — which is also the only explanation that fits §20.2's
result that the best of a 5-wide shortlist loses just **1.9 %** of inlier yield.
If references decayed, the newest would dominate and a shortlist would be
lossy; it is not.

**Caution: Consequence for the meta-updater:** refreshing on a decay *trend* would fire
on troughs and churn the bank. `T(<40)` is 6–30 s, so the cadence is slow, and
what a new checkpoint should buy is a viewpoint the bank does not already hold.
The shipped `REFRESH_INLIERS = 40` trigger is therefore **over-eager on this
evidence** and is flagged for re-derivation against a diversity criterion.

### 21.3 Can the bank be PRELOADED from practice? Yes — for props

The operator's question: references taken before the run, reused on it. The
archive holds pairs of separate runs over one venue and prop, which is the
closest available analogue. `tools/studies/anchor_cross_run.py`, 8 references from clip
A matched against 12 frames of clip B:

| bank from | queried on | median | p10 | over the bar |
|---|---|---|---|---|
| mirpur_torpedo | mirpur_torpedo | 112 | 81 | 100 % *(control)* |
| mirpur_torpedo | **mirpur_torpedo_1** | 57 | 20 | **92 %** |
| torpedo_up_1 | torpedo_up_1 | 280 | 123 | 100 % *(control)* |
| torpedo_up_1 | **torpedo_up_2** | 155 | 27 | **100 %** |
| octagon_1 | octagon_1 | 53 | 25 | 100 % *(control)* |
| octagon_1 | **octagon_2** | 11 | 10 | **Warning: 8 %** |

**Key point: A reference from one run locks a different run of the same prop**, at 92 %
and 100 % of frames over the trust bar. That is the evidence preloading needed.

**Warning: And it fails on `octagon`, at 8 %** — a generic structural view rather than
a distinctive rigid prop, which is the self-similarity case the feature sweep
predicted would alias. **So preloading is a per-target capability, not a
per-vehicle one**, and a preloaded bank must prove itself through the same
inlier bar as a live one rather than being trusted because it was prepared.

### The bar

**A preloaded reference is trusted only through `MIN_INLIERS`, exactly like a
live one.** Preloading changes where a checkpoint comes from, never what it has
to prove.

**Caution: What this does NOT establish:** both runs in each pair share a day, water
and lighting. A practice session on another day, or another pool, is a larger
domain shift than this measures. Necessary evidence, not sufficient.

---

## 22. A preloaded bank said "torpedo" while looking at the gate

**2026-09-24.** §21.3 measured that a bank built on one run locks a different
run of the same prop (92 %, 100 %). That test only ever asked *same prop vs
same prop*. Running the negative it never ran:

8 whole-frame references from `torpedo.mkv`, matched through the shipped
`CheckpointBank.locate()` at 320×240:

| queried on | p50 | p90 | ≥15 | ≥40 | ≥80 |
|---|---|---|---|---|---|
| torpedo.mkv — same run | 76 | 266 | 93 % | 71 % | 43 % |
| torpedo_1 — **same prop, other run** | 63 | 77 | 100 % | 64 % | 7 % |
| gate.mkv — **OTHER PROP, same venue** | 23 | 36 | **100 %** | 14 % | 0 % |
| octagon — other venue | 8 | 10 | **0 %** | 0 % | 0 % |

**Warning: The torpedo bank cleared the trust bar on 100 % of GATE frames and
reported `label='torpedo'`.** A rung that names the wrong prop with confidence
is worse than one that reports LOST, because LOST is honest.

### Why, and it is not the descriptor's fault

The references were built with `roi=None`, so each one is the **whole frame** —
Mirpur water, pool edge, lighting, backscatter. Those features are present in
every Mirpur clip, so the bank learned *the venue* and was then asked about *the
prop*. The octagon row is the same fact seen from the other side: a genuinely
different venue scores 0 % and is rejected correctly.

### The separation, swept

Same-prop-other-run (true) against other-prop-same-venue (false):

| bar | keeps of true | admits of false |
|---|---|---|
| 15 *(shipped `MIN_INLIERS`)* | 100 % | **Warning: 100 %** |
| 25 | 86 % | 36 % |
| 40 | 64 % | 14 % |
| **60** | **57 %** | **0 %** |
| 80 | 7 % | 0 % |

### Two bars, because they answer two different questions

**Key point: `MIN_INLIERS = 15` is correct for what it does** — "is this the same scene
as the reference", which is the tracking question, asked of a reference that a
live detection just supplied. It is **not** an identity test and must stop being
used as one.

**Warning: A bar of 60 is required wherever the bank ASSERTS AN IDENTITY** — a
preloaded reference, or a reacquisition from LOST. That is 4× `MIN_INLIERS`,
where the plan had guessed 3×.

**Caution: 57 % of true frames rejected is the price**, and it is the right trade: a
missed re-acquisition costs a second, a false one costs the run.

### What must change in the tooling

**Warning: A practice bank built with `roi=None` encodes the venue.** References for a
prop must be cropped to the prop. `tools/pool/build_practice_bank.py` warns and
records the ROI state so a whole-frame bank cannot be mistaken for a prop bank.

**Caution: Still owed:** the same sweep with ROI-cropped references, which should move
both columns and may lower the 60. The number above is for whole-frame
references and is the conservative case.

### 22.1 The fix: identity is the DETECTOR's job, position is the bank's

`CheckpointBank.recognise()` asserts an identity only when three checks that
fail for **unrelated reasons** agree — turbidity blinds the detector and the
matcher together and moves the IMU not at all:

| check | source | bar |
|---|---|---|
| geometry | MAGSAC inliers | ≥ **60** (§22, measured) |
| semantics | a detector hypothesis of the same class | within **3.0 s** |
| kinematics | vehicle attitude vs the checkpoint's | within **45°** |

**Key point: The detector is the identity authority even when it is useless as a
position.** Its failure mode is semantic — it *misses* — not confusing a gate
for a torpedo, so a hypothesis far below the control-confidence gate is strong
evidence of WHAT is in frame. That division is the whole design: identity from
the detector, position from the bank.

**Warning: Unknown is not agreement.** A check whose input is absent is skipped and
says so in `identity_why`; it is never counted as a pass.

**Verified against the footage that produced the defect**, same 8 whole-frame
torpedo references:

| clip | `locate().ok` | `identity_ok` | wanted |
|---|---|---|---|
| torpedo_1 — same prop, other run | 100 % | **57 %** | ACCEPT |
| gate.mkv — other prop | 100 % | **Warning: 0 %** | REJECT |

Geometry alone accepted the gate on **every** frame; the gate rejects it on
every frame, and keeps exactly the 57 % of true frames the sweep predicted.

---

## 23. Approach-driven acquisition: the premise holds, but not monotonically

**2026-09-24.** The operator's proposal: take a *faint* detection, let the
anchor hold it, drive closer, and the detection strengthens until it can be
trusted — "not detecting every time, but close". That is a good loop if and only
if confidence rises with apparent size. Nobody had measured it.

`tools/studies/conf_vs_range.py`, our own `gate_rescue_repair` graph through
`onnxruntime` on the dev box (so the numbers describe the MODEL, not the Hailo),
archive clips, `conf >= 0.05` deliberately low so faint detections are visible.
Size is √area, which is linear in 1/range for a fixed object:

| clip · class | n | Spearman | mean conf, smallest → largest quartile |
|---|---|---|---|
| torpedo · 2 | 1099 | **0.43** | 0.260 → 0.311 → 0.469 → **0.521** |
| gate · 2 | 547 | 0.27 | 0.335 → 0.370 → 0.431 → **0.510** |
| octagon · 2 | 1834 | 0.32 | 0.337 → 0.519 → 0.490 → **0.610** |
| octagon · 1 | 50 | 0.46 | 0.215 → 0.543 → 0.715 → 0.550 |
| gate · 0 | 963 | 0.24 | 0.193 → **0.525** → 0.493 → 0.413 |
| gate · 1 | 583 | 0.11 | 0.252 → 0.280 → 0.285 → 0.293 |
| torpedo · 0 | 756 | **Warning: 0.05** | 0.094 → 0.096 → 0.127 → 0.099 |

### What this licenses

**Key point: Closing distance roughly doubles confidence on the classes where it works**
— torpedo class 2 goes 0.260 → 0.521 across the size range. An anchor that holds
a 0.26 detection while the vehicle closes is buying a 0.52 one, and 0.52 clears
thresholds that 0.26 does not. **The loop is real.**

### Two qualifications, and the second changes the control law

**Warning: It is flat on some classes** — torpedo class 0 at Spearman 0.05 and 0.094 →
0.099 across the whole range. For those, closing buys nothing and the approach
must be justified by something else or abandoned.

**Key point:** **Confidence is NOT monotonic in size.** `gate` class 0 peaks in the
*second* quartile (0.525) and falls to 0.413 in the largest — and octagon
class 1 peaks in the third (0.715 → 0.550). Too close is worse than
well-placed, which is consistent with partial views and lost context at short
range.

**So the approach loop's setpoint is a STANDOFF, not a minimum.** "Drive closer
until confident" would drive past the peak and lose the very confidence it went
looking for. The target is the size band where the class peaks, which this table
gives per class.

### The bar

**An approach-for-acquisition may only be commanded for a class whose
confidence-vs-size correlation is measured positive**, and it must target the
measured peak band rather than minimum range.

**Caution: Confound, stated:** a closer target is also better lit, less
backscattered and more centred, so this measures the whole approach rather than
scale alone. That is the right quantity for "does driving closer help?" and the
wrong one for a claim about scale sensitivity in isolation.
**Caution:** Class ids are this graph's, and the per-class numbers do not transfer to a
different model without re-measuring.

---

## 24. The downward camera CAN recognise a place — three bars, not one

**2026-09-24.** The operator asked whether the downward camera plus XFeat could
remember places, giving the localiser waypoints and loop closures — the one
correction a dead-reckoning filter with no GPS and no DVL cannot generate for
itself.

**Caution: The standing prediction was that this fails.** `vision-features-and-matching.md`
holds that place recognition over a tiled floor is defeated by aliasing
("nothing on a tiled floor — aliasing is total"), and §22 measured a generic
structural view matching a different run of itself on only 8 % of frames.

`tools/studies/floor_place_recognition.py` samples frames in PAIRS along a downward clip
— two frames a short hop apart at each site — and matches every pair, splitting
by time separation. Near pairs are the same ground; far pairs should not match
unless the floor aliases:

| downward clip | pairs | near p50 | far p50 | far p90 | near ≥15 | far ≥15 | |
|---|---|---|---|---|---|---|---|
| octagon_1 (caustics) | 276 | **76** | 12 | 27 | 100 % | 35 % | SEPARATES |
| octagon_Bottom | 276 | **168** | 9 | 20 | 92 % | 17 % | SEPARATES |
| bin | 276 | **192** | 16 | 81 | 100 % | 55 % | SEPARATES |

**Key point: Same place separates from different place on all three floors, including
the caustic-lit one.** The near median is 6–19× the far median.

### The prediction was about a different thing, and that is the lesson

The aliasing claim came from **NetVLAD/CosPlace-class GLOBAL descriptors**,
which pool a whole image into one vector and therefore cannot tell one tile from
an identical tile. XFeat matches **local** features with a geometric
verification on top, so a repeating pattern produces many candidate
correspondences that MAGSAC then fails to fit to a single homography. The
aliasing prediction stands for the method it was made about and **does not
transfer** to this one. Recorded because inheriting it would have closed a
capability we turn out to have.

### But the bar cannot be 15

The far tail clears `MIN_INLIERS` on **17–55 %** of pairs. A loop closure is a
hard constraint injected into an EKF; accepting a wrong one is far worse than
missing a right one, because the filter will then confidently converge on a
false position. Far p90 is 20–81 against a near p50 of 76–192.

**Key point: Three bars, three questions** — and they are not the same number:

| question | bar | source |
|---|---|---|
| is this the same scene? (tracking) | **15** | `MIN_INLIERS`, §8 |
| is this that prop? (identity, reacquire) | **60** | §22, swept |
| am I where I was before? (loop closure) | **~100** | this table, far p90 |

**Caution: What this does NOT establish.** A far pair that matches may be a genuine
REVISIT rather than an alias, and without trajectory ground truth these are
indistinguishable — so the far tail is a reason to set the bar high, not a
proof of aliasing. And these are three clips from one archive: the bar of 100 is
a starting point that a pool day with known positions should replace.

---

## 25. The identity bar was derived on a configuration production does not use

**2026-09-24.** §22 swept the identity bar to **60** inliers. That sweep used
**whole-frame** references — 1024 keypoints spread over water, pool edge and
prop. But `lock_node` enrols with `roi=det_box`, so a shipped reference holds
only the keypoints *inside the detection box*.

`tools/studies/anchor_roi_bars.py` rebuilds the experiment in production shape:
references cropped to a **real detector box** (our own YOLO graph through
onnxruntime, not hand-drawn rectangles), queried against **whole live frames**,
because that is what `locate()` sees.

**References carry a median of 376 keypoints, min 26, max 698** — against 1024
whole-frame.

| population | p50 | p90 | max |
|---|---|---|---|
| same run | 52 | 189 | 322 |
| same prop, other run | 40 | 61 | 106 |
| other prop, same venue | 25 | 31 | 51 |

Swept, true = same prop other run, false = other prop:

| bar | keeps of true | admits of false |
|---|---|---|
| 15 | 86 % | 93 % |
| 25 | 79 % | 50 % |
| 30 | 64 % | 21 % |
| **40** | **64 %** | **7 %** |
| 60 *(was shipped)* | **Warning: 14 %** | 0 % |

**Warning: At 60, a true re-acquisition fires on 14 % of frames — effectively never,
and nothing would log a fault.** That is the failure direction that hides: a
capability that silently does not work. The bar is now **40**.

**Caution: 40 admits 7 % of other-prop frames rather than 0 %, deliberately.**
`recognise()` does not decide on geometry alone: the detector must also agree on
the class, and its failure mode is *missing* things rather than confusing them,
so a 7 % geometric false rate meets a semantic check uncorrelated with it. The
whole point of three checks is that none has to be perfect alone.

**`REFRESH_INLIERS` moves 40 → 25** for the same reason, compounded with
§21.1's withdrawal: 40 sits at the median of a *working* match on ROI
references (same run p50 52, same-prop-other-run p50 40), so it would fire on
ordinary troughs and churn the bank.

### The method note, because this is the third time

A constant swept in one configuration and applied in another is the recurring
defect in this codebase. **Sweep the bar on the shape production actually
builds**, or state the configuration in the constant's own comment so the
mismatch is visible at the point of use.

---

## 26. XFeat's settings, chosen on our own water — and the benchmark that lied

**2026-09-24.** The shipped settings were inherited rather than chosen:
`top_k=1024` because the anchor could afford it, `det_thresh=0.05` because it is
upstream's default and nobody in the prototype lineage ever varied it, 320×240
because it fit the rate budget.

### 26.1 The isolated sweep

`tools/studies/xfeat_settings_sweep.py`, murky archive pairs at +1/3/5 s:

| model | top_k | thr | murky p50 | murky floor | detect | match |
|---|---|---|---|---|---|---|
| 320×240 | 1024 | 0.05 *(shipped)* | 69 | 10 | 22.3 ms | 19.8 ms |
| 320×240 | 1024 | 0.10 | 78 | 11 | 19.0 ms | 18.2 ms |
| **320×240** | **2048** | **0.02** | **152** | **14** | 23.6 ms | 40.0 ms |
| 640×480 | 1024 | 0.05 | 33 | 8 | 47.8 ms | 21.2 ms |
| 640×480 | 2048 | 0.02 | 55 | 12 | 44.4 ms | 38.7 ms |

Two facts worth keeping:

**Key point: `top_k` and `det_thresh` are coupled.** The threshold *gates*, `top_k`
*caps*, so 2048 only pays with a low threshold — at 2048/0.10 it collapses to
78, indistinguishable from 1024.

**Warning: 640×480 is WORSE than 320×240 on murky water, everywhere** — 33 vs 69
murky p50 at top_k 1024, for 2× the detect cost. More pixels spread the same
keypoint budget over four times the area, and downscaling appears to act as a
denoiser in turbid water. This is an INLIER result; pose *precision* is a
different metric and 640 may still help there. But 640 is not free and is not
an automatic upgrade.

### 26.2 And the sweep's headline does not survive the system

`top_k=2048` costs **125.0 ms per match on the Pi** against 31.4 ms at 1024 —
4×, because the similarity matrix is O(N²) in keypoints. At a fixed ~125 ms
budget the choice is therefore **one reference at 2048 or four at 1024**, and
that is the comparison that matters:

| clip | 1024 × 4 refs | 2048 × 1 ref |
|---|---|---|
| mirpur_torpedo | 22 | 24 |
| mirpur_torpedo_1 | **38** | 28 |
| mirpur_gate | 50 | 56 |
| **all, median** | **40** | 32 |
| floor | **6** | 5 |

**Key point: Bank breadth beats keypoint density at equal cost.** The setting that
doubled inliers in isolation loses by 25 % once its time is spent on the system
it lives in.

### The bar

**`top_k = 1024`, `det_thresh = 0.05`, 320×240 all stand.** Not because they
were right by luck, but because the alternatives were measured and lose.

### The method note

**Caution: An isolated benchmark can favour a setting that loses in the system.** The
+1/3/5 s pair sweep is a fair measurement of one match and a misleading
measurement of the rung, because the rung spends its budget on a *bank*. Price a
setting in the currency the system actually spends — here, milliseconds against
a 333 ms period — before adopting it.

---

## 27. Preloading across SESSIONS: works for position, not for identity

**2026-09-24.** §21.3 measured preloading across two runs *on one day* (92 %,
100 % over the trust bar). Two harder cases now, both on the 2026 archive.

### 27.1 Across YEARS it fails completely — and that is the props changing

Bank from 2025 footage, queried on 2026 footage of the "same" prop:

| prop | 2025 p50 (control) | 2026 p50 | ≥15 | ≥40 |
|---|---|---|---|---|
| torpedo | 194 | **12** | 29 % | 0 % |
| gate | 327 | **11** | 0 % | 0 % |
| octagon | 54 | **10** | 0 % | 0 % |

**Caution: This is not a preloading result.** The props are rebuilt between years, so
this measures how different they are, and the answer is *completely* — the
cross-year score is indistinguishable from the wrong-prop score. **Operational
rule: a preloaded bank is year- and venue-specific and must be rebuilt.**

### 27.2 Same prop, same year, different session — the real practice case

Bank from one 2026 session, queried on a *different* 2026 session:

| prop | same session | other session p50 | p90 | ≥15 | ≥40 | other prop p50 / ≥40 |
|---|---|---|---|---|---|---|
| torpedo | 150 | **23** | 31 | **100 %** | **Warning:** 12 % | 12 / 0 % |
| gate | 167 | **25** | 26 | **100 %** | **Warning:** 0 % | 9 / 0 % |

**Key point: Every frame clears the TRACKING bar (15). Almost none clears the IDENTITY
bar (40).** And the wrong prop is rejected outright — p50 9–12, 0 % over 40.

### The bar, and it confirms the architecture rather than changing it

**A preloaded bank supplies POSITION across sessions and must not assert
IDENTITY.** That is exactly the division `recognise()` already enforces:
geometry ≥ 40 *and* a detector hypothesis of the same class *and* plausible
attitude. A preloaded reference will normally fail the geometry half across
sessions, so the detector's opinion is not a nicety — it is the only thing that
can license an identity on a preloaded checkpoint.

**Caution: Degradation is graded, not binary**: same run p50 150–167, same day other
run 57 (§21.3), other session 23–25, other year 11–12. Each step of domain
shift costs roughly half. Useful for deciding how fresh a practice bank has to
be: **same day is worth a great deal; last year is worth nothing.**

---

## 28. XFeat runs on the Hailo-8 — 701 FPS, and the bottleneck moves

**2026-09-24.** The chip arm, measured. No FPS figure for XFeat on Hailo-8 is
published anywhere we could find, so this is a new number.

### 28.1 Getting it to compile

**Warning: Stock XFeat does not parse**: `UnsupportedShuffleLayerError` on 71
Transposes. The graph carries 71 Transposes, 72 Slices and 70 Unsqueezes, all
5-D — and they are **one operation**, `XFeatModel._unfold2d(x, ws=8)`, written
with `Tensor.unfold`, which torch traces as a pile of 5-D slicing.

**Key point: That operation is space-to-depth**, which torch has as `pixel_unshuffle`
and Hailo supports natively. The substitution is **not an approximation**:

| check | result |
|---|---|
| `unfold` vs `pixel_unshuffle`, random input | `torch.equal` **True** |
| whole network, all three heads, 320×240 | max abs diff **0.000e+00** |
| whole network, all three heads, 640×480 | max abs diff **0.000e+00** |

`tools/bench/xfeat_export_hailo.py` re-runs that check and **refuses to write** if it
fails. A graph that compiles but computes something slightly different would
surface later as a worse match rate and be blamed on quantisation.

Quantised INT8 on the **320 real pool calibration frames** (never sim imagery).

### 28.2 The number

`hailortcli run`, Hailo-8, firmware 4.24.0, batch 1, 8419 frames:

| | rate | per frame |
|---|---|---|
| XFeat 320×240 **on the Hailo-8** | **701.22 FPS** | **1.43 ms** |
| XFeat 320×240 on the Pi CPU (§19) | 30.2 Hz | 33.1 ms |

**Key point: 23× the Pi's CPU.** And **it compiled SINGLE-CONTEXT** — which is the
condition §14 said the chip arm needed: single-context pipelines measured
2.74–4.25× while multi-context was flat at 1.00×.

### 28.3 What it does NOT buy, which is most of it

**Only the backbone is on the chip.** Keypoint decoding, NMS, top-k sampling,
descriptor interpolation and **the matcher** all run in numpy on the CPU. The
match is the expensive half — 31.4 ms per reference on the Pi (§20) — and it is
untouched.

| path | CPU only | with the HEF |
|---|---|---|
| one `locate()`, 1 reference | 33.1 + 31.4 = **64.5 ms** | 1.4 + 31.4 = **32.8 ms** |
| bank, shortlist k=4 | 33.1 + 125.6 = **158.7 ms** | 1.4 + 125.6 = **127.0 ms** |

**Key point: The saving is a fixed ~31.7 ms regardless of bank size**, so the larger the
shortlist, the smaller the relative win: 2.0× at one reference, 1.25× at four.

**Caution: The bottleneck has moved from the detector to the MATCHER.** Any further
speed comes from the similarity matmul, not the network. That reframes the next
optimisation entirely.

### 28.5 In-process, on the vehicle, and the matcher fixed (2026-10-03)

Measured on the Pi 5 + Hailo-8 in ONE process, through `XFeatHailo.detect()`
and `XFeatONNX.match()` as shipped, 320×240, real and synthetic frames:

| stage | before | after |
|---|---|---|
| `detect()` end to end (chip + copy + post) | 10.06 ms | 10.06 ms |
| — of which chip + output copy | 4.44 ms | 4.44 ms |
| — of which host post (shuffle, NMS, sampling) | 5.19 ms | 5.19 ms |
| `match()`, 1024×1024×64 | **31.4 ms** | **7.05 ms** |
| one `locate()`, 1 reference | 41.5 ms | **17.1 ms** |
| bank, shortlist k=4 | 135.7 ms | **38.3 ms** |

**Warning: The 1.43 ms of §28.2 is `hailortcli` throughput, not a call.** One
blocking call in a Python process is 4.44 ms on the chip and its output copy,
and 10.06 ms with the host post-processing. §28.3's "1.4 + 31.4 = 32.8 ms"
used the throughput figure as a latency; the real pre-fix sum was 41.5 ms.

**Key point: The matcher was BLAS-bound, not compute-bound.** numpy on the Pi linked
Debian's `libblas3` — the Netlib reference BLAS. The 1024×1024×64 similarity
matmul: **58.6 ms there, 6.4 ms on OpenBLAS (one thread)**. Correspondences on
34 real frame pairs from both cameras: 22 352 matches, symmetric difference
**0**. Fixed by `sudo apt-get install libopenblas0-pthread`, checked by
`kutum/doctor.sh`; the launch files pin `OPENBLAS_NUM_THREADS=1` so the
matcher's own 2-thread split is the only parallelism (blas=1/split=2 4.76 ms
against blas=4/split=2 5.33 ms).

Rejected, measured: `cv2.BFMatcher(NORM_L2, crossCheck=True)` returns the same
matches (symmetric difference 0) but needs 4 threads for 9.6–12.5 ms; an
onnxruntime MLAS graph (MatMul + both ArgMax) is exact but 20.5 ms at one
thread; sampling descriptors on the HWC layout is bit-identical and no faster
(3.71 vs 3.71 ms).

**Four network groups share the chip.** Two detectors (`gate_sharks`,
`bin_fire_blood`) and two XFeat anchors configured together, round-robin,
150 rounds: detectors p50 11.36 ms, XFeat p50 11.76 ms (p95 11.82), **0
errors**. So the composed stack (one lock ladder per camera) fits; the swap
costs ~1.3–2 ms per claimant change.

**Warning: Every Hailo process crashed at exit.** Left to interpreter teardown, the
same four-group process exits SIGSEGV (rc 139, sometimes "corrupted
double-linked list") or hangs; no node ever called `close()`. Closing each
group and then releasing the VDevice exits 0 in 1.2 s. `detection/hailo.py`
now does that from `atexit` for every registered claimant.

### 28.6 Composed: XFeat runs on the chip in the live graph (2026-10-03)

Composing each camera's lock ladder into `detector_dual_node` (the only
process that may own the Hailo) was first measured as a REGRESSION. Detection
rate published on both cameras, vehicle, both cameras live, `ros2 topic hz`,
lock off vs on:

| build | lock off | lock on |
|---|---|---|
| ladder subscribed to image_raw + camera_info (topic intake) | 71.4 Hz | **21.6 Hz** |
| + frames by reference (`direct_feed`, `_Tee`) | 72.4 | 41.4 |
| + camera waits on the mailbox, detector keeps the newest spare frame | 69.2 | 47.0 |
| + **HailoRT ROUND_ROBIN scheduler** instead of the hand-off | 72.3 | 62.6 |
| + grey converted only on ticks that read it | 73.2 | **64.0** (65.6, 62.5) |

What each step found, by py-spy on the live process:

- **Topic intake.** In-process image + CameraInfo subscriptions at 134 Hz
  each (both cameras) kept the executor's MainThread busy for ~50 % of
  samples, all under the GIL the detector workers need. The ladder's own
  rungs were idle.
- **Priority inversion on the hand-off.** Chip time per call was unchanged
  at ~10.5 ms (lock off and on), but the process-wide `_DEVICE_LOCK` was held
  across Python code (letterbox, the `run_async` wrapper, the swap). Each
  time its holder lost the GIL, the chip idled and the other detector waited.
- **The scheduler, re-measured.** The recorded "ROUND_ROBIN scheduler → SIGSEGV"
  does not reproduce on HailoRT 4.24: 4 groups × 4 threads, a group
  configured mid-inference and one closed mid-run, 0 errors, exit 0, 3/3
  runs. The crash was the exit-teardown crash (§28.5), misattributed. Two
  detectors under the scheduler: **46.1 + 46.1 Hz** (the hand-off measured
  73.8 Hz combined). With both XFeat anchors at ~5 Hz: 44.4 + 44.4 Hz.
  Strict scheduler priority for the detectors starved XFeat to 0 calls and is
  NOT used.

**In the live graph, on real footage** (`tools/studies/composed_lock_harness.py`,
gate_sharks on 90 s of archive gate footage, 60 s, vehicle):
backend `XFeatHailo`, **378 chip calls, p50 17.65 ms, p95 21.39 ms**, 64
checkpoints enrolled, detections 29.9 Hz, rungs detection 20 % / follow 49 % /
anchor 0 % / lost 31 %, exit 0. Falsifier (`--cpu-anchor`): backend
`XFeatONNX`, criterion 1 FAILS, as it must.

**Warning: The harness's first latency bar (15 ms) FAILED at 17.73 ms** and is kept
on record. It assumed the call has the chip to itself; under the scheduler an
XFeat call queues behind a detector inference (~10.5 ms) by design. The bar is
now the CPU path it replaces, 32.9 ms.

**Caution:** Not shown here: the anchor RUNG taking over (0 % on this clip, whose gaps
the follower covered). That needs footage with a longer detection gap.

### 28.4 Owed before this is usable

- **Warning: Accuracy through INT8 is UNMEASURED.** A HEF that compiles is not a
  result; a HEF that still reads 4/4 on the murky clips is. `torpedo_1` at 12
  inliers against a bar of 15 (§19.1) is the canary.
- **Caution:** `hailortcli run` is a synthetic throughput test with no host work and no
  competing load. **Sharing the chip with the detector is unmeasured** — the
  detector must stay above 90 Hz.
- **Caution:** 701 FPS is throughput, not latency under our own pipeline.

### 28.5 INT8 SURVIVES — the gate, passed

**2026-09-24.** "A HEF that compiles is not a result; a HEF that still reads
4/4 on the murky clips is." `tools/bench/hef_vs_cpu.py`, run **on the vehicle**, both
arms sharing the shipped numpy post-processing, MAGSAC and 15-inlier bar so the
only difference is float32-on-CPU against INT8-on-Hailo:

| clip | CPU +1/3/5/8 s | HEF +1/3/5/8 s | |
|---|---|---|---|
| mirpur_torpedo | 187, 64, 136, 26 | 180, 60, 115, 21 | 4/4 → **4/4** |
| mirpur_torpedo_1 | 74, 49, 55, **13** | 80, 51, 43, **12** | 3/4 → **3/4** |
| mirpur_gate | 202, 36, 236, 30 | 186, 37, 211, 26 | 4/4 → **4/4** |
| octagon | 184, 113, 74, 25 | 139, 99, 80, **35** | 4/4 → **4/4** |
| torpedo (clear) | 362, 199, 123, 98 | 344, 197, 108, 89 | 4/4 → **4/4** |

**Key point: Every pass count is identical**, reference keypoints are 1024 on both, and
inliers sit within ~10 % — sometimes above (octagon +8 s: 35 vs 25). The canary
held: `torpedo_1` at +8 s reads 12 against 13 on CPU, i.e. it was already under
the bar in float32 and INT8 did not cause it.

### 28.6 And the rate claim needs narrowing

| measurement | number |
|---|---|
| `hailortcli run`, batch throughput | 701.22 FPS |
| **single-shot `detect()` through `InferVStreams`** | **13.4 ms** |
| same on the Pi CPU, same script | 20.0 ms |

**Warning: 701 FPS is throughput, not what our pipeline gets.** Single-shot is
**1.5× the CPU**, not 23×. The gap is the host API: `hailo-vision.md` measured
`InferVStreams` at ~7 ms of per-call overhead against `create_infer_model` /
`AsyncInferJob`, and this harness uses the old one — plus it re-activates the
network group per call.

So the honest figure today is **13.4 ms with headroom**, and the next move is
the modern API rather than anything about the model. Quote 701 FPS only as
"the chip can sustain this"; quote 13.4 ms as "what a call costs us".

---

## 29. The bank was building ONE reference — three defects, found by looking

**2026-09-24.** Every number in §20–§28 is an inlier count, and an inlier count
says a match is good without saying good **at what**.
`tools/studies/pipeline_visual_check.py` draws what the ladder believes — the matched
quad, the surviving correspondences, the warped annotations, the identity
verdict and its reason — on real footage. Three defects fell out immediately,
none of which a table would have shown.

### 29.1 The visual finding

On Mirpur torpedo footage the bank asserted identity on mid-range frames and
refused every **close-range** one at 7–8 inliers, with the board filling the
screen. The number said "no match"; the picture said *"the prop is unmistakable
and we had nothing at that scale to compare it to"* — and close-range partial
views are what a torpedo run actually fires from.

### 29.2 Three defects behind it

| # | defect | evidence |
|---|---|---|
| 1 | `CONF_FLOOR = 0.60` refused **10 of 13** candidate views | detector p50 on this footage is **0.49** (min 0.22, max 0.85) |
| 2 | `enrol` demanded agreement from a bank too thin to judge — **a second bootstrap deadlock** | 10 of 13 refused `'disagrees'`; bank ended the clip at **1 reference** |
| 3 | `stale` only fires when the match is **bad**, so a healthy bank never grows | 1 reference, identity asserted on **0 %** of later frames |

**Key point: Defect 2 is the same failure I ported a fix for and then half-applied.**
`dino_idea_v12.py:458` rejects only `if score < THRESH **and
len(templates) > 2**` — the gate switches on once three templates exist. I
ported the first-reference bootstrap and missed the thin-bank one.

### 29.3 The fixes, and what they bought

- `CONF_FLOOR` **0.60 → 0.25**. A fixed absolute floor is the wrong *shape*
  as well as the wrong number: §6b records our recall swinging
  **29.2 / 72.7 / 68.3 %** across venues. The checks that discriminate are
  elsewhere and measured — geometric agreement at enrol, eviction by yield, and
  `recognise()` needing 40 inliers plus the detector's class.
- `AGREEMENT_MIN = 3`: below it the bank accumulates evidence rather than
  adjudicating it.
- **Enrol while there is room.** §20 measured search cost **flat** in bank size
  and 64 references is 16 MB — we built the machinery that makes hoarding free
  and then kept a policy written for a 5-slot bank.

Measured, same clip, same protocol, enrol on the first third and evaluate on
the rest:

| policy | references | identity asserted | median inliers |
|---|---|---|---|
| as shipped this morning | **1** | **Warning: 0 %** | 0 |
| stale only, after the fixes | 5 | 26 % | 23 |
| stale + scale coverage | 5 | 26 % | 23 |
| **while there is room** | **11** | **33 %** | **27** |

### 29.4 And a scale-coverage result that was mine to get wrong

A first A/B showed scale coverage *halving* performance — 14 references and
3/8 down to 3 references and 0/8. That measured an **inverted policy**: the
harness skipped views whose scale was covered, while `lock_node` treats an
uncovered scale as one *more* reason to enrol. Corrected, it is neutral on this
clip (it fires on 3 of 14 views, spanning 38–208 px) and its value in
production — where nothing force-enrols — is **unmeasured**.

### The method note

**Look at the frames.** Three shipped defects, one of them a repeat of a bug I
had already diagnosed in someone else's code, survived every inlier table in
this file and died within minutes of drawing the quad on the image.

---

## 30. XFeat cannot arbitrate weak detections yet — and the reason names the fix

**2026-09-24.** The operator's proposal, and it is a good one: a detector
confidence is a semantic opinion with no geometry behind it, and the bank's
inliers are geometry with no semantics. Ask the bank about a *specific box* and
you get both, answering two opposite failures with one mechanism —

- a **weak** detection the bank corroborates is worth acting on (our detector's
  median confidence on murky water is **0.49**, so real props are routinely
  reported at a confidence nobody would act on);
- a **confident** detection the bank contradicts is a distractor, which a
  confidence threshold cannot catch at any setting.

`CheckpointBank.corroborate()` implements it. **Measured, it does not work.**

16 references enrolled from the first half of `torpedo.mkv`, then every
detection in the second half of that clip (TRUE) and of `gate.mkv`
(DISTRACTOR) scored against the bank:

| | n | inliers p50 | inliers p90 | quad inside the box, p50 |
|---|---|---|---|---|
| TRUE | 23 | **20** | 55 | **Warning: 0 %** |
| DISTRACTOR | 25 | **26** | 43 | **Warning: 0 %** |

**Warning: The distractor scores HIGHER than the true clip**, and the warped quad
almost never lands inside the detector's box. Swept across bars:

| inlier bar | overlap | TRUE | DISTRACTOR |
|---|---|---|---|
| 15 | 0 % | 57 % | **Warning:** 96 % |
| 25 | 0 % | 35 % | **Warning:** 64 % |
| 40 | 0 % | 22 % | 16 % |
| any | 30 % | 4 % | 4 % |

**No threshold separates them.** This is not a tuning problem.

### Why, and it is §22 for the third time

Even ROI-cropped, a reference is a **box**, and a box around a prop in Mirpur
water still contains Mirpur water — pool edge, backscatter, caustics. Those
features are in every Mirpur frame, so the bank matches the *venue* and scores
the gate clip as well as the torpedo clip. The 0 % quad overlap says the same
thing from the other side: the homography is not fitting the prop.

### The fix is masks, not thresholds — and it is already priced

§6c records `floor_plane.py` taking its contact point from a **box bottom
edge**, where a segmentation mask would *measure* it, and notes **`yolov8n_seg`
measured at 85.2 Hz end-to-end on this vehicle with no regression**. The same
capability solves this: **enrol from a MASK, so the reference contains the prop
and nothing else.**

Until then `corroborate()` ships **refusing** rather than guessing, and is
documented as not yet discriminating. It must not be wired into any control
path: at the tracking bar it corroborates 96 % of distractor frames.

### The bar

**A reference built from a bounding box encodes its venue.** Any capability that
needs prop-specific identity — corroboration, cross-venue preload, re-acquisition
by appearance — is gated on mask-based enrolment, not on a threshold sweep.

---

## 31. §30 WITHDRAWN — the failure was the wrong detector, not the bounding box

**2026-09-24.** §30 concluded that `corroborate()` could not discriminate
because a *box* reference encodes its venue, and named mask-based enrolment as
the fix. **That conclusion is withdrawn.** It was an artifact of the model I ran.

### The confound

§30 scored torpedo footage using **`gate_rescue_repair`** — a 3-class
gate/rescue/repair graph — because it was the ONNX nearest to hand. On torpedo
footage it produces weak, badly-placed boxes: confidence **p50 0.49**, and it
fires on the gate clip as readily as the torpedo clip. The crops fed to the bank
were therefore not of the prop, and the bank learned what was in them: water.

**Caution: `~/Music/detect` holds 118 trained model directories**, including
per-prop torpedo, gate, octagon and bin models. Measured over four torpedo
models on the same frames:

| model | hits on torpedo | conf p50 | hits on gate |
|---|---|---|---|
| `gate_rescue_repair` *(what §30 used)* | — | **0.49** | fires on both |
| `robosub_torpedo_mini_final_day_1` | 56 % | 0.92 | 0 % |
| `robosub_torpedo_n_200_shark-up_v1` | 81 % | 0.89 | 6 % |
| **`robosub_torpedo_n_shark-up_200_final2`** | **81 %** | **0.88** | **0 %** |

### With the right model, box crops discriminate

Same protocol, 20 enrolment frames from the first half, queried against the rest
of the torpedo clip (TRUE) and the gate clip (DISTRACTOR):

| reference built from | refs | TRUE p50 | DISTRACTOR p50 | separation |
|---|---|---|---|---|
| **box crop, correct model** | 10 | 10 | **0** | **9.5×** |
| GrabCut mask, correct model | 4 | 0 | 0 | 0.0× |
| box crop, §30's wrong model | 16 | 20 | 26 | **Warning:** 0.8× |

**Key point: The distractor drops to p50 0.** The venue-contamination story was real in
§22 (whole-frame references) and **false here** — a box from a model that
actually localises the prop contains the prop.

### And masks-from-detections made it WORSE

The operator's idea — derive masks from detections so mask-based enrolment can
be tested before any segmentation model is trained — is a good one and was
implemented with GrabCut seeded from the detection rectangle. Measured: **4
references and TRUE p50 0**. A tight prop box leaves little to segment, and
GrabCut strips enough that too few keypoints survive. **Masking is not the
lever.**

### What is still wrong

TRUE p50 is **10**, below `MIN_INLIERS = 15`. Separation is excellent and
absolute strength is poor, because this model's boxes are tight on the
shark/hole rather than the board — a small crop carries few keypoints. So the
open question is **what to enrol from**, not whether to mask: a box sized to the
*structure* (the board) may beat one sized to the *label* (the shark).

### The method note, and it is the expensive one

**Use the right model for the footage.** Two measurements, one published
conclusion and a proposed segmentation workstream all rested on a detector that
was never trained for the clip it was scored on. The model collection was
available the whole time.

---

## 32. XFeat and the detector CAN share the chip — and the anchor's 3 Hz is obsolete

**2026-09-24.** §28.4 listed chip contention as unmeasured. Measured now, on the
vehicle.

### 32.1 Two processes cannot share it

A second client against the same Hailo-8 fails outright with
**`HAILO_OUT_OF_PHYSICAL_DEVICES(74)`** while the first keeps its full rate. And
two network groups cannot both be `activate()`d — that raises
`HailoRTInvalidOperationException`. **Sharing must happen inside one process,
with the HailoRT scheduler**, which owns activation itself.

### 32.2 Naive round-robin halves the detector

| | alone | shared, round-robin | keeps |
|---|---|---|---|
| detector (`sauvc_sim`, 3 contexts) | 95.1 Hz | **48.7 Hz** | 51 % |
| XFeat (single context) | 245.7 Hz | 48.4 Hz | 20 % |

**Warning: Fails the ≥ 90 Hz bar.** Round-robin gives each model an equal share, and
XFeat takes 48 Hz it has no use for.

### 32.3 Throttled to what the anchor wants, it is nearly free

| XFeat target | detector Hz | XFeat Hz | detector keeps |
|---|---|---|---|
| none | 95.1 | — | 100 % |
| **3 Hz** | 92.0 | 3.0 | **97 %** |
| **5 Hz** | 89.7 | 5.0 | **94 %** |
| **10 Hz** | 85.3 | 9.5 | **90 %** |
| 30 Hz | 71.7 | 24.0 | 75 % |

### 32.4 And the anchor's 3 Hz was a CPU constraint that no longer exists

`lock_node` evaluates the anchor at **3 Hz** because §14 measured 8 Hz costing
**+42 % of frame age for no extra coverage** — with XFeat costing **33.1 ms on
the CPU and blocking the loop**. On the chip the call is **4.1 ms**
(245.7 Hz alone, activation hoisted out of the loop). **The constraint that
produced 3 Hz is gone**, and the table above prices its replacement directly:
10 Hz of anchor for 10 % of detector rate.

**Caution: The new ceiling is the MATCHER, not the backbone.** The similarity matmul
is still CPU-side at **31.4 ms per reference** (§20), so a 4-wide shortlist
costs ~126 ms and the anchor tops out near **8 Hz** however fast the backbone
runs. Raising `anchor_hz` past that buys nothing.

### The bar

**XFeat may share the chip at up to ~10 Hz**, costing the detector ≤ 10 % — but
only inside the vision process, only with the scheduler enabled, and only
throttled. Unthrottled sharing costs half the detector and must not ship.

**Caution: Owed:** this is synthetic load on both sides. The real `lock_node` does
host work between inferences, which may change the sharing profile in either
direction.

---

## 33. The bank ran the backbone FIVE TIMES per lookup

**2026-09-24.** Chasing the matcher bottleneck (§32.4) turned up a defect worth
more than the optimisation being chased.

### How it showed itself

Trading keypoints for bank breadth at a fixed budget gave a per-match cost that
**barely moved with `top_k`**:

| top_k | per-match ms |
|---|---|
| 1024 | 42.3 |
| 512 | 36.3 |
| 256 | 13.3 |

A quarter of the multiply-accumulates should have been far cheaper than 86 % of
the time. **That flatness was a fixed overhead, not the matmul.**

### The defect

`Anchor.locate()` detects internally — `k1, d1 = self._be.detect(gray)`. But
`CheckpointBank.locate()` asks *several* references about **one frame**, so a
4-wide shortlist ran the backbone **four times on identical pixels**, and the
signature path detected once more. **Five backbone passes per lookup, four of
them redundant.**

### The fix and what it bought

`Anchor.locate_features(k1, d1)` takes features already extracted; the bank
detects once and hands them to every reference.

| shortlist k | p50 inliers | floor | locate ms, before | after |
|---|---|---|---|---|
| 1 | 42 | 6 | — | 31.6 |
| **4** | **51** | 6 | **169.1** | **94.4** |
| 8 | 51 | 6 | — | 140.7 |

**Key point: 1.8× at the shipping width, with no accuracy cost** — the numbers are
identical arithmetic, just not repeated.

### And it changes what the chip is worth

§28.3 concluded the chip saves "a fixed ~31.7 ms regardless of bank size,"
because detection was assumed to happen once. It was happening **k+1 times**, so
the chip's saving scales with the shortlist instead:

| | CPU detect (20 ms) | chip detect (4.1 ms) |
|---|---|---|
| before this fix, k=4 | 5 × 20 = 100 ms of detection | 5 × 4.1 = 20.5 ms |
| after, k=4 | 1 × 20 = 20 ms | **1 × 4.1 = 4.1 ms** |

The honest reading: **the redundancy was worth more than the accelerator.**
Removing it saved 75 ms on CPU; moving the remaining single detection to the
chip saves a further ~16 ms.

### The method note

**A cost that does not respond to the knob you are turning is measuring
something else.** The flat per-match time was the signal; the optimisation
being attempted (PCA to 32-D, spatial gating) would have bought 1.1× while an
8× redundancy sat underneath.

---

## 34. The bank runs on the VEHICLE — and two defects only hardware could find

**2026-09-24.** Everything in §20–§33 was bench and archive. The bank had never
run on the Pi. It has now, and the first two attempts failed for reasons **1 031
passing tests could not see**, because nothing in the suite constructs a ROS
node.

### 34.1 `_load_bank` was called and never defined

    [WARN] [LOCK ] anchor DISABLED: AttributeError: 'LockNode' object has no
           attribute '_load_bank' -- the follower rung still runs

A patch matched on `def _frame_for(self, header)` when the real signature is
`det_header`, so the insertion **silently did nothing** while the call site
landed. And the node **degraded exactly as designed** — a WARN, not a crash —
so it would have run a whole pool day with the anchor rung off.

Guarded by `test_lock_node_methods_exist.py`, which parses the source with
`ast` (no rclpy needed) and asserts every `self.<method>()` call resolves.
Injection-verified: deleting the definition fails it, restoring passes.

### 34.2 `device_path:=` was read, logged, and ignored

    [CAM  ] device_path (port-stable) → /dev/video0
    [CAM  ] v4l2 mailbox failed on '/dev/arati_cam_forward'

Both lines, one after the other. A profile carries its **own `device_path`**
key (`config.py`: `pi_forward` → `/dev/arati_cam_forward`), and `camera_node`
overrode `profile['device']` only — a different key. The v4l2 mailbox reads
`device_path`, so it kept opening a udev symlink that does not exist on this
host, while the log line directly above said the override had applied.

**Key point: A parameter that is read, logged and then ignored is worse than an
unsupported one: every log says it worked.** The whole graph produced no images,
no detections and no lock, and every rung reported 0 %.

Fixed by writing both keys; guarded by
`test_device_path_override_reaches_the_camera.py`.

### 34.3 And then it worked — with no detector at all

With the camera fixed: **`pub=37.0 Hz, sent=74, dropped=0`**, detections at
**33.4 Hz**.

**Caution:** The detector found no `person`: the live frame is an extreme face close-up,
monochrome, **mean 204/255 — blown out**. That is a legitimate miss, not a bug,
and it is exactly the condition the anchor exists for.

`tools/pool/live_anchor_check.py`, bank enrolled from 4 live frames, then locating
for 12 s on the vehicle camera:

| | |
|---|---|
| scene held | **Key point: 100 % of 32 frames** |
| inliers | **467–595** |
| offsets | sub-pixel, scale 1.00 |
| match cost | **29.8 ms** (§20 predicted 31.4) |
| full `locate()` at 4-wide | **134 ms ≈ 7.5 Hz** (§32.4 predicted ~8 Hz) |

**Caution: The scene was static**, so this demonstrates station-keeping rather than
tracking through motion. The dx/dy of ~0 is the operator standing still, not a
tracking result.

### The bar

**A rung is not verified until it has run on the vehicle.** Two defects, one of
which silently disabled the rung and one of which silently ignored an operator
parameter, survived the entire suite and died in the first two launches.

---

## 35. THE WHOLE LADDER, ON THE VEHICLE, LOSING NOTHING

**2026-09-24.** `vision_pi.launch.py` with the forward camera, `yolov11n` on the
Hailo, `lock_class:=person`, a person moving in frame. Every rung fired:

```
[DET  ] infer() returned 1 raw detection(s) on 640x360, best 0.901
[LOCK ] detection=100%  follow=0%   anchor=0%   lost=0%
[LOCK ] detection=97%   follow=3%   anchor=0%   lost=0%
[LOCK ] detection=77%   follow=10%  anchor=14%  lost=0%
```

**Key point: `lost=0 %` for the whole run.** When the detector dropped to 77 %, the
follower took 10 % and **the anchor took 14 %** — the ladder covering a real gap
on real hardware, which is the entire point of the rung.

And the bank built itself from live detections, with the enrolment reason
visible per checkpoint:

```
checkpoint 1: 228 kp, bank 1/64, scale     <- scale coverage
checkpoint 2: 545 kp, bank 2/64, scale
checkpoint 3: 637 kp, bank 3/64, room      <- then "while there is room"
checkpoint 6: 222 kp, bank 6/64, room
```

**Both enrolment triggers added today fire in the live loop**, in the order the
bench predicted: scale coverage first while the bank is empty and the apparent
size is changing, then room-filling.

### What this closes

| owed | state |
|---|---|
| §34: "a rung is not verified until it has run on the vehicle" | all four rungs exercised |
| §29: enrolment policy fixes (1 ref → 11) | 6 checkpoints from a 70 s run |
| §32: anchor sharing the chip with the detector | both ran together, detector kept inferring |

**Caution: Still bench-only:** the loop-closure path (§24), the preloaded bank
(`bank_forward`), `corroborate()` (§30/§31), and anything underwater. This was
a person in air, in a room.

---

## 36. THE LADDER ON HARD INPUT — AND A FIXTURE THAT REPLACES A PERSON

**2026-09-24.** Until today every vision measurement needed a human standing in
front of the camera while the measurement ran, so no two numbers were ever
taken on the same input. A recorded session plus `replay:=true` removes that.

### The fixture

`tools/pool/record_session.sh vision` on the vehicle, forward camera, `yolov11n`,
`lock_class:=person`, a person walking in and out repeatedly:

| | |
|---|---|
| duration | **253.2 s** |
| detection messages | 10 425, of which **52 %** carried a box |
| gaps ≥ 0.2 s | **108** — median 0.62 s, longest **7.62 s** |
| total dark | **106.1 s of 253.2 s (42 %)** |
| lock held a target | 72 % of messages |
| **held with NO detection** | **1 156 messages** — the ladder covering real gaps |

The recording is **data and is never committed**; it lives off-repo.

### Replay reproduces it

The same bag played back through the real graph with no camera attached:

| | live | replay |
|---|---|---|
| duration | 253.2 s | 253.1 s |
| carried a box | 52 % | 51 % |
| dark | 42 % | 44 % |
| lock held | 72 % | 68 % |

**Key point:** That agreement is what makes the fixture worth having: a number taken today
and a number taken after a change now mean the same thing.

### The ladder, measured on input that is actually hard

Forward node, windows where the ladder was doing anything:

```
detection 46.7%   follow 14.2%   anchor 8.2%   lost 30.9%
anchor fires in 27% of windows, carrying 30% on average (max 58%)
```

**Warning: CORRECTION, same day: those are REPLAY numbers, and the replay is
pessimistic about the ladder.** The live run's own log, on the same footage:

| | live | replay @1.0 | replay @0.5 |
|---|---|---|---|
| detection | **48.1 %** | 46.7 % | 47.8 % |
| follow | **15.5 %** | 14.2 % | 8.0 % |
| anchor | **11.2 %** | 8.2 % | 4.4 % |
| **lost** | **25.2 %** | 30.9 % | 39.8 % |
| anchor fired in | **42 %** of windows | 27 % | 21 % |

**Key point: The ladder's real bar is `lost` = 25.2 %**, against 0 % on the easy live
run (§35). §35 is not wrong, it is *unrepresentative* — the target was present
almost throughout — and the gap between 0 % and 25.2 % is the entire value of
recording a hard session.

**Warning: And slowing the playback makes it WORSE, not better.** The obvious theory
was that the Pi cannot both play a 4.7 GB bag and infer at full rate (20.5 Hz
of detections replayed against 41.2 Hz live), so halving the rate should let it
keep up. It does not: `lost` goes 30.9 % → **39.8 %**. The ladder decays
authority on **wall-clock time** while the bag's content is frame-indexed, so
slowing playback *widens* the real interval between detections. The two cannot
be traded off, and there is no rate at which the fixture reproduces live ladder
occupancy.

**Key point: So the fixture's scope is bounded, and that is a result rather than a
disappointment:** it is faithful for **detector-level** quantities (51 % vs
52 % of messages carrying a box) and systematically **pessimistic for ladder
occupancy** at any rate. Use it to compare detectors, thresholds and models;
use the **live log** for a ladder number. A fixture whose limits are measured
is usable; one assumed faithful everywhere is a trap.

The anchor is genuinely load-bearing: live, it fires in **42 %** of windows.

### Two alarms raised and withdrawn — both mine, both caught by checking

1. **"XFeat scores 0/4 on every clip"** — the arm is opt-in via `--xfeat`, and
   I ran without it. With it, the table reproduces bit-for-bit:
   `[189, 65, 134, 24]`, `[69, 43, 51, 12]`, against ROOT-SIFT's 0/4, 0/4, 2/4.
2. **"anchor = 0 % everywhere"** — true of the windows I happened to read, false
   of the run: 14 of 51 windows have anchor > 0.

### A defect in the recorder itself, fixed

A backgrounded child of a **non-interactive** shell inherits `SIGINT` set to
IGNORE, and an ignored disposition survives `exec` — no later `trap` undoes it.
So `ros2 bag record` ignored every `kill -INT`, `wait` never returned, and the
bag was never finalized. Observed twice: a bench record still open **30 minutes**
after its countdown ended, and a replay that had finished playing but would not
exit. A recorder that cannot stop produces no fixture, and it fails while
looking like it is working. `tools/_record_lib.sh` restores the default
disposition before exec and escalates INT → TERM → KILL. It is **one** file
because the first fix went into one recorder and the identical bug then hung
the other.

### Correction to the standing blocker list

**`arati_interfaces` does build on this box.** `install/arati_interfaces`
exists; the suite simply was not sourced. The dev-box baseline is **1105
passed, 1 pre-existing failure**
(`test_config_files_say_whether_they_are_loaded`), not the collection error
previously recorded.

### The board at rest — a 30-minute reference

`tools/pool/record_session.sh bench`, SROT board on the bench, disarmed:
**1798.1 s, 89 813 raw `/arati/imu` samples, 39 534 `AratiState`.**
Raw `/arati/imu` is recorded alongside the derived `imu_rates` on purpose: a
noise fixture holding only the derived signal cannot be re-derived differently
later.

**Caution: `baro health: not initialised`** during this record, so it carries **no
depth noise**. Per the board contract that also means every move verb would be
refused — the vehicle would arm and not move.

---

## 37. WHAT THE BOARD'S IMU SAYS WHEN NOTHING IS MOVING

**2026-09-24.** SROT board on the bench, disarmed, untouched for 30 minutes.
A vehicle at rest is the only condition outside water where truth is known
exactly — every rate is zero, the only acceleration is gravity — so everything
reported beyond that is bias and noise. `tools/bench/imu_rest_stats.py` on
`/arati/imu`, **89 813 samples over 1797.0 s at 49.98 Hz**.

Rest was verified rather than assumed: **|accel| = 9.7271 ± 0.0053 m/s²**. A
standard deviation of 5 mm/s² over half an hour means nothing knocked the
bench, so these are sensor statistics and not desk statistics.

### Gyro [deg/s]

| axis | bias | noise 1σ | ARW @1 s | stability | @ tau |
|---|---|---|---|---|---|
| x | −0.000131 | 0.0888 | 0.0140 | 0.000293 | 660 s |
| y | +0.000321 | 0.0994 | 0.0136 | 0.000328 | 660 s |
| z | −0.000018 | 0.0987 | 0.0152 | 0.000907 | 858 s |

**Key point: Every gyro bias is under 0.0004 deg/s** — three orders of magnitude below
the per-sample noise. The board is already estimating and removing gyro bias,
so what `/arati/imu` carries is a bias-corrected rate, not a raw sensor. Our
filter must not estimate that bias a second time.

**Key point: Residual yaw drift: 0.1 deg/hour.** That is the drift left *after* the
board's own correction, and it is small enough that heading error on any
realistic run is dominated by something other than gyro bias.

Allan deviation, not just standard deviation, because the two answer different
questions: σ says how much one sample scatters, Allan says how long the sensor
can be averaged before bias drift takes over. These gyros keep improving out to
**~660–860 s**, which is longer than any mission.

### Accel [m/s²]

| axis | mean | noise 1σ | VRW @1 s | stability |
|---|---|---|---|---|
| x | −0.8718 | 0.00465 | 0.00223 | 0.000208 |
| y | +0.0022 | 0.00426 | 0.00185 | 0.000165 |
| z | −9.6880 | 0.00533 | 0.00254 | 0.000852 |

**Caution: The x mean is NOT a bias.** `asin(0.8718 / 9.727) = 5.1°`, and `connect`
read the board at **pitch −4.15°** in the same session: this is gravity
projected onto a tilted board. Reading it as an accelerometer offset and
removing it would inject a real 5° error the moment the vehicle is level.

**Caution: |accel| is 0.81 % low** (0.9919 g). Over half an hour with 5 mm/s² of
scatter that is a scale-factor observation, not noise — worth carrying to the
firmware team rather than compensating for on our side.

### What this does NOT contain

**Warning: No depth noise.** `baro health: not initialised` throughout. Per the board
contract an unhealthy barometer also refuses `DEPTH_HOLD`/`AUTO`/`PATTERN`, and
since `SROT_MOVE` enters `AUTO` that means every move verb would have been
denied — the vehicle would arm and not move. The depth half of this
characterisation is **blocked on a working barometer**, not on time.

---

## 38. XFEAT SURVIVES INT8 ON THE HAILO-8 — THE ARM CLOSES YES

**2026-09-24, on the vehicle.** A HEF that compiles is not a result. The bar
was §19.1's murky table re-run with the chip as the backbone and **everything
else identical**: the shipped numpy post-processing in `xfeat_onnx.py`, the
same `USAC_MAGSAC`, the same 15-inlier trust bar, the same reference-at-40 % /
query-at-+1/3/5/8 s protocol. Both arms ran on the Pi, so the only difference
is float32-on-CPU against INT8-on-Hailo.

```
CPU: median detect 21.8 ms      HEF: median detect 14.0 ms      1.56x
clip                ref kp        CPU +1/3/5/8            HEF +1/3/5/8    ok
mirpur_torpedo    1024/1024   [187,  64, 136, 26]   [180,  60, 115, 21]  4/4 -> 4/4
mirpur_torpedo_1  1024/1024   [ 74,  49,  55, 13]   [ 80,  51,  43, 12]  3/4 -> 3/4
mirpur_gate       1024/1024   [202,  36, 236, 30]   [186,  37, 211, 26]  4/4 -> 4/4
octagon           1024/1024   [184, 113,  74, 25]   [139,  99,  80, 35]  4/4 -> 4/4
torpedo_clear     1024/1024   [362, 199, 123, 98]   [344, 197, 108, 89]  4/4 -> 4/4
```

**Key point: Every clip scores exactly what it scored on CPU.** Quantisation costs a
**median −7.7 %** of inliers (mean −5.4 %, worst −24.5 %), and in 5 of 20
columns INT8 read *higher* — best +40 %, which is MAGSAC's own scatter, not the
chip being better.

**Key point: The number that decides the arm: zero columns crossed the bar.** 19 of 20
columns clear 15 inliers on CPU and **19 of 20 on the chip** — and it is the
same column that fails, `mirpur_torpedo_1` at +8 s, which read **13 on CPU**
before INT8 ever touched it.

**Caution: The canary was mis-stated in the plan.** It said "`torpedo_1` at 12 is the
canary — INT8 must not drop a murky clip below 15". That column was **already
below 15 on float32**. The real test was whether quantisation pushed any
*passing* column under, and none did. A canary that was already dead cannot
report anything, and reading the HEF's 12 as an INT8 failure would have killed
a working arm.

### What this closes and what it does not

**Round 1d: YES.** INT8 XFeat matches as well as float32 on our own turbid
water, at **1.56×** the speed on the detect path.
**Warning:** It does **not** free the chip: `HAILO_OUT_OF_PHYSICAL_DEVICES` if anything
else holds the device (see below). Sharing was measured separately in §32.
**Warning:** It does **not** transfer to fine-tuned weights. New weights are a new
quantisation and this table must be **re-measured, not assumed** (Round 7e).

### The trap that blocked this run for an hour

`ros2 launch` started from a non-interactive shell inherits `SIGINT` as IGNORE
(§36), so killing the launcher **orphans its nodes**. Five of them —
`detector_dual_node`, two trackers, two lock nodes — outlived the replay and
kept the Hailo claimed, and the only symptom was `HAILO_OUT_OF_PHYSICAL_DEVICES`
from a tool that has nothing to do with the vision graph. **Before blaming
the chip, check who already owns it.**

Two fixes for this were measured and **both failed**, which is worth recording
because each looked correct:

1. **Reset the signal disposition and SIGINT the launcher.** `ros2 launch`
   still did not exit within 20 s, so the escalation sent SIGTERM — which it
   does **not** forward. Nodes orphaned anyway.
2. **`setsid cmd &`, then signal the process group.** `os.setsid()` failed in
   this context and the shim died immediately, so `$!` named a pid that had
   never existed and `stop()` silently signalled nothing. The failure was
   invisible: `stop()` returned success having done nothing at all.

**Key point:** What works asks nobody to forward anything: **walk the process tree and
signal every descendant directly** (`kill_tree`/`stop_tree` in
`tools/_record_lib.sh`). `ros2 launch` starts each node as its own child, so
the tree *is* the node list. Verified on the vehicle:
`graph stopped; no surviving vision nodes`, count **0**, where all three
previous attempts left **5**.

**Caution:** And `stop_tree` now reports **surviving nodes**, not launcher exit. "Launcher
stopped" was true during every single run that left five nodes holding the
chip, so it was the wrong thing to report.

**Warning: A fourth defect, found by the test rather than by the vehicle.** Writing
the guard exposed one the hardware had hidden: `kill_tree` re-walked
`pgrep -P` at each escalation, and **once the parent exits its children are
reparented to init**, so the walk can never find them again. Children that
ignore SIGINT therefore outlive the parent and are never signalled a second
time — **3 of 3 survived**. The vehicle passed anyway because ROS nodes die on
the first INT, so the bug was real, shipped, and invisible to the only test
that had been run. The tree is now **snapshot before anything dies**.

`test_stop_tree_leaves_nothing_running.py` asserts on **processes**, never on
the script's output or its source: a source-reading test would have passed for
all three broken versions, and an output-reading one would have passed for all
four, since every one of them printed "stopped". Injection-verified by stubbing
`descendants()` so the snapshot finds nobody — the children then survive, which
is the defect reproduced on demand. `STOP_TREE_GRACE_S` shortens only the wait
before escalating (never what is signalled), taking the guard from 68 s to
14 s, because a guard too slow to run habitually is not a guard.

---

## 39. THE LOOP-CLOSURE DECISION LAYER — BUILT, GUARDED, NEVER FLOWN

**2026-09-24.** `arati_vision/anchor/loop_closure.py` decides when a bank
match may become a position fix, and `inekf.update_position` takes exactly what
it emits. **It is not wired into `lock_node` yet** — see "what is still
owed". What exists is the decision and its guards, pure and tested.

### The blocker found first: the machinery was unreachable

`lock_node` calls `bank.enrol(...)` with **no `position=`**, and subscribes to
no odometry at all. So every reference carries `ref_position=None`, and
`locate(near=…)` and the loop-closure path could **never** have fired — while
looking entirely healthy. The shipped bank has had this capability and no way
to reach it.

### What is claimed, and what deliberately is not

**Key point: Proximity, not displacement.** Resolving the homography's offset into
world x and y needs **yaw** as well as altitude, and a yaw error rotates the
fix into a confidently wrong place. So the fix is the *stored* position, and
the apparent offset is folded into **sigma** instead.

The bar is **100 inliers** (§24: far p50 9–16, near p50 76–192). `MIN_INLIERS`
is 15 — inside the far distribution, ample to follow a target, useless to
assert a position.

Every gate refuses **by name**: not a place · no stored position · below the
bar · reference too young · too little travel · among the newest 2 · **no
altitude** · no homography · offset too large. A closure that silently never
fires is indistinguishable from one that was never wired up, which is exactly
the state above.

**Warning: No altitude, no closure.** Pixels become metres only with a height above
the floor, and the barometer reports "not initialised" (§37). A constant there
would put a plausible number where a measurement is missing.

### A defect the test caught in my own module

The first `offset_metres` warped the **origin** — and `H @ [0,0,1]` *is* H's
third column, so it was precisely the `H[0,2]/H[1,2]` read the file forbids,
wearing a hat. The offset is now the displacement of the frame **centre**, and
a test proves a 30° rotation about the centre reads **0.00 m** where the naive
read would call it a large translation.

### What a closure does to the real filter — and the regime that matters

| | fix at the truth |
|---|---|
| position error | **4.547 m → 0.000 m** |
| yaw after a POSITION fix | **0.000°** |
| 200 repeats of one fix | variance unchanged to 4 figures |
| a fix 40 m away | **believed**, and covariance shrinks |

**Warning: But only when velocity is aided.** With depth and yaw alone, velocity
sigma reaches **21 m/s**, and there a position fix spends its innovation
**rotating attitude**: `_inject` corrects on the left, so `p ← dR·p + dp`, and
a 1.50 m error became **2.91 m on the far side**. `update_position` documents
this coupling at 0.18 rad; unaided it is far past that. Not a defect — the
vehicle's downward camera feeds `update_body_velocity_xy` — but it means **a
loop closure into an unaided filter can make things worse**, and the fixture
had to be the vehicle's regime before any of these numbers meant anything.

**Caution:** Depth and yaw aiding do **not** bound horizontal drift (sigma_x 2576 m
unaided, 2572 m aided): x and y are unobservable without a position or
velocity measurement. That is the case for loop closure, stated as a test.

### The trap that cost an hour: `install/` is not `src/`

A script that sources `install/setup.bash` imports
`install/…/arati_localization/inekf.py`; pytest imports `src/…/inekf.py`.
**They are different code** — the built copy does not cancel gravity the same
way, so the same fixture drifted 7.49 m under one and 1.50 m under the other,
and I chased a phantom numerical instability between them. **`src` is
authoritative; any bench script sourcing `install/` may be measuring stale
code.** Worth auditing every tool that does.

### What is still owed

**Warning:** `lock_node` wiring: subscribe to `/arati/odom`, pass `position=` and the
filter's own sigma at enrol, add a **whole-frame** `place:*` enrolment path for
the downward camera (the ~100 bar was derived on whole-frame references, so
ROI-cropping would repeat §25), and publish the fix on
`/arati/localization/fix` stamped with the **matched frame's** header.
Default **off**.
**Warning:** Truth tests on downward archive footage: a same-clip revisit must fire at
the revisit and nowhere else; a bank from clip A against clip B must give zero.
**Warning:** Neither of today's bags can test any of this: the vehicle has one camera, the
downward lock published zeros, and there is no altitude.

---

## 40. EVERY SENSOR'S ROLE, WRITTEN DOWN WHERE IT CAN FAIL

**2026-09-24.** "All the sensors are helping" is a claim, so it is now a test:
`test_every_sensor_is_accounted_for.py` requires each subscribed signal to be
either **used** (with the role named) or **excluded** (with the reason named).
Adding a signal without deciding its role fails the suite — the decision is
forced when the signal appears rather than remembered later.

### What reaches the filter

| signal | role |
|---|---|
| `/arati/imu` | prediction, 50 Hz |
| `/arati/state` | depth, yaw, attitude from the board |
| `vision/<cam>/velocity` | **the downward camera as a DVL** |
| `/arati/localization/fix` | position — prop resection **and now loop closure** |
| `/arati/localization/heading` | the latched earth-referenced heading |
| `/arati/demand` | the motion-model aid |
| `floor_grid_deg`, `lane_heading_deg` | **yaw drift bound from the floor** |

### Heading needs no magnetometer, and the design says so

Heading is taken as an **earth reference once at the start** and held by the
gyro. The magnetometer is not trusted — a hull full of thrusters is a poor
place to measure a magnetic field. What bounds the gyro is **the floor**: the
grid and the lane line, already subscribed. §37 measured the residual gyro
drift at **0.1 °/hour** with the board's own bias estimate removed, which is
what makes that affordable. A test pins it so the design cannot be quietly
changed.

**Caution:** Note the tension to keep in view: `connect` reports the board's heading as
**"ABSOLUTE magnetic from rev 4"**. Our *filter* does not depend on it, because
the latched heading and the floor geometry define the pool frame — but the
number on the board's own display is magnetic, and the two should not be
confused when reading telemetry.

### Excluded, each with a reason

`esc_rpm` (958/958 frames read exactly zero with nothing attached — a stopped
thruster is indistinguishable from a silent one) · `imu_rates` (a derived copy
of an input already used; feeding it back double-counts) · `distance_traveled`
(an integral of a rate already consumed) · `vis_range` and `target_pose` (about
a TARGET, not the vehicle) · `low_quality` (a flag, which belongs in a
measurement's sigma, not as a measurement).

### `floor_height` was the altitude we were missing

`flow_node` publishes it from the **tile grating** and deliberately refuses to
publish `pool_depth_m − |depth|` under that name, because a typed constant
minus a depth is not a measurement of the floor. The loop closure now prefers
the grating and requires it to be **fresh** (≤ 2 s); `pool_depth_m` remains as
an operator fallback that **says what it is**, once. With neither, every
closure is refused.

**Caution:** And the two are **different frames** — bottom-referenced altitude versus
surface-referenced depth. Fusing one as the other is the exact frame confusion
flagged in the prototype this idea was ported from, so `floor_height` scales
the closure and is **not** fed to the filter as depth.

### Configured WITHOUT launch plumbing — and why

Loop closure was first wired into `vision_pi.launch.py`. **`bringup` includes
`vision.launch.py`**, so it was unreachable from the documented mission
command — the fifth instance of this package's oldest defect (the lock ladder
in no launch file; `lock_s` held at 0; `position=` never passed; `device_path`
read and ignored).

> **Superseded 2026-11-18.** The side files `~/.arati/loop_closure.yaml` and
> `~/.arati/ladder.yaml` are gone. Loop closure and the ladder's bars are node
> parameters set under `nodes:` in `~/.arati/bringup.yaml`, which reaches the
> node whichever launch started it and refuses a misspelt key. Neither side
> file existed on the vehicle or the dev box when they were removed. The
> no-launch-argument guard below still holds.

The node configures **itself** instead: `~/.arati/loop_closure.yaml`, the same
deck-editable pattern the course priors already use, with the constants as
defaults and an explicitly-set ROS parameter still winning. A test now fails if
`loop_closure` reappears in **either** launch file, because two sources of
truth for one switch is how they disagree. A malformed file degrades to
defaults **and says so** — silently ignoring an operator's edit is worse, since
they would watch for a change that never loaded.

### XFeat is already on both cameras

`ladder('forward')` and `ladder('downward')` both run with `anchor: True`, and
today's replay exercised both (`lock_node-4` and `-5`). What is new is that the
**downward** bank now feeds localisation rather than only the lock ladder.

---

## 41. THE LOOP-CLOSURE TRUTH TEST — THE BAR HOLDS ON REAL WATER

**2026-09-24.** `tools/studies/loop_closure_truth.py`, three real downward clips
(`octagon_1`, `octagon_Bottom`, `bin`), the shipped bank and the shipped
`consider()`. Two arms, because a closure has two opposite ways to be wrong.

### The arm that sets the bar: cross-clip

A bank built from clip A, replayed against clip B. **Every closure here is
false by construction** — the vehicle has never been in venue B's pool holding
venue A's map — so this needs no ground truth, which is exactly why the bar is
set from it.

```
worst FALSE closures, per bar, over all six ordered pairs
   15: 24     40: 2     60: 0     80: 0     100: 0     120: 0     150: 0
```

**Key point: Zero false closures at 60 and above. The shipped bar is 100**, clean with
**1.67× margin.**
**Warning: The 15-inlier TRACKING bar would have produced 24 false position fixes.**
That is the whole argument for a separate bar, measured rather than asserted:
§24 predicted it from the far-tail distribution, and this is it happening.

### The other arm: same clip, second half against a bank from the first

| clip | best inliers | closures at the shipped bar (of 40 probes) |
|---|---|---|
| `bin` | 686 | **11** |
| `octagon_Bottom` | 643 | **4** |
| `octagon_1` | 511 | **1** |

**Caution: A same-clip closure cannot be proven to be a real revisit** — there is no
ground-truth trajectory for this footage, and a revisit and an alias produce
the same evidence. So this arm reports a rate, not a verdict. What it does show
is that the bar is not so high that nothing ever fires.

### A defect in the test itself, caught by an impossible number

The first run reported `octagon_1: best=511` and **zero** closures at bar 40 —
impossible, since 511 clears 40. The cause was `EXCLUDE_NEWEST = 2` against a
**12-reference** bank: it removed indices 10–11, which for a clip probed just
after its bank was built are precisely the references the frames resemble. The
self-closure guard is right in production (a 64-slot bank grown over a run) and
wrong as a harness default, so the evidence arm now stands it down and says so.

**Caution: Worth carrying forward:** `exclude_newest` is a fraction of a small bank.
At 64 references it removes 3 %; at 12 it removes 17 % and the most relevant
ones. If a pool day starts with a nearly-empty bank, this is the gate that will
make it look like loop closure does not work.

---

## 42. POSE PRECISION: 640 IS 2.74× MORE PRECISE THAN 320 — AND §19 STILL STANDS

**2026-09-24.** `tools/studies/pose_precision.py`. A **known** homography is applied to
a real frame and the estimate compared against it, so truth is constructed
rather than borrowed — comparing 320 against 640 directly would measure
agreement and cannot rank them.

```
                n     mean      median     p90     (source-frame px)
320x240        64     3.21       2.43      4.70
640x480        64     1.17       0.98      2.04     2.74x more precise
```

Zero failures at either resolution, across three warp types (drift, rotate,
close) on `octagon` and `bin`.

**Key point: This does not contradict §19, and the pair together is the finding.**
§19 measured 640 **worse on RECALL** (33 inliers against 69 on murky water).
This measures 640 **better on PRECISION by 2.74×**. Both are true because they
are different questions — *how often does it match* versus *how exactly does it
match when it does* — and the plan flagged precision as unmeasured for exactly
this reason.

**What it implies:** the shipped 320 backend is right for the **lock ladder**,
where recall is everything and a coarse box still holds a target. It is the
wrong choice for anything **metric** — a 3.21 px corner error at 320 is a real
error in any range or position derived from it. A future metric path (PnP,
loop-closure offset) has a measured reason to run at 640, and now a number to
justify the cost with.

**Caution:** Measured on a **synthetic** warp of real frames. It isolates the estimator
from detection failure, which is the point, but it is not a water measurement
of end-to-end pose.

---

## 43. TIME TO CONTACT, FOR A VEHICLE THAT IS ITSELF MOVING

`arati_vision/time_to_contact.py`. The prototype solved
`|rel_pos + t·rel_vel|² = r²` exactly — a real quadratic, not `range/speed` —
and then assumed a **stationary observer**, which its own comment admits.

**Key point: One subtraction away**, because we have an ego-velocity it did not: the
downward camera, verified to **1.09 cm over 30 cm**. Subtract the vehicle's own
velocity and the answer is correct for the only case that ever occurs.

Measured consequence, pinned as a test: a vehicle closing at 1 m/s on a fixed
prop 10 m away has **TTC 9.5 s**; the stationary-observer form returns
**never**, because the prop is not moving.

**Warning: It refuses rather than extrapolating.** Below a closing-rate noise floor
the answer is "never", not a large finite number — a TTC of 900 s and "not
approaching" are different decisions, and a controller cannot tell them apart
if both arrive as floats. It also reports **closest approach** even when
contact never happens, because "will pass 3 m to the side" is what a standoff
decision needs, and a bare "never" throws it away. That case — a fast pass
alongside — is exactly what `range/speed` calls an imminent collision.

---

## 44. THE FLOW SCALE HAS TWO INDEPENDENT WITNESSES — AND THEY HAD NEVER BEEN COMPARED

`arati_vision/flow/scale_check.py`. Height above the floor multiplies **every**
flow velocity, so a 20 % height error is a 20 % velocity error integrated into
position with no symptom anywhere. We have two estimates that **share no
sensor**: the tile grating (`floor_height`) and `pool_depth_m − |depth|` from
the barometer.

**Warning: It reports; it does not pick.** A divergence says the two disagree, never
which is wrong — and `pool_depth_m` is the one nobody measures. The prototype
this came from flagged **its own** frame confusion here (bottom-referenced
altitude fused as surface-referenced depth); this module compares two estimates
of the *same* quantity and never fuses one as the other.

Discipline ported intact: weighted **median** (one grating misread must not
recalibrate every velocity), confidence from the **coefficient of variation**
(right shape for a ratio), a minimum sample count, and ageing so a calibration
cannot outlive its conditions. A pair with either side absent is **not stored**,
so the sample count cannot be met by data that cannot answer.

---

## 45. TURBIDITY AS CONFIDENCE CALIBRATION — BUILT, OFF, AND HONEST ABOUT ITS CONSTANT

`arati_vision/detection/confidence_calibration.py`. Detector recall swings
**29.2 / 72.7 / 68.3 %** across venues, so one shipped threshold cannot be right
in all three — and nothing in the stack knows which water it is in. XFeat's
match quality is a turbidity proxy computed on every anchor evaluation and
currently discarded.

**Warning: The risk is that a calibration invents confidence in exactly the conditions
where the stack can least check it.** So the gain is **capped at 0.15**, it can
never promote a detection the detector did not make (conf 0 stays 0), and with
no turbidity estimate it returns the input **unchanged** rather than treating
"unknown" as "clear".

**Caution: The gain is DECLARED, not measured.** Relating match quality to the recall
curve needs a labelled per-venue set we do not have. What *is* measured is the
recall spread that motivates it. **It ships OFF.**

---

## 46. THE APPROACH SETPOINT IS A BAND, NOT A MINIMUM RANGE

`arati_vision/approach.py`. §23 measured confidence against apparent size and
found it rises **0.260 → 0.521 and then falls** — very close, the prop overflows
the frame and context is lost. So a controller told to *minimise range* drives
through the best band and out the far side. The advisor can therefore say
**BACK OFF**, which is the half a "get closer" loop cannot express.

**Key point: Evidence accumulates across VIEWPOINTS, not frames.** Fifty frames from a
stationary vehicle are one observation seen fifty times, and multiplying their
likelihoods manufactures certainty from a single look. The bank already knows
whether the viewpoint moved (high inliers against the last reference = the same
look), so that is the gate: 50 identical looks leave the estimate at **0.5**.

---

## 47. ROUND 7 — XFEAT FINE-TUNED ON OUR OWN WATER, AND THE CANARY FLIPPED

**2026-09-24.** Every XFeat number this project has ever taken — the 4/4 murky
table, the ROOT-SIFT control, the INT8 survival — was **stock weights trained
on MegaDepth**: clear, natural, above-water imagery. This is the first
measurement with weights that have seen our water.

### The dataset — and it is the publishable part

**4 304 frames from 145 clips across six physical archives.** Built by
`tools/bench/xfeat_finetune.py`, which needs **no labels**: upstream's
`xfeat_synthetic` scheme warps each frame (homography + thin-plate spline) and
keeps the warp as exact correspondence ground truth.

**Key point: The second half is a physics model, not more jitter.** Beer-Lambert
per-channel attenuation `exp(-k·d)` — red removed fastest, blue last — plus a
backscatter veil that lifts the blacks. A brightness or contrast jitter cannot
produce that colour cast, and would teach the network the wrong invariance.
Randomising `k` and depth generates the turbidity range our archive does not
happen to contain. **Leaving the veil out** would make turbid frames merely
dark, which is the half contrast enhancement can undo — the easy half.

**Warning: `mirpur` was held out entirely**, verified by count (**0 mirpur frames in
the training set**), because the murky table's two hardest clips come from
there and our own detector recall swings 29.2 / 72.7 / 68.3 % across venues.

### The result at 2 000 steps, on the held-out venue

```
                       stock                    fine-tuned
mirpur_torpedo    [210, 133, 222, 41]  4/4   [272, 104, 175, 42]  4/4
mirpur_torpedo_1  [135,  91,  78, 11]  3/4   [130,  88,  86, 15]  4/4   
mirpur_gate       [245,  67, 296, 39]  4/4   [229,  52, 292, 40]  4/4
total passing            11/12                      12/12
```

**Caution: At 2 000 steps the canary appeared to flip** — `mirpur_torpedo_1` at +8 s
reading 15 where it has always been below the bar. **This was retracted the
same night; see below.** It did not survive a sweep of the other checkpoints,
and the training set turned out to be contaminated.

**Caution: Read this narrowly.** It is one column crossing by one inlier, at 2 000 of
12 000 steps. What it is *not* is noise: the arms are bit-identical on stock
weights (verified stock-against-stock), so the only difference is the weights.

### Three honest limits

1. **The scorer is the TORCH path, not the shipped ONNX one.** Absolute
   inliers here (`[210, 133, 222, 41]`) are not comparable to §19.1's
   (`[187, 64, 136, 26]`) — different post-processing. Both arms share one
   path, so **stock-against-tuned is valid and tuned-against-§19.1 is not.**
2. **Not re-exported or re-quantised.** New weights are a *new* quantisation,
   so §38's INT8 table must be **re-measured, not assumed** before any of this
   reaches the chip.
3. **One held-out venue.** `mirpur` is three clips from one day.

### RETRACTED THE SAME NIGHT — THE TRAINING SET WAS CONTAMINATED

Sweeping **every** checkpoint instead of reporting the best one killed the
result:

```
step:     2000   4000   6000   8000   10000   12000     (stock = 11)
canary:     15     10     11     10      10       8
passing:    12     11     11     11      11      11
```

**Key point: The canary DEGRADES monotonically with training.** The 2 000-step "flip"
was a lucky checkpoint, not a finding. Reporting it alone would have been the
most flattering number in the project — which is exactly the trap the sweep
exists to catch.

Widening the evidence (8 offsets × 6 references × 7 clips, n=336) shows the
shape:

| | median inliers | pass rate |
|---|---|---|
| held-out | 99.0 → 80.0 (**−19.0**) | 95.1 → 97.2 % |
| trained-on | 113.5 → 95.0 (**−18.5**) | 95.3 → 93.8 % |

**Warning: The median falls by ~19 on BOTH sets, near-identically.** That is not
overfitting — overfitting is better-on-trained, worse-on-held-out. Uniform
degradation points at the **data**, and it was there:

**1. 60 % of the training set was YOLO PREDICTION OUTPUT.** `Music/detect` is
92 `predict*` directories — footage with bounding boxes, class names and
confidences **burned into the pixels** (`octagon 0.86`, `shark_gate 0.92`).
Hard edges, pure hues and crisp glyphs are the easiest features in any frame
and **do not exist at inference**, so the descriptor spent capacity on
furniture. 2 440 of 4 036 frames.

**2. The Beer-Lambert range was physically absurd.** Sampling `k` and depth
independently gives `R/B = exp(-1.15 × 6) ≈ 0.001`. Measured over 20 real
clips, the archive's own range is **R/B 0.305 … 0.977**. The augmentation was
generating water **300× more red-starved than anything ever recorded**, on top
of footage already blue. It now samples the *target ratio* from the measured
distribution and derives the attenuation.

### AND BOTH AUTOMATIC CONTAMINATION DETECTORS WERE WRONG

Worth recording because the second failure repeated the first:

* **"saturated AND bright"** flagged **32 of 33** clips — including
  `torpedo_shark_up_3.mkv` and `bin_front_#2.mp4`, raw clips from the murky
  table. Bright turquoise pool water *is* saturated and bright: it was
  detecting water.
* **"long axis-aligned lines"** (YOLO boxes are rectangles) flagged 6 more.
  All six were **confirmed clean by eye**: pool tile borders, lane markers and
  wall edges are axis-aligned when the camera is level.

**Key point: The only verification that has ever worked here is looking at the
frames.** `tools/bench/footage_inventory.py` renders every clip; all 40 in
`raw_videos` + `2026` were verified visually. The defence is now structural —
the contaminated archive is **not read at all** — rather than a detector.

### The rebuilt dataset

Two sources only (`raw_videos`, `2026`), **balanced by (venue, date)** so 25
robosub clips cannot make the descriptor an August-2025 specialist, dry deck
shots excluded, and **Mirpur held out as a venue-and-date**, not a random
split — a random split would leak the same pool, day and water into both sides.

Verified groups: Mirpur 2025-06-29 · final_run 2025-07-31/08-02/08-03/08-06 ·
robosub 2025-08-12/13/14/16 · season 2026-07-09/07-12/07-13/09-22.
**R/B spans 0.382 … 0.977** across them.

### For the open-source community

The pipeline is the contribution, not the checkpoint: **a labelled-data-free
recipe for adapting a modern local feature to turbid water**, using synthetic
warps for correspondence and Beer-Lambert for domain shift, with a held-out
venue as the honesty gate. No public underwater feature-matching benchmark
does the venue split this way, and the failure mode it guards against —
overfitting to one's own pool — is the one every AUV team has.

---

## 48. THE STANDING RULE: NO CAPABILITY SHIPS UNREACHABLE

**2026-09-24.** A repo-wide scan for modules that **nothing imports**, excluding
nodes (launched, not imported), `console_scripts` entry points, and the
`missions/` tree (loaded dynamically by `missions/__init__.py`):

**Ten orphans. Five written today.**

| module | lines | state |
|---|---|---|
| `draw_strip.py` | 471 | pre-existing |
| `geometric_allocation.py` | 336 | pre-existing — **the hull mixer** |
| `hydrodynamics.py` | 294 | pre-existing |
| `continuity.py` | 280 | pre-existing |
| `nav_filter.py` | 138 | pre-existing |
| `estimator/thrust_model.py` | 107 | pre-existing (blocked on G2) |
| `time_to_contact.py` | 119 | **today** |
| `flow/scale_check.py` | 108 | **today** |
| `detection/confidence_calibration.py` | 85 | **today** |
| `approach.py` | 83 | **today** |

**Key point: This is the project's oldest and most expensive defect**, and the register
of prior instances was already long: the lock ladder built and in no launch
file · `lock_s` held at 0 so nothing read the ladder · the bank storing a
position nothing passed · `device_path` read and ignored · loop closure wired
into `vision_pi.launch.py` while `bringup` includes `vision.launch.py`.

**Warning: Every one looked finished.** Correct code, passing tests, and the
capability did not exist on the vehicle. It is invisible to every check except
one that asks "does anything import this".

### The rule

> **A capability module is either imported by something that runs, or it
> carries a written reason naming the consumer it waits for. There is no third
> state.**

Enforced by `test_no_capability_is_built_and_unreachable.py`: a module in
neither register fails the suite, and a DEFERRED module that later gets
imported must be promoted, so the register cannot decay into fiction.

**Caution:** Deciding at write time is the point — that is the only moment anyone knows
whether a consumer exists.

### Wired this session

`anchor/health.py` → `lock_node`, reporting **which** failure a lost match is:
a fouled port collapses the yield against *every* reference at once, a target
that left collapses only the one that used to win. Reported, not acted on —
its thresholds are declared, not measured.

---

## 49. TWO TRAINING RUNS KILLED SILENTLY — `/tmp` IS A RAM DISK

Two fine-tune runs died mid-epoch with **no traceback, no CUDA error and no
exit message**: the process simply vanished at step 1998 and step 326.

**Cause:** `/tmp` is a **tmpfs**, so the 2.7 GB dataset was living *in RAM* on
a 15 GB machine, while upstream's `AugmentationPipe` cached 3 000 images at
800×608×3 — about **4.4 GB more**. The OOM killer took the trainer.

**Warning: Batch size was never the problem.** VRAM peaked at **2.6 of 6.1 GB** while
the job was being killed for system memory. Raising the batch to use "the full
GPU" made it die *sooner*, because it is the wrong resource.

**The fixes, in the order they mattered:**

| change | effect |
|---|---|
| dataset to real disk (`~/arati_data`) | frees 2.7 GB of RAM; also **2.05 → 3.2 it/s**, since tmpfs pressure was throttling it |
| loader cache 3 000 → 1 200 images, reload 4 000 → 1 200 steps | ~2.7 GB less RAM, same variety per unit memory |
| batch 4 → 6 | **GPU 61 % → 78 %, VRAM 2.6 → 5.0 GB** |

**Caution: For every future training run on this box: never put a dataset under
`/tmp`.** It is 7.8 GB of RAM wearing a directory's clothes, and it fails by
killing the thing you are trying to measure rather than by refusing to store
the file.

---

## 50. HOW LONG A REAL GAP LASTS — THE NUMBER THE LADDER WAS NEVER SIZED ON

**2026-09-24.** `arati_vision/continuity.py` opens by stating that six
constants protect a target lock — the freshness ramp, `coast_s` (0.8),
`lost_grace_s` (1.0), `_STALE_LIMIT_S` (1.0), the Kalman `max_predict_s` (1.5)
and the tracker's `track_buffer` (5.0) — and that **every one is sized from the
detection RATE and from the others' ordering, not one from the quantity they
actually defend against.** It then says nothing in this repo has ever recorded
that quantity.

It has now. `tools/studies/continuity_from_bag.py` runs the module against the recorded
vehicle session (§36):

```
338 gaps over 253.3 s, 10 425 frames, 51.7 % presence, 21.3 Hz
    p50   116 ms      p90  1 124 ms      p99  3 044 ms      max  7 645 ms

gaps NOT covered by each rung
    freshness zero (0.20 s)   117     35 % of gaps outrun it
    coast_s        (0.80 s)    42        12.4 %
    lost_grace_s   (1.00 s)    37        10.9 %
    kalman predict (1.50 s)    23         6.8 %
    track_buffer   (5.00 s)     1         0.3 %
```

### The ladder's sizing is broadly VINDICATED — one rung is measurably tight

Read as coverage, the rungs land at 65 % / 87.6 % / 89.1 % / 93.2 % / **99.7 %**
of real gaps. That is a sensible escalation, and it was arrived at without ever
seeing this distribution — worth saying, because the honest outcome of a
measurement is often that the guess was good.

**Warning: The exception is the 0.20 s freshness zero: 117 of 338 gaps exceed it.**
A third of real losses outrun the rung meant to absorb the ordinary ones.

### What the measured distribution implies, per rung

| coverage | duration |
|---|---|
| 50 % | 0.12 s |
| 75 % | 0.33 s |
| 90 % | **1.12 s** |
| 95 % | **1.84 s** |
| 99 % | **3.04 s** |
| every gap | 7.64 s |

A ladder derived from the data rather than from itself would read roughly
0.33 / 1.12 / 1.84 / 3.04 / 7.64 s.

### NOT SHIPPED, AND THE REASON MATTERS

**These constants are unchanged.** The recording is a **person walking in and
out of a room**, not a prop in water. Gap *durations* are a property of the
subject and its occlusions, not of the detector's underwater performance —
so this sizes the constants against a real gap distribution, which is strictly
better than sizing them against each other, and it is **not a competition-water
number.** Retuning the ladder on it would be precisely the overreach three
other retractions today were about.

**What it does license:** the 0.20 s rung is worth re-examining the moment
water footage exists, and the method is now a one-line rerun against any bag.

### Three limits in this run

1. `track_id` is not published on `/detections`, so `switches = 0` is **the
   absence of a measurement, not a clean result**.
2. `reacquire` p50 is 148 ms but **max is 16 381 ms** — after one gap the
   detector did not produce three stable frames for 16 s. Worth a look;
   it is a single outlier and not yet a finding.
3. `jitter` max is **0.9686** — a box that moved nearly a full frame width in
   one frame, which with no track ids cannot be separated from a second person
   entering.

---

## 51. THE SAME MEASUREMENT ON REAL WATER — AND §50'S CANDIDATE IS WITHDRAWN

**2026-09-24.** §50 measured the gap distribution on a person walking in and
out of a room and shipped a five-constant candidate from it. Real underwater
footage, scored with the model that actually flies
(`gate_rescue_repair.onnx`, `tools/studies/continuity_from_video.py`), refutes four
fifths of it.

```
REAL WATER, real props, 45 gaps over 180 s
    p50 0.13   p75 0.20   p90 0.47   p95 0.53   p99 3.53   max 3.53 s

    octagon  (robosub)   96.6 % presence   12 gaps   max 0.53 s
    torpedo  (robosub)   88.9 %            26 gaps   max 3.53 s
    bin      (final_run) 98.9 %             7 gaps   max 0.20 s
```

### Two datasets, opposite biases, one agreement

| rung | person in a room | props in water |
|---|---|---|
| **freshness zero 0.20 s** | **65.4 %** | **66.7 %** |
| coast_s 0.80 s | 87.6 % | 97.8 % |
| lost_grace_s 1.00 s | 89.1 % | 97.8 % |
| kalman 1.50 s | 93.2 % | 97.8 % |
| track_buffer 5.00 s | 99.7 % | 100.0 % |

The person recording **over-states** long gaps — a person leaves entirely, for
seconds. The archive clips **under-state** them — the camera stays pointed at
the prop, which a mission does not. They fail in opposite directions and
**agree to within 1.3 points on the lowest rung**: a third of real gaps outrun
the reflex meant to absorb ordinary ones.

**Key point: That agreement is the finding.** The candidate shrinks from five changes to
**one**: `freshness_zero 0.20 → 0.47 s` (p90 in water). The other four are
right and stay.

**Warning: §50's candidate is WITHDRAWN.** It read 0.33 / 1.12 / 1.84 / 3.04 / 7.64 s,
sized on the person alone. In water p90 is **0.47 s** (p99 3.53 s is one gap of
45; corrected from "p99 0.47 s", issue #399), so coasting 1.12 s would hold a dead
target more than twice as long as nine real gaps in ten — and a coast that
outlives the target is how a vehicle steers confidently at nothing. Shipped
two commits before real footage refuted it.

### And a contaminated number caught before it was published

The first pooled run read `507 gaps, p50 0.01 s` and would have been written up
as *"real water says the ladder is generous"*. It was wrong: the Mirpur MKVs
report **fps = 250 and fps = 1000** — variable-frame-rate containers OpenCV
cannot time honestly — and they were **469 of those 507 gaps**. Every quantity
here is a *duration*, so a fictional clock does not produce small gaps, it
produces no measurement at all.

`continuity_from_video.py` now **refuses** any clip outside 5–120 fps and says
so. The Mirpur clips remain valid for everything **frame-based** (the murky
table, inlier counts); only their *time* axis is unusable.

### What water still has to settle

Both datasets are stationary-camera or walk-past. Neither has a **vehicle
turning away from a prop under its own control**, which is the gap process a
mission actually generates — and the one that decides whether 0.47 s is enough
or whether the upper rungs matter after all.

---

## 52. WHY THE FINE-TUNE FAILED: WE TRAINED AT A RESOLUTION WE NEVER RUN

**2026-09-25.** Round 7's second run, on the verified 4 834-frame set, was
scored across all eight checkpoints and read as another failure: the median
inlier count fell on **both** the held-out venue and the trained-on ones. Two
runs, two sets of weights, the same shape of result.

Then the same weights were scored at a **different input size**, and the sign
of the result flipped.

```
                              held-out            trained-on
  320x240  (we INFER here)   median  -4.5        median  -9.0    loses
  800x608  (we TRAINED here) median  +4.0        median  +8.5    wins
```

n = 144 held-out, 192 trained-on, one checkpoint (6 000), identical code path
for both arms.

**Key point: The fine-tune worked. It improved the descriptor at the resolution it was
trained at, and that gain does not survive the trip down to 320×240.**

### Why this was invisible for two runs

Upstream's `train.py` defaults to `--training_res 800,608` because upstream
infers near that size. We took the default and never questioned it, while our
shipped backend is **320×240** — chosen because §19 measured it as the better
operating point (stock itself scores median 99.0 at 320 against 68.5 at 800 on
the held-out venue). A convolutional descriptor's keypoint density and
effective receptive field both scale with input size, so weights tuned at
800×608 are tuned for a different feature geometry than the one that flies.

**Warning: And the first attempt to see this MISSED it.** A coarse "passing columns"
score (12 columns, stock already at 10–11) has a ceiling and read as scatter:
750 won at 320, 6 000 won at 800, everything else tied. The claim was made on
that metric and immediately withdrawn. The effect is only visible with the
wide metric — n=144 and a median — because that is the metric with the power
to resolve it. **A measurement that cannot detect the effect is not evidence
of absence.**

### What follows

Training now runs at `--training_res 320,240`, the resolution that actually
flies. Early signal is consistent with the diagnosis: the coarse-match head
reaches `acc_c0` **0.77** at 320×240 against 0.3–0.4 at 800×608 — it is
learning a geometry it will be asked about.

**Caution: Round 7 is NOT closed by this.** What is established is the *cause* of two
failures, not a win. The retrained weights must still beat stock **at 320×240
on the held-out venue**, and if they do not, Round 7 closes NO with the cause
understood — which is a better outcome than two unexplained failures.

### Settings that survived the search

| | |
|---|---|
| training resolution | **320×240** (was 800×608) |
| batch | **16** — 32 OOM'd at 8 %, 10 left the GPU at 43 % |
| loader cache | **1 200** images (3 000 is ~4.4 GB of system RAM) |
| lr | 2e-4 from stock weights, never from scratch |
| dataset | on **nvme**, never `/tmp` — see §49 |

---

## 53. ROUND 7 CLOSES **NO** — AND THE SCORER WAS THE DEFECT

**2026-09-25.** The 320×240 retrain looked like the win: all eight checkpoints
scored at or above stock, and the wide metric read held-out median **+17.0,
+9.5, +11.0**. Then the same weights were run through the **shipped** ONNX path
— `xfeat_onnx.py`, the code the vehicle actually executes.

```
                  stock                     fine-tuned
mirpur_torpedo    [189,  65, 134, 24] 4/4   [174,  54, 134, 36] 4/4
mirpur_torpedo_1  [ 69,  43,  51, 12] 3/4   [ 78,  43,  41,  9] 3/4
mirpur_gate       [195,  36, 237, 31] 4/4   [147,  53, 167, 32] 4/4
octagon           [182, 115,  73, 18] 4/4   [156, 102,  55, 25] 4/4
torpedo_clear     [355, 199, 121, 88] 4/4   [328, 206, 121, 91] 4/4

total inliers     2237                      2052        -8.3 %
passing columns   19/20                     19/20       identical
```

**Warning: No improvement. A small loss. Round 7 closes NO and stock weights stay.**

### The defect was my measuring instrument

`tools/studies/xfeat_finetune_score.py` drives the network with **its own** keypoint
extraction — top-k on the heatmap, nearest-neighbour descriptor sampling — not
`xfeat_onnx.py`'s NMS, bilinear sampling and reliability weighting. It was a
different algorithm wearing the same name.

**Key point: The tell was visible from the first run and I read past it.** The scorer's
stock arm reported `[210, 133, 222, 41]`; §19.1's recorded table, produced by
the shipped path, reads `[189, 65, 134, 24]`. Two stock numbers for one stock
model. I noted the discrepancy, attributed it to "different post-processing",
and kept using the scorer anyway — for two training runs and four checkpoint
sweeps.

**A control arm that cannot reproduce the recorded number is not a control
arm.** That check costs one command and would have caught this before either
retrain.

### What survives, and it is not nothing

- **§52's resolution finding still stands, and is now the explanation rather
  than a lead.** Training at 800×608 while inferring at 320×240 is a real
  mismatch; fixing it moved the scorer's numbers a long way. It did not move
  the shipped pipeline, which is what matters.
- **The dataset and its discipline stand.** 4 834 verified frames, balanced by
  venue-and-date, Mirpur held out by count, Beer-Lambert calibrated against the
  archive's own measured R/B. The contamination story (§47) is the durable
  part.
- **The ONNX export path now takes `--weights`**, so a fine-tuned checkpoint can
  be exported at all — previously it silently exported stock under any name.

### The rule this earns

> **Score through the shipped code path, or do not score.** A harness that
> re-implements the pipeline measures the harness. Before trusting any new
> scorer, make its control arm reproduce a recorded number — and if it cannot,
> that is the finding.

**Caution:** Four retractions in two days, and this is the only one where the *instrument*
was wrong rather than the data or the interpretation. It is also the most
expensive: two training runs, ~3 GPU-hours, and a published §52 that read as a
breakthrough.

---

## 54. 179 IDENTITY SWITCHES — AND WHY XFEAT IS THE FIX, NOT THE FAILURE

**2026-09-25.** Round 7 closed NO, so the question became: *if fine-tuning is
not where XFeat pays, where is?* The answer came from fixing a different
defect.

### The number that was hiding behind a wrong field name

`continuity.py` reported **`id switches: 0`** — read as a clean result. It was
scoring `/detections`, which carries no id at all, so zero was **the absence of
a measurement**. And `check_tracker.py:70` read `d.tracking_id`, a field
`vision_msgs/Detection2D` **does not have** (its fields are `header, results,
bbox, id`), so that shipped diagnostic raised `AttributeError` on the first
track of every run — a tool that only executes when tracks exist, and broke
exactly there. Both the node docstring and `tracking/PLAN.md` asserted
`tracking_id` was set; `_build_array` actually writes `d2.id = str(track_id)`.

Scored on `/tracks` with the real field:

```
    id switches: 179     over 253 s, one person, one room
```

### Why a motion tracker cannot fix this

ByteTrack and OC-SORT associate on **motion** — IoU plus a Kalman prediction.
Across a real gap the prediction decays and the overlap is gone, so a returning
target cannot be matched to the track it came from and a new id is minted.
That is not a bug in ByteTrack; it is the boundary of what motion can say.

### The SOTA names the fix and names the price

**BoT-SORT** unifies motion prediction with **appearance modelling** and
explicit camera-motion compensation "to maintain stable object identities".
**McByte++ (2026)** reports up to **+6.1 IDF1** from adding online
re-identification to a tracking-by-detection pipeline, training-free.

The standard objection is cost: *"a dedicated Re-ID embedding network... an
extra **15–25 ms per frame**"* — which is why embedded trackers skip it.

### We do not pay that price, because we already built the network

XFeat is **already loaded and already running** for the anchor rung —
**701 FPS** on the Hailo-8 (§38), sharing the chip with the detector for ~10 %
of its throughput (§32). The descriptor that re-identifies a *place* can
re-identify a *target*. **This is the one piece of the SOTA recipe we can
afford precisely because we built it for something else** — and it is the
answer to where XFeat pays, after fine-tuning said it was not the weights.

`tracking/reid.py`: a short-term appearance memory of identities that just
left, using **§25's measured 40-inlier identity bar** — not a new constant.

**Warning: The failure modes are asymmetric, so the gates are.** A missed
re-identification costs one extra id. A **wrong** one welds two objects into
one identity and every consumer downstream believes the target teleported. So
it refuses on: a weak match, a **1.5× margin** against the runner-up (two
identities matching moderately is exactly where a wrong merge happens, and an
absolute bar cannot see it), a different class label, a stale identity, or an
empty descriptor set. Every refusal is counted and named.

**Caution: Not yet wired.** It waits on `tracker_node` supplying crop descriptors at
track birth and death — a change to the tracker's hot path, whose rate must be
measured on the vehicle before it ships. Registered in the capability register
with that consumer named.

---

## 55. NEVER LOSING THE TARGET: THE CASCADE, AND THE ONE STAGE NOBODY ELSE HAS

**2026-09-25.** Three SOTA sources, read rather than cited, converge on one
architecture — and one of its stages is something this vehicle can do and a
surveillance tracker cannot.

| source | claim |
|---|---|
| Enhanced CenterTrack, 2026 | a **three-stage cascade** (Mahalanobis → IoU → centroid), each stage seeing only what the last could not match: **IDF1 75.5 → 82.5** |
| BoT-SORT | motion **+ appearance + explicit camera-motion compensation** "to maintain stable object identities" |
| McByte++, 2026 | **+6.1 IDF1** from training-free online re-identification |
| the standard objection | a dedicated Re-ID network costs **15–25 ms/frame** |

### The cascade is what makes appearance affordable

Re-ID on every track is unaffordable on an embedded budget. Re-ID on the
**handful that motion could not explain** is nearly free — and the cascade is
what produces that handful. `MAX_APPEARANCE_CALLS = 4` caps it even when the
detector fires on a cloud of silt.

Combined with §54: XFeat is **already loaded** at 701 FPS on the Hailo, so the
stage everyone else pays 15–25 ms for costs us almost nothing.

### Stage 2 is not in any of those papers

BoT-SORT estimates camera motion by **fitting an affine transform between
images** — a surveillance camera has no other way to know it moved. This
vehicle does:

- the downward camera is a **verified velocity sensor** — 1.09 cm over 30 cm
- the board reports attitude at 50 Hz with **gyro bias already removed**
  (residual 0.1 °/hour, §37)

So ego-motion is **measured, not inferred from the very pixels whose motion is
in question** — two cues that do not share a failure mode. A target that
"moved" because the *vehicle* moved is explained before appearance is ever
consulted.

**Warning: And it is skipped, never assumed.** With no altitude there is no
metres-per-pixel, so `ego_pixel_shift` returns **NaN** and the stage does not
run. A vehicle that cannot measure its own motion must not claim it did not
move — the same rule as every other absent measurement here.

### Nothing is fabricated

A detection no stage explains becomes a **new track**, honestly. The ladder
already refuses to invent a position; the cascade does not change that, it
reduces how often the question has to be asked. Every outcome names the cue
that decided it.

**Caution: Not wired.** `tracker_node` calls its tracker library directly; inserting a
cascade changes the association hot path, and its rate must be measured on the
vehicle before it ships. Registered with that consumer named.

---

## 56. THE DETECTOR SEES THE TARGET DURING 100 % OF ITS OWN GAPS

**2026-09-25.** Measured on the recorded vehicle session (§36) — not on a
benchmark, not on synthetic data.

The literature says: project the target's expected position and **lower the
detection bar there**. Pose priors "shrink the search region around the
expected pixel location"; detection–tracking feedback means "when search
regions fall within predicted regions, the detector reduces the threshold";
ByteTrack recovers **low-score** boxes by matching them to tracklets.

**Warning: None of that was evidence for our pipeline.** The mechanism only pays if
weak detections actually exist inside OUR gaps, and only if they sit where the
target is. Both were measured.

### There is something to recover

```
10 425 frames over 253.3 s, acting threshold 0.50
gaps >= 0.2 s                          23     (5 523 frames inside them)
gaps containing ANY weak detection     23/23        100 %
gap frames with a weak detection      521/5 523       9 %
their scores            p50 0.247   p90 0.389   max 0.488
```

**Key point: The detector saw something in every single gap.** A "lost" target was not
invisible — it was **below the bar**.

### And it is where the target is, not scattered

**Warning:** *"Near the last sighting"* means nothing without knowing how near a **random**
box would be, so the same distance was computed against uniformly-drawn points:

| | weak boxes | random control |
|---|---|---|
| p25 | **11 px** | 145 px |
| p50 | **66 px** | 229 px |
| p90 | **198 px** | 393 px |
| within a 160 px prior radius | **84 %** | 28 % |

**Key point:** **3.00× more of the discarded boxes fall near the last sighting than
chance.** A region-aware bar admits targets three times faster than it admits
noise. Had the two distributions agreed, the mechanism would have been worse
than useless — feeding the tracker exactly the false positives the bar exists
to reject — and it would have been dropped.

### What is built

`tracking/visibility.py`: `project_world_target()` turns a remembered pool
position into an expected pixel using **bearing only** (a target's horizontal
pixel depends on its bearing, not its range — and range is what we are least
sure of). `region_conf_bar()` then applies the detector's own floor inside that
region and the strict bar outside.

**Warning: The bar is RAISED outside, never lowered inside.** Our HEF bakes an NMS
floor of 0.200 and nothing at runtime brings back what the chip already
discarded — so the honest implementation keeps the detector at its floor and is
stricter everywhere the target is not expected.

**Warning: With no prior, everything gets the strict bar.** An absent prediction must
never be read as a permissive one.

**Caution: Measured on a person in a room**, where "the target left the frame" is the
dominant gap cause. A prop that dims into turbidity may produce a different
weak-box distribution, and the 3.00× wants re-measuring in water. The tools
(`gap_recovery_potential.py`, `weak_box_locality.py`) run against any bag.

---

## 57. BEFORE THE MODEL RUNS: THE CAMERA IS ARGUING WITH ITSELF

**2026-09-25, live on the vehicle.** Every measurement in this repo — detector
confidence, XFeat inliers, the turbidity proxy, bank references — is computed
on pixels **the camera decided the values of**. Nobody had asked what the
camera's own automatic loops were doing to them.

Read from the real device:

```
white_balance_automatic      value=1     AWB running
auto_exposure                value=3     Aperture Priority, NOT manual
exposure_dynamic_framerate   value=1     the camera may change FRAME RATE
```

**Warning: Nothing in `arati_vision` touches white balance at all**, and
`exposure_dynamic_framerate=1` lets the camera silently drop frame rate in dim
water — while every rung of the lock ladder is sized in **seconds**, so a
halved rate halves how many detections fit inside `coast_s`.

### Measured, static scene, camera still

| | luma peak-to-peak | R/B peak-to-peak | fps |
|---|---|---|---|
| **auto** | **2.42** | 0.0000 | 35.4 (min 30.5) |
| **fixed** | **0.16** | 0.0000 | 35.3 (min 30.2) |

**Key point: Auto-exposure injects 15.5× more luma drift into a scene that is not
moving.** XFeat descriptors are intensity-derived, so a bank reference that
never moved still changes appearance frame to frame. That is noise entering
every intensity-derived number we take, from a source none of them account for.

### And the run answered a different question than it asked

**R/B is exactly 1.0000 with zero variance in both arms — the forward camera is
delivering MONO.** AWB is therefore moot on this camera: there is no colour to
balance. That is consistent with the standing finding that the forward camera
needs a colour variant, and it means the AWB half of this concern is
**unfalsifiable on the current hardware**, not disproven.

**Caution: The luma number is from a static indoor scene, which is the easy case.**
Under a moving vehicle in changing water, an auto-exposure loop has far more to
chase. The claim that it matters *underwater* is unmeasured, and
`tools/studies/camera_auto_loops.py` re-runs against any camera to settle it.

**Caution:** Also note `FIXED` read luma 59.55 against `AUTO`'s 119.27 — manual mode
inherited `exposure_time_absolute=157` and simply underexposed. A shipped fix
must set the exposure, not merely disable the loop;
`webcam.blur_capped_exposure()` already computes the right value and is the
place to do it.

### What this earns

**Key point: The class of question is the finding.** Every measurement so far has been
taken *downstream* of acquisition, and acquisition has its own control loops
with their own objectives — objectives that are not ours. Before trusting any
pixel-derived number, ask what the camera decided before handing it over.

---

## 58. THE MODEL-FREE RUNG THAT CANNOT EXIST — four families REJECTED, one reason

**2026-09-28.** The standing ask was a **third ladder rung that needs no model
and no training data**, on the Bumblebee reflex that redundancy beats
optimisation: their gate runs five pose sources, ours carries two, and both of
ours want the same physical thing — local image structure. If LK and XFeat die
on the same frames, the ladder has redundancy of **one** wearing the costume of
two.

The premise checked out. The conclusion did not survive contact.

### The premise: LK failure is an information failure, not an algorithm failure

155 boxes on a grid across four archive clips, binned by the grey-level
standard deviation of the patch, LK seeded then run 30 frames:

| patch std | boxes | corners found (p50) | LK survival (p50) |
|---|---|---|---|
| 0 – 2 | 30 | **98** | **0.12** |
| 2 – 5 | 65 | 23 | 0.36 |
| 5 – 10 | 21 | 22 | 0.91 |
| 10 – 20 | 20 | 23 | 0.83 |
| 20 + | 19 | 21 | 0.95 |

**Warning: `goodFeaturesToTrack` returns ninety-eight corners from a patch with two
grey levels of variation** — more than from a richly textured one, because
sensor noise in a flat region makes plenty of local maxima — and 88 % of them
are gone in 30 frames. Dead boxes carry **0.92 bits** of entropy; live ones
**1.58**. There is nothing in those pixels.

### Four families tried. All four failed, and all four said they had not.

| method | kind | result in the LK-dead regime |
|---|---|---|
| colour back-projection (HSV h+s) | generative appearance | **loses to a decoy box on 69 %** of gate.mkv frames; median margin **−0.049** |
| NCC template matching | discriminative appearance | peak **0.891**, margin over its own second-best **+0.005** — no uniqueness |
| ECC direct photometric alignment | dense, gradient, corner-free | converges on **17.6 %** of LK-dead boxes (40.4 % overall); correlation 0.324 there vs 0.804 where it works; 6.1 ms/patch |
| vanishing point (least-squares null vector) | geometry | gate.mkv: **no VP in 200 frames**. octagon_Bottom: VP at **(−19532, −25301)**, frame-to-frame jitter **20 227 px** p50 |

### The finding that is worth more than the rung would have been

**Every one of the four reported high confidence while being wrong.** NCC
returned 0.891. The vanishing point's singular-value quality read **0.958**
while the point itself moved twenty thousand pixels between frames. The colour
rung's back-projection peak saturated at 1.00 on the very clip where a decoy
beat it. A quality number computed *by* a method, *from* the same data it just
fit, is not independent evidence — and in our water all four are uninformative.

That is the general lesson, and it is the reason the two-snap control in
`anchor/geometry.py` exists: **the only trustworthy check is a second
observation, not a self-reported score.**

### The bar

**Warning: No appearance-based rung may be proposed for the LK-dead regime again
without first showing it beats a decoy box on real footage.** The failure is
information-theoretic, not algorithmic; three independent method families
(generative, discriminative, direct) confirm it, and the fourth shows geometry
from a single forward camera does not substitute.

**Key point: What shipped instead is a refusal.** `Follower.reset()` now rejects a patch
below **2.0** grey levels before running the corner detector — the
highest-precision operating point measured (19.4 % refused, **86.7 %** of those
genuinely untrackable, against 49.7 % / 64.9 % at a bar of 4.0). The ladder now
learns at seed time what it used to discover thirty frames later while holding
a box it believed in.

**Caution: Population caveat, stated:** those 155 boxes are a grid, mostly water and
wall. A real detection box sits on a prop and is textured, so 19.4 % is an
upper bound on the cost measured on the worst possible sample. The cliff is
what transfers, not the rate.

**Key point: Where the real redundancy already is.** The model-free navigation layer
exists and is wired — it is just not a *tracking* rung: the tile grating (floor
height and heading), `pool_lines` (lane heading, 0.17°), optical flow velocity
(verified 1.09 cm over 30 cm), and the barometer. All four need no model and no
training data. The honest gap is that they are **downward-camera instruments**,
and the forward camera has no model-free equivalent — which is exactly what
this section measured and could not close.

Harness: `tools/studies/rung_independence.py` — asks whether two rungs fail together,
printing the joint failure rate beside what independence would predict.

---

## 59. THE VEHICLE SHIPS THE HALLUCINATING GATE MODEL, AND THE GOOD ONE IS ON DISK

**2026-09-28.** B-59 recorded that `gate_rescue_repair` claims a gate on
**90.8 %** of gate-free frames at the shipped bar, drawing half-frame boxes
over empty turquoise at 0.44–0.56, with **+0.0 points** of separation between
gate-present and gate-absent footage at both 0.15 and 0.30. That defect has
been open since 2026-09-25 and is the blocker on `tracking/presence.py`.

**Key point: B-59 IS MODEL-SPECIFIC, AND NOBODY RE-CHECKED IT AFTER B-60 WAS RESOLVED
BY SWITCHING MODELS.** Re-run today with `tools/studies/negative_clip_check.py`, same
clips, same tool, `gate_sharks.pt` instead:

| bar | worst positive | worst negative | separation |
|---|---|---|---|
| 0.15 | 100.0 % | 40.8 % | **+59.2 pts** |
| 0.30 | 100.0 % | 15.8 % | **+84.2 pts** |
| 0.45 | 100.0 % | 3.2 % | **+96.8 pts** |
| 0.60 | 100.0 % | 0.2 % | **+99.8 pts** |
| 0.75 | 100.0 % | 0.0 % | **+100.0 pts** |

Against `gate_rescue_repair`'s **+0.0 at every bar measured**. Same venue, same
negatives, same instrument.

**Warning: AND THE VEHICLE LAUNCHES THE BAD ONE.** `vision_pi.launch.py:86` and
`bringup.launch.py:160` both declare `fwd_model` default
**`gate_rescue_repair`**. `gate_sharks.pt` and `gate_sharks.hef` are both in
`src/arati_vision/models/`, compiled and ready, and nothing points at them.

**Caution: IT IS NOT A ONE-LINE SWAP, and that is why it has not happened.** The two
graphs carry different class sets:

    gate_rescue_repair   gate · rescue · repair
    gate_sharks          gate · shark · shaw_fish

Switching the default silently drops `rescue` and `repair`, which missions name
(`mission-cookbook.md:1633`). So the choice is between a gate detector that
works and two other classes, and it must be made deliberately rather than by a
default nobody revisited.

**Key point: THE THIRD OPTION IS ALREADY BUILT AND EMPTY.** `detector_dual_node` takes
`models` (plural) and runs several graphs off ONE decode — Bumblebee reflex 5,
"single multi-model YOLO node: one subscription and one decode feeding both
models". `vision_pi.launch.py:88` declares `fwd_models` with
`default_value=''`, wires it through at line 428, and documents the syntax in
its own header at line 100. **The capability ships, the plumbing is complete,
and the argument is blank.**

### The bar

**Warning: No gate mission may run on `gate_rescue_repair` alone.** The model that
detects gates on this footage is `gate_sharks` at a bar of **0.30 or above**;
0.45 buys +96.8 points for no measured loss on the positive clip.

**Caution: `rescue` and `repair` still need a model**, so the resolution is
`fwd_models:=gate_sharks,gate_rescue_repair` with the gate class taken from the
first — not a swap, and not the status quo.

**Caution: Per-frame rate on named clips, not recall.** A frame where the prop is out
of view counts against the positive column, so 100 % positive means the clip is
gate-dominated rather than that recall is perfect. Confirm by rendering boxes
before believing either column.

### Right: RESOLVED the same day, and not the way this section proposed

The operator's call was to **retire `gate_rescue_repair` outright** rather than
run both. `gate_sharks` is now the default on both launch paths and the weights
are at `~/models/retired/`, so the `fwd_models:=gate_sharks,gate_rescue_repair`
form prescribed above is no longer available — read it as history.

**Warning: AND THE SWAP WAS INITIALLY WRONG IN A WAY THE SEPARATION TABLE HIDES.**
The model changed and `conf` did not: both launch files still defaulted to
**0.15**, where `gate_sharks` measures a worst negative of **40.8 %** — not the
3.2 % at 0.45 that justified the whole change. The sidecar said
`recommended_conf: 0.45` and **nothing read it**; `bringup_check` only prints
it, so the preflight went green quoting a bar no launch applied. Found by a
fresh-context review, not by the tests. Both defaults are now 0.45, and
`at_0_15: [100.0, 40.8, 59.2]` is recorded in the sidecar — **omitting the
flown bar while keeping the flattering ones is the absent-number pattern.**

**Caution:** Two live missions (`task_gate`, `pool_day_practice`) were also left steering
on `rescue` by the same substitution; see the note in `CLAUDE.md` §9 and
`test_missions_only_name_classes_a_model_emits.py`.

---

## 60. COLOUR IS NOT A RUNG, EVEN WHEN THE RULEBOOK FIXES IT — built, measured, DELETED

**2026-09-28.** The SAUVC rulebook names the colour of eight of the eleven
props — "orange in color", "red in color", "striped red and green markings on
port and starboard sides respectively". Those are published worldwide
constants, like the World Aquatics lane geometry `pool_lines.py` already
exploits, so a chromatic detector would need **no model, no training set and no
venue calibration** — and the main gate's red/green would resolve port from
starboard, a geometric ambiguity a class-only detector structurally cannot
answer.

It looked like the model-free rung the ladder wants. It is not.

### What the ground truth says

Labelled SAUVC sim frames, prop chromaticity minus the SAME FRAME's water, in
CIE Lab a*/b* (not HSV — hue is undefined at low saturation and wraps, which is
how the section 58 histogram rung fooled itself):

| class | n | Δa* | Δb* | distance | worst decile |
|---|---|---|---|---|---|
| **orange_flare** | 47 | **+12.0** | **+18.0** | **22.2** | **10.3** |
| target_mat | 56 | +0.0 | +5.8 | 5.8 | 1.4 |
| flare_blue | 56 | −1.0 | −4.0 | 5.0 | 3.0 |
| flare_yellow | 20 | −4.0 | −2.0 | 4.5 | 2.2 |
| flare_red | 8 | −0.5 | −2.0 | 2.1 | 2.0 |
| final_gate | 61 | −1.0 | +0.0 | 1.0 | 0.0 |

Only the orange flare separates, and the physics says why: pool water sits
blue-green, orange is the chromatic opposite, and it is the one prop that is
both saturated and opposed. **Red dies to absorption within ~2 m. Blue matches
the water it floats in. The gates are thin structures whose box is mostly
water.** So seven of the eight rulebook colours are not usable at all.

### And the eighth does not survive a second venue

A blob-labelling implementation found the flare on **0/60** frames: on a
surface view the sky is warmer than the water, so a whole-frame reference sat
between them, the mask lit every cloud, and the true flare merged into a region
spanning the frame. Fixing the reference to the lower half and rejecting
frame-wide regions got **10/60**. A column-profile form — the physically right
instrument for a floor-to-surface column, taking the median down each column so
a partial-height cloud cannot score — finally worked:

| sim run | peak | margin over the 95th column | column jitter p90 |
|---|---|---|---|
| gate_approach | 26.1 | **20.2** | 6 px |
| sim_murky | 6.6 | **0.8** | 13 px |

**Two runs of the same simulator, and the margin collapses from 20.2 to 0.8.**
If it cannot survive a change of sim lighting it cannot survive sunlight, depth,
time of day or turbidity — the four things that move underwater colour most, and
none of which the rulebook fixes. The rulebook fixes the paint, not the photons
that reach the sensor.

### The bar

**Warning: Colour may not gate, filter or steer anything on this vehicle.** It may be
reported as a diagnostic beside a measurement that does not depend on it.
`arati_vision/chromatic.py` was written, measured and **deleted** rather than
shipped behind a default-off switch, because a switch invites someone to turn
it on at a venue where nobody re-measured.

**Caution: The direction survives even though the magnitude does not.** Orange is
+a*, +b* against pool water in every run measured. If a future pool session with
an orange flare in frame establishes a stable margin, `tools/
chromatic_prior_check.py` is the harness that re-derives it against labels.

---

## 61. REDUNDANCY IS NOT UNCONDITIONAL — the ensemble was measured and not chosen

**2026-09-28.** Bumblebee reflex 1 says "when you cannot pick a threshold, RUN
BOTH". We ship two graphs that detect `gate`, so the intersection was measured
rather than assumed (`tools/studies/cross_model_gate.py`, conf 0.30, IoU 0.30, 250
frames per clip, one positive and two negative clips):

| | worst positive | worst negative | separation |
|---|---|---|---|
| `gate_sharks` alone | 60.4 % | 6.4 % | **+54.0 pts** |
| `gate_rescue_repair` alone | 54.8 % | 41.2 % | +13.6 pts |
| both, boxes agreeing | 45.6 % | 2.4 % | +43.2 pts |

**Warning: The ensemble is worse than the good model alone.** The AND removes 4.0
points of false positive and costs **14.8 points of true detection**, because
an intersection inherits the misses of its weakest member — and
`gate_rescue_repair` is not a peer, it is a model with +13.6 points of
separation against +54.0.

### The bar

**Key point: Run both when the sources are COMPARABLE. Run the better one when they are
not.** Redundancy pays for uncorrelated errors of similar size; against a much
weaker source the intersection is a recall tax. Measure the pair before
committing, which is what this tool is for.

**Caution:** This does not weaken reflex 1 — Bumblebee's five gate estimators are five
*good* estimators. It bounds it.

---

## 62. TIME-TO-CONTACT FROM SCALE — the metres cancel, and the noise does not

**2026-09-28.** `time_to_contact.py` has sat orphaned since it was written, and
its stated blocker is that its inputs are METRES — a relative position and two
velocities — which a monocular vehicle with no DVL does not have.

**Key point:** The literature's form does not need them. TTC is *"the ratio of an object's
visual scale to its rate of expansion over time"*, `tau = s / (ds/dt)`, and the
metres cancel by construction. **We already compute that scale in three
independent places and discard all three**: the follower's similarity fit
(`FollowResult.scale`), the anchor's homography (`AnchorPose.scale`), and the
flow's `PlanarMotion.scale_rate`.

### Measured on a real approach, and it is not ready

`gate.mkv`, 600 frames, `gate_rescue_repair` at 0.35, tau from the detector's
own box height (the honest reference, since the follower's scale is pinned at
1.0000 whenever detections are continuous — it never runs):

| | |
|---|---|
| tau, p50 | **2.5 s** |
| tau, p10 | 0.8 s |
| positive tau | **299 of 600 frames** |
| frame-to-frame \|Δtau\|, p50 | **2.4 s** |
| frame-to-frame \|Δtau\|, p90 | **27.2 s** |

**Warning: The frame-to-frame swing is as large as the value.** A tau of 2.5 s that
moves 2.4 s between frames is not a time, it is noise with a unit. And half the
frames give a negative tau because the box is shrinking — which is correct
(the target is receding) and means any consumer must handle "not approaching"
as a state rather than as a large number.

This is the same shape as the per-frame plane tilt in `anchor/geometry.py`
(p90 swing 39°), and that module already records what smoothing buys there:
**smoothness, not accuracy** — two independent snaps still disagreed by 17.5°
at p90 after a 31-frame median. A filtered tau would look excellent and be
reference-dependent in exactly the same way.

### The bar

**Caution: The scale-based form is the right one and it is NOT wired**, because a
filter that makes tau usable has to be validated against something, and nothing
here measures true time-to-contact. `time_to_contact.py` stays deferred, with
its blocker CORRECTED: not "we have no metres" (we do not need them) but "the
per-frame scale rate is too noisy and no ground truth exists to tune a filter
against".

**Key point: What would close it:** one pool run approaching a fixed prop at a known
constant speed from a known start range. That makes true tau a straight line
and the filter a fit rather than a guess. It belongs on the first-pool list.

**Caution: And a side finding worth its own line:** `Follower.scale` reads exactly
1.0000 at p10, p50 and p90 across 600 frames, because a continuous detector
re-seeds every frame and `step()` never runs. Every measurement of the
follower's scale must therefore be taken across a real DETECTION GAP, not a
clip where the detector is healthy.

---

## 63. THE APPROACH BAND MATCHED NO CLASS — RETRACTED, a citation around an invented number

**2026-09-28.** `approach.py` shipped `BAND_LO = 0.25, BAND_HI = 0.45` and
cited section 23 for it. Section 23 is real and its measurement is sound — but
it measured confidence against **sqrt of box area in PIXELS**, reported by
quartile, and this module compares **`box_height / frame_height`**. Different
quantities, no recorded conversion between them. The citation pointed at a real
section wrapped around a number that section never states.

Re-measured in the controller's own unit (`tools/studies/approach_band.py`: four
archive clips, 13 668 detections, `gate_rescue_repair` ONNX at conf ≥ 0.05,
binned by box_h / frame_h):

| class | n | peak bin | mean conf at peak |
|---|---|---|---|
| gate | 7 588 | **0.45 - 0.60** | 0.263 |
| rescue | 1 729 | **0.10 - 0.20** | 0.278 |
| repair | 4 351 | **0.80 - 1.20** | 0.526 |

**Warning: The shipped band matched none of them, and the three disagree by a factor
of five on where to stop.** For `repair` it was wrong in the exact way the
module exists to prevent: confidence rises all the way to the frame edge, so
0.25-0.45 would have commanded **BACK OFF from the best view the detector ever
gets**.

**Caution:** `repair`'s upper bound is "we never saw it get worse", not a measured fall.
**Caution:** Class bands belong to ONE graph; re-run the tool when the model changes.

### The bar

**Key point: The band is per class, and a class with no measurement gets no advice.**
`advise()` takes the class name and returns HOLD with a reason naming the tool
for anything not in the table — never a default, because a default is what was
wrong.

**Warning: And the general rule, which is why this entry exists at all:** a citation
is not a measurement. Section 23 was cited correctly and the number was still
invented. `test_shipped_constants_match_the_ledger.py` now compares shipped
constants against the digits recorded here, in both directions — it was written
after this and **caught this entry missing on its first run**.

---

## 64. THE LOOP-CLOSURE EVIDENCE WAS MEASURED ON A FILTER IN FREE FALL — RETRACTED AND RE-MEASURED

**2026-09-30.** `test_loop_closure_bounds_drift.py` set `ACCEL = [0, 0, +9.80665]`.
`RIEKF.predict` computes `a_world = R @ a + GRAVITY` with `GRAVITY = +z` because
world z is **down**, so a level stationary hull reports **`-9.80665`**, which is
what `_board_at` in `test_localization_node.py` has always used. `+9.80665` is
**2 g downward.**

| | the fixture as it stood | a level hull |
|---|---|---|
| depth `z` after 20 s | **3 913.98 m** (analytic 0.5·19.6·400 = 3 921) at **391 m/s** | **−0.0000008 m** |
| depth updates rejected | **198 of 200** | **0 of 200** |
| along-track error | 4.547 m | **0.99999 m** = `FLOW_BIAS × SECONDS` exactly |
| NIS lockout breaks | **14** (depth) | **0**, in every channel |

**Caution: `test_the_setup_actually_drifts` passed throughout.** It asserted
`_err > 1.0` and only ever looked at x, so it certified a 2 g free fall as "a real
drift" for as long as the file existed. It now pins the analytic value and asserts
`|z| < 0.01` with the reason named.

### The two bars this overturns

| retracted claim | re-measured, level hull |
|---|---|
| a repeated identical fix leaves position variance *"unchanged to four figures"* | **pos_var 0.170803 → 0.005235 over 200 repeats — 33×.** Measured at 1/2/5/10/50/200 repeats: 0.170803 · 0.091136 · 0.039978 · 0.022317 · 0.007954 · 0.005235 |
| a closure **50 m** wrong is believed | at 50 m the chi-square gate **rejects** it. Accepts **0.5–4.0 m**, rejects from **5.0 m**; an accepted 4 m fix takes pos_var **2.0365 → 0.0256, 80×** |

**Key point: The conclusion is unchanged and the reason is better.** The gate catches the
absurd closure and waves through the **plausible** one — the only kind a real
place-recognition false positive produces. So the age and travel gates in
`loop_closure.py` are **load-bearing**, not defensive decoration: they are the
only thing between one recognised place and a filter 33× more certain than its
evidence.

**Closure residual, for the record:** sigma 0.30 against pos_var 2.04 gives the
measurement ~87 % of the weight, so 1.000 m of drift becomes **0.082 m** of
residual — not zero, and it should not be. The old bar of `< 0.01` was met only
because the falling filter's P was enormous.

**Bar:** `|z| < 0.01 m` and along-track error within 0.01 m of
`FLOW_BIAS × SECONDS` before any other number in that file is quoted.
**Injection-verified:** restoring `+9.80665` fails three tests
(`57.4224 m of along-track drift, expected 1.0000 m`, `velocity is unobserved`,
`yaw moved to -10.662 deg`). Full read: **B-77**.

---

## 65. THE MIRROR-BRANCH TEST — slope 0 against slope 2, gated on its own standard error

**2026-10-01, issue #55, B-81.** A planar target's two PnP branches, expressed in
the world (pose yaw + hull yaw) and regressed against the world bearing to the
target. Measured by projecting a fixed 0.30 m target 3 m away through a moving
camera into the shipped `solve_pnp`:

| case | bearing change | true slope | mirror slope |
|---|---|---|---|
| pure rotation, 8° | **0.00°** | undefined | undefined |
| 0.3 m lateral | 5.71° | 0.00 | **+2.00** |
| 0.6 m lateral (either way) | 11.31° | 0.00 | **+2.00** |
| 0.6 m, 10° pitch | 11.31° | 0.00 | +2.00 |
| 0.3 m, 0.5 px noise | 5.73° | 0.14 | 1.86 |

**`SLOPE_SE_MAX = 0.25`** — decide only when both slopes' standard errors are at
most 0.25, which puts 0 and 2 eight sigma apart. 200 seeds per cell, 10 frames,
lateral 0.1–0.6 m, corner noise 0.5–3.0 px: **0 wrong decisions in 16 000 trials.**
Decision rate scales with the evidence — 200/200 at 0.3 m / 0.5 px, 94/200 at
0.3 m / 1 px, 17/200 at 0.6 m / 3 px.

**Caution: Retracted alternative:** a fixed bearing-excursion floor. At 3.8° it still made
5 wrong decisions in 200 at 2 px. The noise, not the excursion, is what has to be
beaten, and the standard error measures exactly that.

**`MIRROR_SLOPE = 2.0`, `SLOPE_BAND = 0.5`** — the geometry and two standard errors
of it. **`LEGACY_RIVAL_MIN = 2`** — one-branch producers only: two frames agreeing
elsewhere are a second hypothesis, one is a stray; #55's failing case was a 7/3 split.

**Caution: Corner noise on real footage is unmeasured.** These numbers fix the rule's error
rate, not its decision rate on the vehicle — that needs the forward camera on a
textured target, translating.

## 66. THE SHIPPED GATE HEF WAS DEGRADED BY ITS OWN FINE-TUNE — level 2 lost 0.34 of confidence that level 0 kept (B-82, issue #47)

**2026-11-06, dev box, no Hailo device: the Dataflow Compiler's emulator.**
`tools/bench/hailo_int8_shift.py` runs an optimised `.har` as float
(`SDK_FP_OPTIMIZED`) and as INT8 (`SDK_QUANTIZED`) on the same frames and
reports the per-frame best-score drop over frames the float path scores
≥ 0.25. The criteria were written before the run (in the tool's docstring),
and a self-test recovers synthetic shifts of 0.00 / 0.03 / 0.08 to within 0.004.

Issue #47 asked whether the INT8 loss came from a DOWNGRADED optimiser. The
counterfactual is the same parsed `gate_sharks` graph and the same model
script (`conv54` at a16, NMS 0.05), with three optimisation settings. 200
frames per clip:

| build | `gate.mkv` (n=133) median / p90 | `torpedo.mkv` (n=76) median / p90 |
|---|---|---|
| level 0 (no QFT) | **−0.010** / +0.087 | +0.156 / +0.325 |
| level 2, QFT **off** | **−0.007** / +0.079 | +0.162 / +0.323 |
| level 2, QFT on: **the shipped `gate_sharks.hef`** (md5 `d331a9bd…`) | **+0.339** / +0.555 | +0.578 / +0.792 |

Float p50 is identical (0.638 / 0.124) in all three, so the float graph is the
same and only the quantised one differs.

**Warning: The full build is the bad one.** Its own compile log shows why. The
Quantization-Aware Fine-Tuning distill losses ROSE across epochs (conv47
0.128 → 0.244 → 0.260, conv51 0.111 → 0.256 → 0.231), and conv54 stayed
pinned at 1.000. The fine-tune diverged and nothing warned. The healthy
`gate_rescue_repair` build's QFT stayed flat (0.142 → 0.126). #47's guard
checks for a downgrade, and this build had none: 1038 frames, GPU, level 2.

**Independent corroboration from the chip.** On the vehicle, the composed
harness ran this HEF on archive gate footage at conf 0.45 and held the
detection rung **20 %** of the time (§28.6). The `.pt` detects on **100 %** of
gate frames at that bar (§ B-59 re-check). A 0.34 confidence drop below a 0.45
bar predicts exactly that kind of gap.

**Fix, built here:** `hailo_compile.py --finetune off` (level 2, everything but
QFT). The new build passes the new post-optimise guard at median **−0.013**
(p90 +0.044, n=64, held-out `gate.mkv`), md5 `3e9e15f0…`, provenance committed
beside the model. The old HEF is in `~/attic/2026-11-06/`.

**The guard:** after the optimise, `hailo_compile.py` scores INT8 against float
on frames it was NOT calibrated on. It refuses to compile above
`MAX_INT8_SHIFT` **0.10**, which sits between the healthy builds (−0.01 on the
emulator; 0.04–0.06 chip vs `.pt` on `gate_rescue_repair`) and the diverged
one (0.34). Fewer than 16 scored frames is reported as UNVERIFIED, not as a pass.

**Caution: The emulator is not the chip.** These rank builds against each other.
**Owed when the Pi is back:** `hailortcli parse-hef` (expect score threshold
0.050, 3 classes); the md5 on the vehicle; the composed harness re-run on the
same clip. The bar: detection-rung share well above the old 20 %.

**Caution:** `torpedo.mkv` holds no gate. Its float detections are B-60 false positives,
and the larger INT8 drop there reads as INT8 suppressing them. That is not a
reason to keep the bad build: it lost the true positives too.

**The other surviving build, checked the same way.** `sauvc_sim.hef` (md5
`07841cf5…`, HAR in `~/hailo/work`) was built at the REDUCED level 1 (QFT
skipped), which today's downgrade guard would refuse. On its own simulator
footage, 150 frames per clip, it loses a median **+0.022** (p90 +0.084, n=65)
and **+0.016** (p90 +0.071, n=148): healthy, inside the 0.10 bar. A reduced
level is a reason to measure, not proof of damage, and here it did no harm. It
stays. `bin_fire_blood.hef` matches no surviving HAR, so it can only be measured
on the chip or after a rebuild.

## 67. PLACING A PROP FROM SIGHTINGS — the hull's error enters once, and it is the one that matters

**2026-11-07, dev box, synthetic passes whose truth was chosen.** `prop_placement.place`
fuses several range-and-bearing sightings of one prop into a position and a covariance.
The scorer was written first (`test_prop_placement.py`): **coverage**, the fraction of
passes in which the true prop falls inside the reported 95 % ellipse. Each pass has ONE
hull offset and ONE heading bias shared by all its sightings, because that is what a
drifted pose does, plus fresh range and bearing noise per sighting.

| setting (2000 passes, 8 sightings each) | coverage of the 95 % ellipse |
|---|---:|
| hull σ 0.30 m, heading σ 1.5°, range σ 0.15 m, bearing σ 1.0°: **shipped** (hull error added once) | **0.958** |
| the same sightings, everything divided by the count (the naive average) | **0.336** |

Bar: coverage in [0.92, 0.995], and the naive ellipse below 0.60 so the scorer is shown to
tell them apart. Injection-verified: dividing the common term by n fails both this test
and the prior-disagreement test.

**Spacing beats position.** Two props placed from one pass share its hull error, so it
cancels in their difference: over 500 passes with hull σ 0.30 m, the median position error
was **0.356 m** and the median error in the 1.0 m spacing between them **0.019 m**. Bar:
spacing median below a third of position median. That is the number that decides a drop
between buckets one spacing apart.

`MIN_SIGHTINGS = 3` is not tuned: a sample covariance from two points is rank one. The 99 %
disagreement gate uses the exact 2-dof chi-square quantile, 9.210.

**Caution:** NOT MEASURED: real sightings. Range σ comes from the pinhole model with one pixel of box
noise (optimistic for a YOLO box, as `range_to` states), and the pose covariance is the
filter's own, which has never been checked against water truth. A placement is only as
honest as the covariance it is handed.


## 68. THE VEHICLE'S LOOPS HOLD THEIR RATES — and a relative sleep does not

**2026-11-07, Kutum (Pi 5, Ubuntu 24.04 `6.8.0-1065-raspi`, `preempt=full` by
default, `performance` governor, idle).** The scorer was the period error of
each loop against its declared period, and a deadline loop against a
relative-sleep loop doing the same work.

| loop | result |
|---|---:|
| `time.sleep(0.001 / 0.005 / 0.02)` overshoot, p50 / max | **0.055 / 0.061 ms** |
| rclpy timer 50 Hz (`MultiThreadedExecutor`, own callback group), period error p50 / p99 / max | 0.007 / 0.040 / 0.248 ms, **50.00 Hz** achieved |
| rclpy timer 20 Hz, same | 0.009 / 0.031 / 0.043 ms, **20.00 Hz** |
| rclpy timer 2 Hz, same | 0.005 / 0.225 / 0.225 ms, **2.00 Hz** |
| 50 ticks of 0.1 s with 2 ms of work: relative `sleep(period)` | **+105.5 ms** drift |
| the same on monotonic deadlines | **+0.06 ms** |

Bar: a periodic loop that does work runs on deadlines (`countdown`, the
motor-test keep-alive); a drain that only empties a buffer may sleep
relatively. The ROS timers need nothing: rcl schedules them on deadlines
already.

The clock, same day: RTC `rpi-rtc` on the official cell, charging at 3.0 V,
cell **2.906 V** (`vcgencmd pmic_read_adc BATT_V`), RTC and system clock
within **0 s** after network sync. `uvcvideo` stamps frames on
`CLOCK_MONOTONIC` with `hwtimestamps=0`, which is what `v4l2_mailbox` assumes.
Kept `systemd-timesyncd` over chrony: every duration here is monotonic, every
stamp conversion tolerates a step (`stamps.capture_monotonic`,
`ClockMap.STEP_*`), and untethered there is no time source to step to; the RTC
removes the hours-long first-sync step that made those guards necessary.
What "tolerates" means is pinned against chosen clocks in
`test_clock_steps_and_sim_time.py` (#529): a forward step only ages a frame, a
backward step past `SKEW_TOL_S` refuses it, and the one error toward fresh is a
backward step inside `SKEW_TOL_S`, bounded by it. A sim-time stamp is refused, so
nothing run under `use_sim_time` gains authority through this conversion.

**A half turn has no direction on the board.** A relative TURN aims at
`wrapPi(cur + angle)` and turns by the sign of `wrapPi(target - yaw)`
(`movement.cpp`). Simulated in float32 the way the ESP32 computes it, over
20 000 starting headings: `yaw_right(180)` turned clockwise **0.601** of the
time with no noise and **0.498** with 0.2 deg of yaw noise on the first tick
(0.500 at 0.05 deg, 0.498 at 1 deg); 170, 175 and 179 deg turned clockwise
**1.000** of the time. Bar: no relative leg reaches 180, so the facade splits
anything over `MAX_TURN_LEG_DEG` = 120 into equal legs
(`test_half_turn_has_a_direction.py`, injection-verified at 180).
NOT MEASURED on the board: the simulation reads the firmware's arithmetic, not
a turn in water.

**Caution:** NOT MEASURED: these loops under the full graph (vision + Hailo).
The idle numbers are the floor, not the bar for a loaded vehicle.


---

## 69. THE RESTART POLICY — two decided numbers, two derived, and the vehicle refuted my first camera design (2026-11-10)

`arati_runtime/launch_respawn.py` restarts every process bringup starts;
`arati_vision/cameras/reopen.py` reopens a camera that dropped off USB (B-110).
Which numbers are decisions, which are derived and which are measured:

| constant | value | kind | reason |
|---|---|---|---|
| `launch_respawn.MAX_RESTARTS` | **3** restarts | owner decision | enough to ride out a transient (a Hailo timeout, a USB re-enumeration); a fault that survives three tries is real, and restarting it for the rest of the run hides it. The camera reopen imports the same number |
| `launch_respawn.DELAY_S` | **2 s** | owner decision | long enough for a device to settle after its process dies, short against a run |
| `reopen.LOST_AFTER_S` | **3 s** | derived | `is_healthy()` already turns False 2 s after the last frame; a device that has just reappeared gets 3 s before it is opened. Measured below: a replugged Fantech opened cleanly on the first try after that wait |
| `reopen.RECOVERED_AFTER_S` | **30 s** | derived | ten times `LOST_AFTER_S`: health held this long after a reopen is a recovery, and the count of reopens in a row starts again. The limit is for a camera that will not come back; counting every drop since launch left the fourth recovered hub drop of a run blind for good (2026-12-01, when the vehicle went to four cameras with one on a powered hub). A device that manages one frame per reopen still uses up its three |
| `camera_node._WATCH_PERIOD_S` | **0.5 s** | derived | one `is_healthy()` call; 10 % of the ~5 s it acts on |

**Derived: a verb in flight during a restart reports LOST.** A vision verb
coasts `vision.lost_grace_s` = 1.0 s on a lost target, and the restart delay
alone is 2 s. So the verb ends LOST, which is what LOST exists for: the DSL
runs its fallback search, and the next verb finds the target once the detector
is back. "The mission keeps running" holds at the mission, not inside one verb.

**Measured: how long a vision restart is blind, on top of the 2 s delay.**
`tools/bench/restart_blind_time.py` (its `--self-test` reports a chosen delay within
+0.3 s, never early) started `vision_pi.launch.py paused:=false` five times
on Kutum, release `3af415d7`, forward Fantech only, no target in view:

| cycle | first frame | first detections message |
|---|---|---|
| 1 (cold cache) | 3.79 s | 3.76 s |
| 2 | 2.60 s | 2.60 s |
| 3 | 2.27 s | 2.33 s |
| 4 | 2.26 s | 2.52 s |
| 5 | 2.31 s | 2.53 s |

So one restart costs about **4.5 s** of blindness (2 s delay + 2.5 s), and
**5.8 s** worst. Not measured: the first *box* (no target was in view), both
cameras attached, and a restart under a loaded graph.

**Measured and REFUTED: the first camera reopen design.** On the vehicle, the
forward Fantech's lead pulled for ~10 s: the watch spent all three attempts at
5, 8 and 11 s after the unplug, each failing at once because
`/dev/arati_cam_forward` did not exist, and the camera stayed LOST after the
lead went back in. Two changes followed. An attempt now counts only while the
device node exists, so a pulled lead waits instead of spending tries. A reopen
must return the source kind it replaces, because the factory's fallback to the
OpenCV source (mailbox 16.9 ms against 396 ms, §3) would otherwise serve a
stale camera for the rest of the run. Re-run on the vehicle with the lead out
~55 s: `GONE` logged once, no attempt spent, one reopen after it came back,
v4l2 mailbox with kernel timestamps, **30.0 Hz with 0 dropped**. Logs:
`~/attic/2026-11-10/reopen_test/` on Kutum.

## 70. KUTUM IN THE HEALTH REPORT — the Pi and the Hailo-8 as one machine, graded by their own firmware (2026-11-10)

`arati_manager/kutum_health.py` puts Kutum in the manager's live health
report as four rows: `kutum.pi_temperature`, `kutum.pi_power`, `kutum.hailo`
and `kutum.disk`. Report-only, by the owner's decision. Pi throttling and disk
are graded by the preflight's own functions (`bringup_host._throttled_verdict`,
`_disk_verdict`), so the two cannot disagree.

| constant | value | kind | reason |
|---|---|---|---|
| `PI_SOFT_THROTTLE_C` | **80 C** | vendor | the Pi firmware begins throttling the cores here (raspberrypi.com, "Heating and cooling Raspberry Pi 5"); DEGRADED |
| `PI_MAX_C` | **85 C** | vendor | the Pi firmware maximum, where it throttles further; FAILED |
| Hailo zones | read from the chip | vendor | the Hailo-8 firmware reports its own limits; Kutum's chip said orange at **104 C** (hysteresis 99), red at **120 C** (116), throttling levels at 104 / 108 / 112 / 116 C stepping the NN clock 400 → 350 → 300 → 250 MHz. Nothing here retypes them |
| `SAMPLE_S` | **10 s** | decided | slow enough to cost nothing, fast against a thermal rise; `STALE_S` is three samples, so one slow read is not a fault |

**Why a thread, derived.** `vcgencmd` runs under a 3 s timeout, and 3 s is
`EXECUTOR_STALE_S`. Read in the health tick, one slow reading would withhold
the heartbeat and let the board's link-loss failsafe surface the hull over a
temperature. `test_kutum_is_in_the_health_report.py` holds a probe for 5 s and
requires the poll to return in under 0.1 s.

**Measured on Kutum**, the modules copied to `~/attic/2026-11-10/hosthealth/`
and run through `register` exactly as the manager does: `pi_temperature` 50 C,
`pi_power` `0x0`, `hailo` 39 C green at 400 MHz, `disk` 10.3 GB free (`df`
9.7 GiB). A poll of all four costs **0.08 ms**; one chip read costs 42 ms on the
sampler thread.

**Measured: reading the chip does not disturb the detector.** `interfere.sh`
in the same folder ran `vision_pi` (forward Fantech only) and read the chip
every **1 s**, ten times the shipped rate: forward detections held
**15.000 Hz** before and **15.000 Hz** during, over 32 reads (slowest 144 ms).
15 Hz is the camera's rate, so this shows the reads cost no frames; it does not
show the margin at a detector-bound rate. Idle, no thrusters, no target in view.

## 71. KUTUM'S CLOCK IN THE HEALTH REPORT — the RTC, and a wall clock that moves mid-session (2026-11-10)

A fifth row, `kutum.clock`, beside the four of §70. Untethered there is no
network, so the wall clock is whatever the Pi 5 RTC said at boot, and bags,
logs and the run folder are stamped with it. The doctor checks the RTC before
the hull is wet; nothing watched it during a session. The hazard the row adds
is not a wrong clock but one that **moves**: network time arriving when the
tether goes back on steps it, and wall-stamped records on either side stop
lining up. Monotonic stamps are unaffected.

| constant | value | kind | reason |
|---|---|---|---|
| `RTC_CELL_LOW_V` | **2.5 V** | decided | the doctor's bar for the RTC cell; below it the date may not survive a power-off. `test_the_cell_bar_is_the_doctors_bar` reads `kutum/doctor.sh` |
| `RTC_OFFSET_S` | **2 s** | derived | the kernel writes network time to the RTC every 11 minutes, so a synced pair agrees to a second; the doctor's bar |
| `CLOCK_STEP_S` | **1 s** | derived | movement of `time.time() - time.monotonic()` since start. A slew at the kernel's 500 ppm cap moves it 1.8 s an hour, which misaligns wall stamps as a step does, so both report; a 50 ppm crystal correction stays under it for an hour. Both cases are tests |

The move is remembered for the session: the bag recorded across it either way.

**Measured on Kutum**, the module run against the real `rpi-rtc`: cell
**3.00 V** (charging at 3.0 V), RTC within **0 s**, network time synced, row
OK. One probe **4.15 ms** on the sampler thread.


---

## 72. THE HELD RUNG — a weak box where the lock is: more accurate, and it failed its own safety bar (2026-11-10)

**The idea.** A box under the acting bar may *keep* a lock the bar acquired,
when it lands near where the lock already is. It is ByteTrack's second stage
inside the ladder (`Rung.HELD`, `lock_frames._held_from`), judged with
`visibility.region_conf_bar` against the lock's own centre at the radius
section 56 measured (a quarter of the frame width). It never acquires and never
resets the decay clock. The detector sends those boxes on `candidates`, which
only the tracker and the ladder read, never on `detections`.

**The scorer was written first** (`tools/studies/held_rung_score.py`, its
docstring). It replays the real `arbitrate` and `_held_from` over every box the
HEF emitted down to 0.10, with no follower and no anchor, so any change is
HELD's. Truth for accuracy is the detector's *next* box over the bar within
0.25 s, which is a later, independent observation.

Collected on Kutum through `gate_sharks.hef`, `act_conf` 0.45, 90 s per clip at
the clips' own timestamps (about 31 fps):

| clip | weak boxes | lock off | lock with HELD |
|---|---|---|---|
| `final_run/gate_back` (gate, hard) | 444 | detection 6.0 % | detection 6.0 %, **held 5.5 %** |
| `Mirpur/gate` (gate, easy) | 0 | detection 100 % | unchanged |
| `Mirpur/torpedo` (no gate) | — | lock 0.6 % | lock **2.2 %** |
| `Mirpur/torpedo_1` (no gate) | — | lock 0.0 % | lock 0.0 % |

| criterion | bar | measured | verdict |
|---|---|---|---|
| 1 accuracy | held error < carried error, ≥ 30 frames | **4.2 px vs 5.1 px**, 82 frames | **PASS** |
| 2 safety | lock on gate-free clips rises ≤ 1.0 point | **+1.6** on `torpedo` | **FAIL** |
| 3 value | detector-sourced lock rises on every positive clip | `gate_back` 6.0 → 11.5 %; `gate` cannot rise (no weak boxes) | **FAIL as written** |

**Falsifier:** `--shuffle` scatters every weak box at random. Criterion 1 must
fail, and it does: **114.7 px** against 4.7. The scorer measures locality, not
something else.

**The second variant, run the same day.** HELD may answer only after the lock
has had two strong detections (`lock_frames.HELD_MIN_CONFIRMS`). Scored on
clips this rule never saw, class `shark`, criterion 3 counting only clips with
weak boxes, as written above before the run:

| criterion | measured | verdict |
|---|---|---|
| 1 accuracy | **3.7 px vs 4.6 px**, 104 frames; falsifier 119.5 px | **PASS** |
| 2 safety | 0.0 % → 0.0 % on `octagon_1` and `bin_front_#2` | **PASS, and empty**: neither clip produced a strong false shark, so there was no lock to extend |
| 3 value | `torpedo_shark_up_1` had one strong frame, so its lock never had two | **FAIL** |

Rerun on the gate clips with the same rule: accuracy still holds (4.2 vs
5.1 px), and the gate-free `torpedo` clip still rises **0.6 → 2.1 %**. Two
confirmations did not fix it: the gate model takes the torpedo board's frame
for a gate again and again (B-60), so those false locks are confirmed many
times over. The fault is the model's identity, which no ladder rule can see.

**Warning: the negatives were checked by eye, and two were wrong.** The
Mirpur `torpedo` and `torpedo_1` clips were picked as shark negatives and
turned out to hold the shark torpedo board; rendering the boxes caught it.
Mirpur `gate` was dropped as a shark negative too: its strong shark boxes sit
on open water, but a shark sign is also in frame. Render before you score.

**Decision (owner, 2026-11-10): HELD ships ON**, `assoc_conf` 0.10 in
`vision_pi.launch.py`. It is more accurate than what it replaces in every run,
it cannot acquire, and it cannot add time: the decay still ends every lock
2.5 s after the last strong box. What it misses is the safety bar on a clip
where the model is already wrong about identity. 0.0 turns it off.

**On the vehicle, the real composition** (`composed_lock_harness.py`,
`gate_back`, 60 s, detector + ladder + XFeat on one Hailo-8 VDevice):

| `assoc_conf` | detection | held | follow | anchor | lost | `/detections` with a target |
|---|---|---|---|---|---|---|
| 0.0 | 8 % | 0 % | 23 % | 2 % | 67 % | 9 % |
| **0.10** | 8 % | **11 %** | 12 % | 2 % | 67 % | 9 % |

HELD takes its frames from FOLLOW, and `lost` does not move, which is the
design: a better position for the time the ladder already grants, and no
more. `/detections` is unchanged, so no weak box reached what the verbs steer
on. XFeat stayed at p50 16.6 ms on the chip.

**Caution:** the offline replay has no follower, so its "off" understates the
baseline. The table above is the follower comparison; the safety question it
cannot answer is still the gate model's identity on the torpedo board.

## 73. THE EXECUTOR — what delivering one callback costs, and what that is worth in a real node (2026-11-10)

rclpy's default executor rebuilds a wait set for every callback it delivers.
Jazzy's `rclpy.experimental.EventsExecutor` is told by the middleware when
something is ready. `tools/bench/executor_cost.py` runs one small node (a
100 Hz publisher and subscriber, four 10 Hz timers) under each executor in a
fresh process and divides process CPU by callbacks delivered.

**The bar, written before the first run:** against the single-threaded
executor on the same box, CPU per callback at most half, p99 latency no worse
than 1.5x, at least 99 % delivered.

Measured on Kutum (Pi 5, Jazzy, rclpy 7.1.11), 10 s each:

| executor | CPU per callback | process CPU | latency p50 | p99 | delivered |
|---|---|---|---|---|---|
| single-threaded (the `rclpy.spin` default) | 0.2507 ms | 6.0 % | 0.246 ms | 0.349 ms | 1.000 |
| multi-threaded | 0.5345 ms | 12.7 % | 0.425 ms | 0.529 ms | 0.984 |
| **events** | **0.0374 ms** | **0.9 %** | **0.049 ms** | **0.071 ms** | 1.000 |

Events passes: 0.15x the CPU and 0.20x the p99. The multi-threaded executor
fails its own comparison at 2.13x the CPU of the single-threaded one.

**The falsifier.** With `--work-ms 5` every callback burns 5 ms, so the
executor's share is small and the ratio must move toward 1. It did: events
0.91x, multi 1.09x. A ratio that survived real work would have meant the
bench measured something else.

**What it is worth in a real node is much less than the ratio.** The composed
vision graph (`tools/studies/composed_lock_harness.py`: camera, detector and
lock ladder in one process, `gate_sharks` on the `gate_back` clip, 45 s, twice
each, alternating):

| executor | detections | process CPU | XFeat p50 | rungs |
|---|---|---|---|---|
| multi-threaded | 29.9, 30.0 Hz | 108.3, 108.9 % | 16.81, 16.44 ms | identical |
| events | 30.0, 29.9 Hz | 99.2, 103.7 % | 15.40, 16.98 ms | identical |

The bar for this run, also written first: detection and lock rates at least
0.98x, CPU no higher, no error, exit 0. It passed. The saving is **5 to 9
points of one core** out of about 108: decode, pre-processing and
post-processing are the rest, and the executor never touched them. So the
per-callback figure is 6.7x and the node is about 7 % cheaper; both are true
and only the second is what the vehicle gets.

**Shipped.** `arati_runtime/spin.py` picks the executor for every node
main (`ARATI_EXECUTOR=events`, the default, or `classic`). Humble has no
events executor, so a dev box gets the classic one. The manager stays
multi-threaded on purpose: its action callbacks block for the length of a
move while telemetry and health keep ticking, and the events executor has one
thread. `test_every_node_spins_on_the_chosen_executor.py` refuses a node main
that calls `rclpy.spin` directly.

Not measured: the manager's own executor cost, and any run with thrusters or
a second camera.

## 74. JPEG DECODE — already on the fast path; half-size decode does not apply (2026-11-10)

The lead was that decoding MJPEG straight to half size saves CPU. The bar,
written before measuring: a decoder replaces `cv2.imdecode` in
`cameras/v4l2_mailbox.py` only if it is at least 25 % faster and returns the
same pixels.

Measured on Kutum on real frames from the forward camera (`v4l2-ctl
--stream-to`), 300 to 400 decodes each:

| decode | 640×360 (42 kB) | 1280×720 (135 kB) |
|---|---|---|
| `cv2.imdecode` colour (shipped) | **1.77 ms** | 6.84 ms |
| grayscale | 1.00 ms | 3.57 ms |
| half size, colour | 1.06 ms (320×180) | 3.76 ms (640×360) |
| PIL (libjpeg-turbo) to an RGB array | 3.02 ms | not run |

- The detector needs the full 640 px width, so a half-size decode of the
  shipped stream gives it half the pixels. Capturing 1280×720 to decode at
  half costs 3.76 ms for the same 640×360 the camera already sends at
  1.77 ms.
- The system OpenCV already decodes with libjpeg-turbo 2.1.5 and NEON
  (`cv2.getBuildInformation()`), pixel-identical to PIL (maximum difference
  0) and 1.7x faster than it. Thread count changes nothing (1.80 ms on one
  thread).
- The mailbox decodes only the frame a consumer takes, so the cost is per
  consumed frame: 5 % of one core at 30 Hz.

**Verdict: nothing to change.** No decoder cleared the bar. The one open
saving is the lock ladder, which works on a grayscale image: a gray decode is
1.00 ms, but the detector needs colour from the same frame, so it would be a
second decode, not a cheaper one.

## 79. THE COMPILED SCORE THRESHOLD IS A DEFAULT — the floor is set when the model is configured (2026-11-11)

B-58 and every note after it said a HEF's NMS score threshold is fixed at
compile time: boxes below it are dropped before the host sees them, and only
a recompile lowers it. That was inferred from `parse-hef` and from asking for
a lower `conf` on the host, never from the runtime. The NMS of a YOLOv8-family
graph runs in libhailort on the host (`engine=cpu` in the model script), and
`InferModel.output().set_nms_score_threshold` replaces the value when the
model is configured.

**Bars, written before the run** (`tools/bench/hailo_nms_floor.py`, whose
`--self-test` drives the verdict with a hard floor, a soft floor, a moved box,
a dropped box and a slow run):

| bar | what would falsify it |
|---|---|
| reach | no box with a score in [0.05, compiled) on a clip that shows the prop |
| identity | any box at or above the compiled value that differs between the two runs |
| cost | a median inference more than 5 % slower |

**Measured on Kutum**, HailoRT 4.24.0, 150 frames of the Mirpur gate clip,
three alternating rounds, while a compile was using two cores:

| graph | compiled | boxes at compiled | boxes at 0.05 | below compiled | confident boxes that differ | median ms compiled / 0.05 |
|---|---|---|---|---|---|---|
| stock `yolov11n` | 0.200 | 18 | 341 | **323** | **0 of 18** | 11.526 / 11.545 (+0.16 %) |
| `gate_sharks` | 0.050 | 150 | 150 | n/a | 0 of 150 | 9.589 / 9.573 |

Set to 0.01 the stock graph returned 2383 boxes with a lowest score of 0.011,
and set to 0.6 it returned none, so the call takes effect in both directions.

**Shipped:** `EMIT_FLOOR = 0.05` in `detection/hailo.py`. A detection graph
compiled above it is configured at it; one compiled at or below it is left
alone. `conf` and `assoc_conf` filter above it as before. A refusal from the
runtime keeps and reports the compiled floor.

**Changing it during a run.** The score floor and the overlap threshold are
both read when the model is configured, so a live change hands the configured
model back and configures it again. Bars written first: the output follows
the new values 20 changes in a row with no error and no growth in time, and
the detector is without a result for under 250 ms.

| graph | changes | output follows | release to first result, first four / last four | worst |
|---|---|---|---|---|
| stock `yolov11n` | 20 | yes, repeatably (651 / 426 / 0 / 161 boxes at 0.01+0.70, 0.01+0.30, 0.50+0.70, 0.05+0.95) | 88.0 87.6 86.2 85.3 / 88.6 86.8 87.0 85.5 ms | **89.1 ms** |
| `gate_sharks` | 20 | yes | 81.3 81.1 82.2 80.9 / 81.3 80.9 81.5 81.3 ms | **82.2 ms** |

Through the shipping `HailoDetector.update_nms` the first inference after a
change took 63.4 to 64.8 ms, and a floor raised to 0.5 and returned to 0.05
went 17 boxes, 0, 17. The first run of that check returned 0 at the end: the
change had raised the association floor with it and nothing lowered it again.
Fixed, and held by a test.

**Shipped:** `nms_floor` (0.05) and `nms_iou` (0.0, meaning as compiled) on
the detector node, live. A live `iou` is now rejected: it is read once when a
`.pt` model is built, and accepting it reported a change nothing made.

**What this does not change.** 0.05 is still the value to compile with: the
blocking diagnostic path does not lower it, and a graph that already carries
it needs nothing from the runtime. A segmentation graph has no NMS output and
is untouched.

**Not measured:** the 100-boxes-per-class cap, which a very low floor on a
many-class graph could reach, and a change made while a second model is
mid-inference on the same chip.

**Not measured:** a floor below 0.05, and the 100-boxes-per-class cap, which
a very low floor on a many-class graph could reach.

---

## 75. RECTIFY THE IMAGE ONCE AT THE CAMERA — not chosen: 4.68 ms a frame against a 4 ms bar, and points cost 3.7 microseconds (2026-11-10)

**The idea (issue #42).** Three consumers once read `CameraInfo.k` and ignored
`CameraInfo.d`. Remapping every frame in `camera_node` and publishing a
pinhole image with `D = 0` would make that mistake impossible.

**The bar, from the issue, written before the run.** `cv2.remap` on Kutum at
1280x720 BGR with `CV_16SC2` maps, 1000 frames: an added p95 above **4 ms**
kills it, and the lens is then removed from points per consumer, behind a
guard.

**Measured on Kutum** (Pi 5, system OpenCV 4.6.0, the downward lens's own
calibration, `alpha = 0`):

| frame | remap p50 | remap p95 | 8 points undistorted, p50 | HFOV in air, raw to rectified |
|---|---|---|---|---|
| 1280x720 | 4.61 ms | **4.68 ms** | 3.7 us | 63.82 to 64.15 deg |
| 640x360 | 0.96 ms | 0.97 ms | 3.7 us | 63.82 to 64.19 deg |

**Verdict: FAIL at the bar's resolution.** At the 640x360 the vehicle runs it
is 0.97 ms, which at the downward camera's 210 Hz is a fifth of one core spent
on pixels no consumer measures. A consumer measures a box centre or four
corners, and removing the lens from eight points costs 3.7 microseconds. The
other two falsifiers (detector accuracy on rectified frames, field of view)
were not run: the first had already decided it.

**What ships instead.** Every reader of `CameraInfo.k` already reads `d`
(`pnp_node`, `lock_inputs`, `dsl_detections`, `vision_state`).
`test/test_every_camera_matrix_reader_removes_the_lens.py` fails a new one that
does not.

## 82. THE ARM CLOCK AT 2.8 GHz — kept: +18.2 % CPU work and +13.8 % Hailo rate under full load, 67.5 C, never throttled; 3.0 GHz is slower under load; open bench only (2026-11-11)

The Pi 5's cores run at 2.4 GHz as shipped and the firmware accepts more.
The question was whether a faster clock arrives as work done, and whether the
machine stays inside its own limits while doing it.

**Bar, written before any run** (`tools/bench/overclock_soak.py`). The faster
clock is kept only if all hold over 20 minutes, open air, fan as fitted:

| bar | falsified by |
|---|---|
| throttle | `vcgencmd get_throttled` other than 0x0 at any 5 s sample |
| heat | any sample at 80 C or above |
| clock | the firmware reporting a clock other than the one asked for |
| gain | CPU work per second less than 10 % above stock |
| chip | Hailo-8 inferences per second more than 1 % below stock |

**Load:** four processes, one per core, each decoding a JPEG of a real frame
from the gate clip, resizing, converting colour and finding corners, with one
OpenCV thread each; a fifth process runs `gate_sharks` on the Hailo-8 flat
out. The candidate was booted once through `tryboot`, so a failed boot would
have fallen back to stock by itself: `arm_freq=2800`, `over_voltage_delta=50000`.

**Measured on Kutum**, 20 minutes each, the same hour, the same script:

| | 2.4 GHz (stock) | 2.8 GHz | bar |
|---|---|---|---|
| throttle flags, every sample | 0x0 | 0x0 | holds |
| hottest sample | 62.6 C | **67.5 C** | holds (under 80) |
| clock reported, min to max | 2400 | 2800 | holds |
| CPU work per second | 68.2 | **80.58** (+18.2 %) | holds (10 %) |
| Hailo-8 inferences per second | 37.29 | **42.44** (+13.8 %) | holds |
| core voltage | 0.892 V | 0.997 V | |
| fan, fastest | 5400 rpm | 7192 rpm | |

The clock rises 16.7 % and the work rises 18.2 %; the difference is inside
what one run can resolve. The chip figure is not the chip getting faster:
alone it runs 95 Hz, and here its feeding process shares four cores with four
others, so its rate is the host's share and rises with the host.

**Two scorers were discarded before this one, and the first result with
them.** They are recorded because each produced a confident number.

- The first stock run read 129.0 work units a second and the first 2.8 GHz
  run 58.0, which would have ended the test as a failure. The stock figure
  never reproduced: the same clock an hour later, after a reboot, read 55.4.
  Each worker had been left at OpenCV's default of four threads, sixteen
  threads on four cores, and the count measured how the scheduler shared
  them. Fixed to one thread a worker.
- The frame was random noise. On noise every pixel is a corner, and four
  corner searches side by side wait on memory, not on the clock: 8.9 ms alone
  and 37.1 ms beside three others, where the JPEG decode went 4.1 to 5.4 ms.
  Replaced by a real frame. The same search on the real frame still slows
  from 7.0 to 29.8 ms with four at once (at 2.8 GHz), so **corner detection
  on every core at once is bound by memory on this board**, which is the
  measurement the memory-timing work needs.

**And 3.0 GHz.** The same soak once more, booted through `tryboot` at
`arm_freq=3000` (the firmware set 1.000 V): 0x0 throughout, 68.1 C at the
hottest, the clock held, **77.55** CPU units a second and **41.61** inferences
a second. Against stock that clears every bar (+13.7 %), but it is **3.8 %
below 2.8 GHz**. The operations explain why, timed alone and then four at once
(one OpenCV thread each, nothing else running):

| | 2.8 GHz alone | 3.0 GHz alone | 2.8 GHz, four at once | 3.0 GHz, four at once |
|---|---|---|---|---|
| decode + resize + grey + corners | 11.09 ms | 10.47 ms | 36.98 ms | 40.12 ms |

Alone the faster clock arrives (5.6 % of a 7.1 % rise). With every core busy
the corner search waits on memory and the extra clock buys nothing. So the
clock ladder stops at 2.8: past it the limit is memory, and the next lever is
memory timing, not frequency. 3.1 and 3.2 GHz were not run.

**Decision: 2.8 GHz kept.** `kutum/setup.sh --system` writes the two lines to
`/boot/firmware/config.txt`; `kutum/doctor.sh` reports the clock and warns
when it is not 2800.

**What this does not show.** The run was on the open bench. The sealed hull
is hotter and has not been run: **BUILT, NEVER FLOWN** there. If it reaches
80 C the firmware slows the cores by itself, the doctor warns on any throttle
flag since boot and the health board reports it during a run, so the failure
is a slower vehicle that says so, not a crash. Reversal: any throttle flag in
the sealed hull during a full-length run, or any instability; delete the two
lines and reboot.

## 83. THE HAILORT SERVICE DIES MID-RUN — back in 0.31 s, and its clients fail fast (2026-11-11)

The service is installed (section 80) and every vision process opens the chip
through it, so it is one process that every camera depends on. The owner's
order for losing it: restart everything first; if the service stays down,
the forward process opens the chip itself and the downward one runs without
it. `hailo_device._open` implements the order; `kutum/system/systemd/hailort.service`
restarts the daemon 200 ms after it dies, with no limit on how often.

**Bars, written before the drill** (`tools/bench/hailo_service_drill.py`):

| bar | falsified by |
|---|---|
| restart | systemd has the service running again more than 1 s after a SIGKILL |
| surface | an inference through the dead service hangs, or raises more than 1 s after the kill (a hang never reaches the node's exit) |
| rejoin | a process started after the restart does not open through the service |
| order | with the service stopped, the forward process does not open the chip, or the downward one does |

**Measured on Kutum**, `gate_sharks`, the drill run twice:

| | run 1 | run 2 |
|---|---|---|
| daemon back after SIGKILL | | **0.31 s** |
| the running client's next inference | raised `HAILO_RPC_FAILED` (77) | raised 77, 25 ms after the kill |
| a new process after the restart | opened through the service in 0.15 s | 0.15 s |
| service stopped, downward (`none`) | refused after its 3.0 s wait | refused, 3.0 s |
| service stopped, forward (`direct`) | opened the chip after 3.09 s | 3.09 s |
| 50 inferences, through the service / direct | 0.548 s / 0.525 s | 0.548 s / 0.525 s |

All four bars hold. The restart time of run 1 was not captured: the timing
loop's output was cut by the log filter.

**What a vision process does with it.** A client of a dead service never
recovers by itself: the error is "non-recoverable" in HailoRT's own words.
The detector node already counts consecutive failures, rebuilds at 15 and
exits at 45 (`detector_node._on_infer_failure`), and the launch respawns the
process 2 s later, up to three times (`launch_respawn`). At 30 frames a
second that is about 1.5 s of failures, 2 s of respawn and the model load,
then the process is back through the restarted service. The cost is a few
seconds without detections on a service crash, which has not been seen
outside this drill.

**Not shown here:** a crash while two processes share the chip, and the
respawn limit of three being reached by a service that keeps dying. The
second leaves the cameras down and says so, which is the existing policy for
any process.

**Confined, as its own user (2026-11-12).** Every Kutum service runs as its
own user (#67), and the first confined unit failed: as user `hailort`, every
client got `HAILO_NOT_FOUND` at its first inference, or a timeout. Bisected
on Kutum with runtime drop-ins, 50 `yolov8n` inferences through the service
each time:

| configuration | result |
|---|---|
| user `hailort`, no capabilities | fails (timeout or `HAILO_NOT_FOUND`) |
| root, full confinement, no capabilities | fails |
| root, full confinement, `CAP_KILL` only | 0.808 s, three runs |
| user `hailort`, full confinement, `CAP_KILL` only | 0.808 s and 0.805 s |

The service checks that each client is alive by signalling its pid; a
different user may not do that, so every client looked dead and its network
was released. `CAP_KILL` is the one capability the unit keeps, both bounding
and ambient. Full confinement here means `NoNewPrivileges`, `ProtectSystem=strict`,
`ProtectHome`, `PrivateTmp`, `UMask=0007` and the socket in `/run/hailo`,
group `hailort`; it costs nothing measurable against the 0.548 s above
(a different model, `gate_sharks`).

The drill above, re-run against the installed confined unit: back in
**0.525 s** after SIGKILL, running as `hailort`; the running client raised
`HAILO_RPC_FAILED` (77) at once; a new process opened through the service.
The restart, surface and rejoin bars still hold.
## 76. A REALTIME KERNEL — not chosen: the stock kernel wakes a loaded 50 Hz loop within 0.02 ms once the loop has a realtime priority (2026-11-11)

**The question.** Ubuntu offers a PREEMPT_RT kernel for the Pi 5 through
Ubuntu Pro (`pro status` on Kutum lists `realtime-kernel` as available; it
needs a Pro token attached). Kutum runs `6.8.0-1065-raspi`, `CONFIG_PREEMPT=y`.
Would the realtime kernel make the host's timing tighter?

**The bar, written before the first run** (`tools/bench/wake_latency.py`). The
fastest host loop is 50 Hz, the vision verbs' `MANUAL_CONTROL` stream. A new
kernel is worth it only if, with every core busy, a `SCHED_FIFO` loop on the
stock kernel is later than **1 ms at p99.9 or 2 ms at worst**. The bench's own
falsifier: under load the default scheduler must be clearly later than
`SCHED_FIFO`, or the load is not competing.

**Measured on Kutum**, 60 s each, a 50 Hz Python loop on absolute deadlines,
four busy processes, and a thread in the same process parsing MAVLink at the
full 115200-baud rate (the manager's own shape):

| scheduler | interpreter switch interval | p50 | p99.9 | wake-ups later than 2 ms, of 3000 |
|---|---|---|---|---|
| default | 5 ms (Python's default) | 0.056 ms | **2.28 to 2.93 ms** | **13** |
| `SCHED_FIFO` 10 | 0.5 ms | 0.005 ms | **0.014 to 0.021 ms** | **0** |

The worst single wake-up in every `SCHED_FIFO` run (0.54, 1.53 and 5.43 ms
across three runs) was the first one, 0.02 s in, while the reader thread was
still importing; nothing after start-up passed the bar.

Two separate causes, measured apart (30 s runs):

| case | worst wake-up |
|---|---|
| `SCHED_FIFO` 80, four busy processes, nothing else in the process | 0.035 ms |
| `SCHED_FIFO` 80, reader thread beside it, 5 ms switch interval | 5.08 ms |
| the same, 0.5 ms switch interval | 0.56 ms |
| default scheduler, idle | 0.063 ms, of which 0.050 ms is the default timer slack |

So the scheduler costs up to 2.9 ms and a realtime priority removes it, and
the interpreter lock costs exactly its 5 ms switch interval whatever the
priority and a shorter interval bounds it. Two busy pure-Python threads in the
process put the loop hundreds of milliseconds behind under any scheduler: the
lock, not the kernel, is the timing risk in a Python process.

**Verdict.** The realtime kernel is not adopted: with the two settings the
stock kernel is 50 times inside the bar, and there is nothing left for it to
remove at a 20 ms period. **What ships:** `arati_runtime/realtime.py`,
called by the manager before it starts its threads (`SCHED_FIFO` 10, 0.5 ms
switch interval, `ARATI_REALTIME=off` to disable);
`kutum/system/limits/99-arati-realtime.conf` permits it and `doctor.sh`
checks it.

**Caution:** NOT MEASURED in the running manager with the board attached; no
board was on Kutum on the day. The bench reproduces its thread shape, not its
callbacks. This also closes entry 68's open caution only for the wake-up, not
for the full graph's callback times.

---

## 77. NUMPY 2 AND A NEWER OPENCV ON KUTUM — not chosen: 10 to 16 % of the hot path, and cv_bridge stops converting (2026-11-11)

**The rule being questioned.** Kutum's Python must keep NumPy 1.x
(`kutum/constraints.txt`). The reason, re-measured rather than quoted: in a
scratch venv over the system packages with NumPy 2.5.4, the distribution's
`cv2` 4.6.0 fails at import (`numpy.core.multiarray failed to import`), because
it was compiled against the NumPy 1 ABI. Every vision node imports it.

**The way out, and its bar.** The same venv with `opencv-python-headless`
5.0.0 (built for NumPy 2, with KleidiCV, Arm's accelerated kernels).
Written before the run (`tools/bench/cv_hot_path.py`): leave the distribution's
OpenCV only if the summed per-frame hot path drops by at least **25 %** and
`cv_bridge` and `hailo_platform` still work in the same interpreter.

| operation, 640x360, median ms | system 4.6.0, NumPy 1.26.4 | pip 5.0.0 + KleidiCV, NumPy 2.5.4 |
|---|---|---|
| JPEG decode | 2.141 | 1.803 |
| resize to 640x640 | 0.712 | 0.573 |
| BGR to RGB | 0.064 | 0.040 |
| BGR to gray | 0.086 | 0.041 |
| `goodFeaturesToTrack`, 200 corners | 6.752 | 6.326 |
| pyramidal LK, 200 points | 1.928 | 1.683 |
| **sum** | **11.682** | **10.465** (-10.4 %) |

Every operation returned the same pixels and points in both (identical
checksums). `hailo_platform` 4.24.0 imports under NumPy 2. `cv_bridge` imports
and then fails at the first conversion (`KeyError(16)`).

**Verdict: FAIL on both halves of the bar.** The rule stays, and now has its
reason and its price beside it. It would be reversed by a hot path where
colour conversion or resize dominates (KleidiCV halves those) or by an Ubuntu
release whose `python3-opencv` is built for NumPy 2. The step that would make
the switch a one-line change is replacing `CvBridge` in the nine modules that
import it with a direct array view; that is not done, because nothing measured
here pays for it.

**Caution:** the sum counts corner detection once per frame, and the flow node
does not: it detects corners only when it re-anchors and tracks them with LK
in between. Without that row the per-frame sum is 4.93 ms against 4.14 ms,
**-16 %**, still under the bar. How often the vehicle re-anchors was not
measured here.

**Found on the way.** `trackers` 2.4.0 declares `numpy>=2.0.2` and runs on
1.26.4. `goodFeaturesToTrack` is 6.75 ms a call and neither build speeds it
up, so a re-anchor is the most expensive single step in the flow path.
## 78. CV_BRIDGE REPLACED — the same bytes, a frame read 75 times cheaper, and one copy fewer to send (2026-11-11)

**Why.** Entry 77 found that `cv_bridge` is what breaks first beside a NumPy 2
OpenCV, and the stack used it for three encodings in two directions.
`arati_vision/image_msg.py` does that directly on the message's buffer.

**The bar, written before the swap.** Byte-identical messages and
pixel-identical arrays against `cv_bridge` in every encoding and conversion the
stack uses, and no slower in either direction.

**Measured on Kutum** against `cv_bridge` 4.1.0, 640x360 `bgr8`, median of
400, two runs while a compile was using two cores:

| direction | `cv_bridge` | `image_msg` |
|---|---|---|
| array to message | 0.29 to 0.44 ms | 0.17 to 0.24 ms |
| message to array, same encoding | 0.31 to 0.42 ms | **0.004 ms** |

Identical in `bgr8`, `rgb8`, `mono8` and `32FC1`, and in every conversion
between the first three. Reading is a view on the message's buffer;
`cv_bridge` converted through `cvtColor` even when nothing needed converting.

**Where the sending copy went.** Jazzy's generated setter for `Image.data`
assigns an `array.array` as it is only when the message was built with field
checks on. With them off, the default, it copies the whole frame into a new
array: **0.129 ms** for 640x360, measured apart. `image_msg` builds the
message with checks on and so pays one copy, not two. Humble's setter has no
such branch.

**On the real path:** the forward camera publishing through `to_msg` and a
subscriber decoding through `to_array` over DDS on Kutum: 239 frames in 8 s,
360x640x3, with `cv_bridge` never imported in either process. Under NumPy
2.5.4 and OpenCV 5.0.0 the module round-trips where `cv_bridge` fails.

**On the dev box** `cv_bridge` does not raise beside NumPy 2.2.6, it takes the
interpreter down (exit -11), so the two vision test files that
`importorskip`'d it now run there instead of being skipped. The agreement test
runs `cv_bridge` in a child process for that reason.

## 80. THE HAILORT SERVICE — two processes on one chip, at no cost a frame; built, measured, not installed (2026-11-11)

One Hailo-8 serves one process: a second `VDevice` fails with
`HAILO_OUT_OF_PHYSICAL_DEVICES` (74). HailoRT's answer is `hailort_service`,
a daemon that owns the chip and serves clients over a local socket. The
packaged library on Kutum is built without it, which is why
`multi_process_service=True` has always raised
`HailoRTInvalidOperationException` here, and why this was written off. Built
from the v4.24.0 source with `-DHAILO_BUILD_SERVICE=1` in a scratch
directory, and run from there.

**Bars, written before the run:**

| bar | what would falsify it |
|---|---|
| share | either of two processes, each with its own `VDevice` in one group, fails or stalls during the run |
| cost | one process through the service: median more than 10 % over direct, or p99 more than 1 ms over |

**Measured on Kutum**, `gate_sharks`, 580 inferences after 20 discarded:

| arrangement | median | p99 | rate |
|---|---|---|---|
| direct, packaged library | 10.452 ms | 10.475 ms | 95.7 Hz |
| direct, source build | 10.453 ms | 10.478 ms | 95.7 Hz |
| through the service, one process | 10.464 ms | 10.518 ms | 95.5 Hz |
| through the service, two processes at once | 20.928 ms each | 20.995 ms | 47.8 Hz each |
| direct, two processes at once | the second fails with error 74 | | |

**RETRACTED 2026-11-18 (section 86):** on the installed service one
inference in flight takes 16.5 ms against 10.4 ms direct; the row above is
not reproducible and its script is not in the repository.

Both bars hold: **+0.012 ms** a frame at the median, +0.04 ms at p99, and two
processes split the chip evenly with a sum of 95.6 Hz. An idle service does
not hold the chip: a direct process ran at full rate beside it. The daemon's
resident memory was 11.8 MB. The packaged client fails the same way with the
service running, so using it means installing the source build of the library
as well as the daemon.

**Decision, first written: not installed**, because the vision stack was one
process. **Reversed the same day by the owner:** the chip's ability to serve
several processes is a resource to use, not a convenience. The service is
installed by `kutum/setup.sh --system`, every vision process opens the chip
through it, and the vision stack is to be split into one process per camera.
The failure drill that decided how a lost service is handled is section 83.

## 81. THE RTC IS NOT A CONTROL CLOCK — one-second steps, read with tens of milliseconds of jitter (2026-11-11)

Kutum's RTC has its own cell and keeps time with the power off. The question
was whether a dedicated clock should time anything in the control path.

**Bar, written before the run** (`tools/bench/rtc_vs_counter.py`): a
resolution finer than 1 ms and a rate within 5 ppm of the network-disciplined
counter. Falsifier for the rate: a fit residual above the 1 ms polling step.

**Measured**, 900 turn-overs over 899 s:

| quantity | value |
|---|---|
| RTC resolution | **1 s** |
| residual of the turn-overs against the raw counter | **31.2 ms** |
| residual against the disciplined clock | 30.8 ms |
| fitted rate, raw counter against RTC | -17.5 ppm |
| fitted rate, disciplined clock against RTC | -12.3 ppm |

It fails the resolution bar by three orders. The residual is thirty times the
falsifier, so **the two rates are not evidence**: a 31 ms scatter over 899 s
is about 35 ppm of uncertainty, larger than either figure. What the run does
establish is that a read of the RTC lands tens of milliseconds from the
second it reports.

**Decision.** The RTC stays what it already is and does it completely: the
kernel sets the system clock from it at boot and writes network time back to
it, the cell charges, and `kutum.clock` (section 71) watches the cell, the
offset and a wall clock that moves mid-session. Nothing in control reads it.
Intervals on the host are timed on the monotonic counter, and a move is timed
on the board, which is the system clock for when things happened. At the
worst rate above, a 5 s move is mistimed by 0.09 ms; the board's tick is 2 ms.
## 84. THE OPERATOR'S VIDEO IS THE CAMERA'S OWN JPEG — 0.062 ms a frame, boxes drawn by the browser (2026-11-12)

Batighor shows the cameras in a browser. Every camera on the vehicle already
compresses each frame (MJPG on the USB wire), and the mailbox holds those
bytes before it decodes them, so the cheapest picture Kutum can send is the
one it was given. `camera_node` republishes it unchanged on
`<cam>/stream/compressed` (capped at `stream_rate_hz`, 30) and
`<cam>/preview/compressed` (`preview_rate_hz`, 5); `arati_batighor/overlay.py`
sends what the vision stack sees as annotations the browser draws.

**Bar, written before the run.** (a) The JPEG renders in Lichtblick's image
panel in Chrome, with the annotations over it. (b) Publishing it costs under
0.2 ms of the capture thread at the median. (c) Each topic holds its cap.
Falsified by a blank or garbled panel, by (b) over its bar, or by a rate off
its cap by more than one frame a second.

**Measured on Kutum**, its USB camera (Fantech C30, MJPG 640x360; 15 fps in
that room's light), `foxglove_bridge` and Chrome on the dev box over Ethernet,
boxes from a scripted publisher (nothing in the room is a class a model knows):

| quantity | value |
|---|---|
| renders in Chrome, overlay drawn | yes, both layouts (`arati_layout`, `weak_link`) |
| `stream/compressed` | 15.07 Hz (the camera's rate, under the cap), 41.06 KB a frame, 622 KB/s |
| `preview/compressed` | 5.000 Hz, 41.40 KB a frame, 207 KB/s (1.7 Mbit/s) |
| `annotations` | 15.000 Hz, one per detector frame |
| one publish, 41 KB, one subscriber | **0.062 ms** median, 0.306 ms p99 (2 000 publishes) |

All three bars hold. Against the alternative, an `image_raw` frame is 691 KB
of pixels (640x360x3), sixteen times the bytes, and drawing and re-encoding
boxes on Kutum is the `image_debug` path's cost; neither is on the operator's
path now.

**Found on the way.** (1) The rate cap first stamped each slot with the time
it was filled; a frame only arrives some time after a slot opens, so every
period ran one frame-wait long, and 30 Hz on a 210 Hz camera gave 27. The
pinned `publish_rate_hz` gate had the same fault (40 Hz would give about 35).
Both now keep a fixed schedule (`camera_node.advance_slot`), and
`test_camera_video_is_the_cameras_jpeg.py` fails on the old stamping. (2) On
the screen, the lock's label sat exactly on the detector's label for the same
box; the lock's now goes inside the box and a test holds the labels apart.

**Not settled.** The preview is a lower rate, not a smaller picture: at
1.7 Mbit/s a camera it suits a weak Wi-Fi link, not a radio. A smaller frame
means encoding one on Kutum (the Pi 5 has no hardware encoder), which is the
H.264 path the design names and has not been measured. Reversal of the
pass-through: a camera whose JPEG a browser cannot decode (none seen).

## 85. GLOBAL-SHUTTER EXPOSURE AT SPEED — dynamic framerate on keeps 210 fps and a picture; off is black (2026-11-18)

**Bar, written before the run.** The Sonix global-shutter camera (OV9281
behind a Sonix bridge, 0c45:636d) is the downward flow sensor. A setting is
right for it only if, at the profile's rate, every delivered frame is a new
exposure (no repeated JPEG payload, no sequence gap), consecutive frames are
statistically independent (variance of consecutive differences / 2 over the
per-pixel temporal variance near 1.0; blending pushes it well below), and the
picture is not black.

**Method.** Kutum, room light, the camera through `V4L2MailboxCamera` with
`set_controls`, 2.5 s to settle after each change, then 1.5 to 2 s of frames.

| mode | controls | mean | fps | repeats | ratio lag 1 / lag 2 |
|---|---|---|---|---|---|
| 640x360 @ 210 | AE, dynamic framerate 0 | 0.0 | 211 | 0 | -- (no signal) |
| 640x360 @ 210 | AE, dynamic framerate 1 | 86.8 to 89.1 | 211 | 0 of 423 | 1.01 / 1.01 |
| 1280x720 @ 120 | AE, dynamic framerate 0 | 0.0 | 121 | 0 | -- |
| 1280x720 @ 120 | AE, dynamic framerate 1 | 82.6 | 121 | 0 of 242 | -- |
| 640x400 @ 120 | AE, dynamic framerate 1 | 128.6 | 121 | -- | -- |
| 640x360 @ 30 | AE, dynamic framerate 0 | 142.6 | 30 | -- | 1.01 / 1.01 |

With dynamic framerate 1 the camera still reads `exposure_time_absolute` 40
(4 ms) and the frame-to-frame noise variance is 22.3 against 16.3 for the
long exposure at 30 fps: the light comes from gain, not from a longer shutter.
Manual exposure up to 30 ms with gain 64 stays black at 210 fps; the frame
period caps it, while the control reads back the asked value. A brightness
offset of 64 lifts the mean to 58 but the frames are mostly offset (ratio 0.39).

**Decision.** `pi_downward` and `pi_forward_global_shutter` set
`auto_exposure` 3 and `exposure_dynamic_framerate` 1 at every open. The
camera keeps the last process's controls (a 30 ms manual exposure from a
sweep was still set an hour later), so the stack sets them rather than
inherits them. On this bridge the control does not lower the rate, contrary
to its name and to the UVC description. **Reversal:** a unit or firmware
where dynamic framerate 1 produces repeated payloads or a rate below the
asked one; rerun the table.

**Also measured, the forward Fantech (1d6c:0103).** 30.000 fps at MJPG
640x360 asked 60, under auto exposure and manual 5 to 60 ms alike; manual
exposure does not change the picture (mean 98.6 to 101.6 from 0.5 to 33 ms).
On 2026-11-10 the same camera gave 15.0 fps (see the forward-camera section
above). Which condition halves it is not measured; the camera exposes no
dynamic-framerate control and no UVC trigger (`bTriggerSupport` 0).

**Not settled.** Pool light, not room light. Underwater the downward camera
looks at a floor 1 to 3 m away; whether gain alone keeps texture above the
noise floor for flow is a water-day measurement.

## 86. THE SERVICE COSTS 6 MS AN INFERENCE — one vision process opening the chip directly detects 55 % more than one process per camera (2026-11-18)

The owner's direction was to use the chip's ability to serve several
processes, and section 80 said it was free: "+0.012 ms a frame". So the vision
stack was split into one process per camera, each opening the chip through
`hailort_service`. Measured here on Kutum, with the real cameras and models,
it is not free, and section 80's cost row is **retracted**.

**Bars, written before the runs:**

| bar | what would falsify it |
|---|---|
| split | one process per camera lowers the combined detection rate of the two detectors below one process |
| direct | one process opening the chip directly does not raise the downward rate over the service, with forward paused or with both live |

**The chip alone** (`gate_sharks`, one inference in flight, 200 timed after
20 discarded, the vision stack stopped; `hailortcli` cannot reach the service
because the packaged CLI has no client, so the bench is the stack's own
`HailoDetector` and the raw `InferModel` API):

| in flight | through the service | direct |
|---|---|---|
| 1 | 59.9 Hz, submit to result 16.48 ms | 95.6 Hz, 10.44 ms |
| 2 | 88.4 Hz, 22.48 ms | 95.4 Hz, 20.90 ms |
| 3 | 92.9 Hz, 31.95 ms | 95.2 Hz, 31.35 ms |

The service adds a round trip of about 6 ms to each request. Only queueing
hides it, and queueing ages the box a controller steers on, so a detector
(one frame in flight, the newest) pays all of it. The same happens with the
daemon run by hand, unconfined, on another socket (16.43 ms), so it is the
service, not the systemd confinement. Both models at once share the chip
evenly either way: 44.2 + 44.2 Hz in one process, 44.6 + 44.6 Hz in two.
Section 80's script is not in the repository, so how it measured 10.464 ms
through the service cannot be rechecked; `tools/bench/hailo_latency.py`
opens a plain `VDevice` and never used it.

**The vision stack** (`vision_pi.launch.py paused:=false`, both cameras: the
Fantech forward at 30 fps, the global-shutter downward at 210 fps; 15 s
counted after 3 s of discovery, two runs each):

| arrangement | forward | downward | combined | forward paused: downward |
|---|---|---|---|---|
| one process, through the service | 16.4 Hz | 30.8 Hz | 47.2 Hz | not run |
| one process per camera, through the service | 16.4 Hz | 30.2 Hz | 46.6 Hz | 39.2 Hz |
| one process, chip opened directly | 30.1 Hz | 42.5 Hz | 72.6 Hz | 58.6 Hz |

The first two rows are means of three runs each (single 47.1, 47.0, 47.5;
split 46.5, 46.2, 46.7). **Split fails its bar**, narrowly but in every run.
**Direct passes**: +55 % combined, +50 % in the mission case where one
detector runs, and the forward detector now takes every frame the camera
makes. At 16 Hz it had been taking every second frame: a cycle just over the
camera's 33 ms period misses each frame by a little.

**Decision.** `split` defaults to false, and the single process opens the
chip directly (`ARATI_HAILO_PREFER=direct`, set by the launch); a direct open
that another process has taken goes through the service instead.
`split:=true` stays for the day a third process needs the chip. **Reversal:**
a HailoRT release whose service round trip is under 1 ms at one in flight,
or a vision process the single one cannot hold; rerun both tables.

**Also found on the way.** A detector started paused never asked for a
frame, so after 2 s the composed detector concluded it had no camera and
subscribed to the image topic for good, paying the hop composition exists to
remove. The composed launcher now tells it (`attach_camera`). And the
downward process spends 42 % of its samples decoding 210 frames a second and
14 % publishing `image_raw` at 205 Hz while its detector takes 43: that is
the next cost to cut.

## 87. THE WHOLE VISION GRAPH AT ONCE — both detectors, the lock ladder and flow live in one process: forward at the camera's rate, downward 32 Hz, 2.7 GB free (2026-11-18)

A mission uses every sensor at once, so the question is not what one detector
does alone but whether the whole graph holds together: both cameras
detecting, the lock ladder with XFeat on the chip, the trackers, and flow.
The mission language allowed one live detector at a time, citing "the OOM
config" and a chip that holds one model; the lock ladder and flow were off in
the vision launch to save CPU. None of those had been measured on this
arrangement.

**Bars, written before the run** (Kutum, `vision_pi.launch.py paused:=false
lock:=true flow:=true medium:=air pool_depth_m:=1.0`, one process opening the
chip directly, both real cameras; the board's depth and gyro stood in by a
bench publisher, depth 0 m and a stationary gyro, because no board was
attached):

| bar | what would falsify it |
|---|---|
| forward | detections under 25 Hz |
| downward | detections under 25 Hz |
| memory | free memory under 1 GB, or the vision processes growing 50 MB in 3 min |
| alive | any process dies |
| flow | flow publishing under 20 Hz |

**Measured**, three windows of 50 s after 40 s of start-up:

| | window 1 | window 2 | window 3 |
|---|---|---|---|
| forward detections | 29.8 Hz | 29.8 Hz | 29.7 Hz |
| downward detections | 32.4 Hz | 32.7 Hz | 33.1 Hz |
| MemAvailable | 2742 MB | 2727 MB | 2705 MB |

Forward runs at the camera's own 30 fps. Vision RSS grew 23 MB in one
process and not in the others; nothing died. **The four first bars hold. The
flow bar is the wrong bar**: flow emits one interval per 8 px of floor
displacement or per 0.75 s, so a stationary camera publishes about 1.3 a
second and refuses each ("0.07 px total, below the 0.5 px noise floor"). Its
rate is a measurement of motion, not of health. Without the bench gyro it
refused every interval for "no gyro sample", which is what it should do with
no board.

**What it costs.** `flow_node` used 1.5 to 1.7 cores. py-spy: 44 % of its
samples in the executor taking 210 raw frames a second off DDS (about
145 MB/s), 26 % in the estimator. Publishing `image_raw` at 60 Hz instead of
210 cut flow to 0.9 cores and raised the downward detector to 40.1 Hz; at
100 Hz the gain was small. **Not shipped**: flow tracks frame to anchor and
re-anchors before 25 px between frames, so the publish rate caps the speed it
can follow at 25 x rate / f x height, with f about 741 px. At 60 Hz that is
0.6 m/s at 0.3 m above the floor, where a bin approach happens. The fix that
costs no speed is composing flow into the camera process, as the detector and
the ladder already are.

**Decisions.** The lock ladder and flow are on by default in both launches.
`use_both_cameras()` lets a mission run both detectors when a task needs both
views, and one detector stays the default because one model alone gets the
downward rate to 58.6 Hz (section 86). **Reversal:** a mission graph on the
vehicle, with the board, in which either detector falls under 25 Hz or free
memory under 1 GB; rerun this table.

**Not settled.** This is the bench: no board, no motion, room light. The
fused graph (IMU, depth, flow velocity and fixes into localization) needs the
board on Kutum, and flow's accuracy at speed needs a moving truth (the
downward-mode test).


## 88. TRACKERS AGAINST TRUTH — the shipped OC-SORT more than doubles recall at the vehicle's bars, ByteTrack and track-before-detect are rejected, and the gate model loses 70 % of its recall in another pool (2026-11-18)

Tracker presence (frames with a box) cannot rank trackers: a coasted box
counts, so a tracker that keeps guessing after the target leaves scores
higher without being more right. And until B-114 the study ran every
Cockpit clip on its container's nominal 1000 fps, 31x the real rate.

**Bars, written before the run.** A tracker is worth changing to only if, at
the windows `tracker_node` publishes (min_hits 1, a predicted box dropped
1.5 s after its last real one), it raises recall on frames where the gate is
truly in view by 10 points or more while keeping boxes on absent frames at or
below the detector's own rate. Truth is hand-labelled from 1 s contact sheets
by eye, independently of any model: `tools/studies/truth/gate_mkv.json`
(the gate's bar or a post visible; the sign alone does not count; six absent
spans, 0.5 s margin unscored).

**Method.** `tools/studies/tracker_ab.py --compare --truth
tools/studies/truth/gate_mkv.json`, on `~/Downloads/gate.mkv` (Cockpit
recording, 6142 frames over 191.8 s at 32 fps), `gate_sharks.pt` at conf
0.15, 4915 in-view and 839 absent frames scored.

| arm | recall in view | box while absent |
|---|---|---|
| detector only | 29.6 % | 6.4 % |
| **OC-SORT as `tracker_node` publishes (shipped)** | **32.1 %** | **3.7 %** |
| ByteTrack at the same windows | 45.5 % | 21.6 % |
| OC-SORT, 5 s coast unfiltered | 51.0 % | 21.0 % |
| ByteTrack, 5 s coast unfiltered | 61.9 % | 48.7 % |

**Verdict.** OC-SORT stays. ByteTrack clears the recall bar (+15.9) and fails
the absent bar by 3.4x: on a fifth of the frames with no gate it hands control
a box. The ranking by presence alone would have chosen it.

**The lever is the detector, not the tracker.** The gate is in view on 85 % of
this clip and the model finds it on 30 %, in 12 s windows from 0 % to 65 %.
The same model on the 2025 Mirpur `gate.mkv` (640x480, the clip its other
ledger figures come from, including the 900 of 900 frames cited for
`presence.py`) finds it on **900 of 900** frames at p50 **0.92**. Two clips
share the name `gate.mkv`; a figure citing it must say which. A model trained
on one pool does not carry to another, which is the case for choosing and
checking models on the day against that day's water (CLAUDE.md §9).

**At the vehicle's own bars** (acting 0.45, association floor 0.10, cache at
conf 0.05, same truth):

| arm | recall in view | box while absent |
|---|---|---|
| detector at 0.45 | 15.1 % | 1.7 % |
| + `tracking/presence.py` (track-before-detect on the 0.20-0.45 boxes) | 18.0 % | 2.1 % |
| **OC-SORT as `tracker_node` publishes** | **37.2 %** | **9.1 %** |
| ByteTrack at the same windows | 54.9 % | 30.6 % |

The tracker's second stage already extends a track with boxes down to 0.10,
which is the evidence `presence.py` accumulates; the rung adds 2.9 points on
top of a detector the tracker already beats by 22. **`presence.py` is
deleted** rather than wired: it duplicated a shipped capability. ByteTrack
fails the absent bar again, by 3.4x.

**Identity switches, counted as the vehicle selects a target.** The study used
to take the largest box every frame, which flips between two live tracks the
vehicle never jumps between (align holds `locked_id`). Holding the locked id
while it is published, on the 2025 `final_run/bin.mkv` (592 s, `fire`,
`bin_fire_blood.pt`, the same two bars): **80 switches by the old count, 20 by
the vehicle's**, one every 30 s; on `gate.mkv`, **0**. No consumer pays for
them: align re-locks on the next real detection whatever its id, and the coast
follows the locked id only between real detections. `tracking/reid.py` and
`tracking/cascade.py`, built to cut switches and never wired, were **deleted**:
they would have put a frame path and XFeat on the tracker's hot path to fix
nothing a consumer sees. Section 54's 179 was a person walking in and out of a
room, counted by largest box.

## 89. FLOW IN THE CAMERA'S PROCESS — the downward detector gains 37 %, flow keeps 110 frames a second, total CPU unchanged (2026-11-18)

Section 87 found `flow_node` spending 44 % of its samples taking about 210 raw
frames a second off DDS, and named the fix: compose flow beside the downward
camera, as the detector and the lock ladder already are. Done: under
`vision_pi`, `detector_dual_node` builds the flow node in-process
(`flow:=true`, values forwarded as `flow_*`), the camera's tee hands it every
frame by reference, and the worker converts to grey and checks the size on
its own thread. The camera also stops building a 691 kB `image_raw` message
for every frame nobody subscribes to.

**Bars, written before the run** (Kutum, `vision_pi.launch.py paused:=false
lock:=true medium:=air pool_depth_m:=1.0`, both real cameras, bench depth and
gyro stand-in, no board, room light; 30 s windows after 45 s):

| bar | what would falsify it |
|---|---|
| flow CPU | not at least halved |
| downward detections | lower than with flow as its own process |
| flow frames | skipping more than a few a second |

**Measured.** Downward capture about 204 Hz; the forward camera gave 10 fps in
this light, in every arm.

| arm | vision process | flow process | downward detections | flow skipped / s |
|---|---|---|---|---|
| A: last release, flow its own node | 1.28 cores | 1.34 cores | 38.3 Hz | 17-19 |
| D: this code, flow its own node | 1.29 cores | 1.32 cores | 36.3 Hz | 9-12 |
| B: this code, flow composed | 2.50 cores | -- | **50.8 Hz** | 92-98 |
| C: this code, flow off | 1.13 cores | -- | 70.7 Hz | -- |

**Two of three bars fail, and both were the wrong bars.** Flow is
work-conserving: it processes the newest frame as soon as it is free, so its
CPU fills whatever it is offered and is not a cost to halve (section 87 said
the same of its publish rate). Composed, it shares the process's GIL and takes
about 110 of the 204 frames a second instead of about 193. The downward
detector, which shares that GIL too, gains 37 % over the same code with flow
separate (50.8 against 36.3 Hz), and flow's total cost stays about 1.4 cores.

**What 110 frames a second costs in speed.** Flow re-anchors before 25 px
between frames, so it follows up to 25 x rate x height / f, with f about
741 px: 1.1 m/s at 0.3 m above the floor, where a bin approach happens, and
more higher up. A fixed 60 Hz publish (section 87) gave 0.6 m/s there and
only 40.1 Hz of downward detection.

**Decision.** Shipped composed. **Reversal:** on the vehicle with the board, a
mission graph in which composed flow processes under 50 frames a second (the
rate that follows 0.5 m/s at 0.3 m), or a detector falls under 25 Hz.

## 90. RETRODICTION ON THE PI — 4 to 6 % of a core while moving, so it stays off until its benefit is measured (2026-11-18)

`retrodict:=true` applies each flow sample at its own stamp and replays the
events after it. It was off only because its cost on the Pi had never been
measured. `tools/bench/retro_cost.py` drives the shipped `LocalizationNode`
through its own callbacks: the board's IMU at 50 Hz and flow while moving, one
interval per ~8 px of floor (~46 a second at 0.5 m/s, 1 m over the floor),
each arriving late by a set amount.

**Bar, written before the run:** on Kutum, on at 46 Hz of flow 60 ms late
costs under 5 % of one core and keeps the callback p99 under 5 ms; either
failing keeps it off.

| Kutum, 60 s | off | on | added | p99 on |
|---|---|---|---|---|
| flow 46 Hz, 60 ms late | 2.35 % | 8.43 % | 6.1 % | 1.45 ms |
| flow 46 Hz, 25 ms late | 2.40 % | 6.31 % | 3.9 % | 1.19 ms |
| flow 20 Hz, 30 ms late | 1.88 % | 3.37 % | 1.5 % | 0.88 ms |

The p99 is far inside the 20 ms IMU period, so a replay never holds the
filter up. The CPU bar fails while moving. The bench cannot tell what the
replay buys in position: that needs a run with moving truth, where a
measurement applied on arrival and one applied at its stamp can be scored
against where the vehicle really was.

**Decision.** Stays off. **Reversal:** that moving-truth run shows on-arrival
flow costs position the vehicle needs, at which point 4 to 6 % of a core is
cheap.


## 91. ODOMETRY ARRIVAL — the localiser's 10 Hz never gaps past 105.76 ms, so loop closure refuses odometry older than 0.5 s (2026-11-19)

Loop closure searches the bank around the filter's position and stores new
places at it. The lock kept the time each `/arati/odom` arrived and never
read it, so a localiser that had stopped left closure working from a
position however old. `/arati/odom` is published from a 0.1 s timer, so an
arrival gap measures whether the localiser is alive, not the filter's inputs.

**Bar, written before the run:** the age limit is five publish periods
(0.5 s); it stands if the worst inter-arrival gap on Kutum, idle and under
the whole vision graph, is under a quarter of it.

| Kutum, `localization_node`, 60 s | intervals | mean | p99 | worst |
|---|---|---|---|---|
| alone | 624 | 100.00 ms | 101.45 ms | 102.88 ms |
| beside `vision_pi.launch.py` (lock, flow; forward 9.8 Hz, downward 59.2 Hz) | 611 | 100.00 ms | 103.51 ms | 105.76 ms |

**Decision.** `ODOM_MAX_AGE_S = 0.5` (`localization_publish.py`, beside the
timer it is five periods of): older, the closure step neither searches nor
enrols, and counts the refusal as `stale odometry`. Since 2026-11-20 the
mission's `pose()` and `motion()` read the same bound and answer None.

**The age is taken from the stamp, not the arrival.** The timer publishes
whether or not the filter's inputs still arrive, and stamps each message with
its newest input (the board's IMU, 50 Hz). Arrival only proves the localiser
runs; a dropped board link would keep messages on time around a position that
stopped moving. So the age runs from the last time the stamp moved, which a
live filter does on every message.

**What it could not see, then.** A localiser that had had no input at all
stamped with `now()`, so its stamp moved anyway and passed. This run was that
case (no board attached), which is why the arrival gaps above stand for the
timer and nothing more. Since 2026-11-19 (BUGS B-120) a localiser with no
input publishes no odometry at all, so the lock refuses it as never heard.

## 92. XFEAT AS ITS AUTHORS RUN IT — +38 % correct matches on warped frames, +8 % on real pairs; semi-dense is removed (2026-11-19)

The anchor's XFeat had drifted from upstream (verlab/accelerated_features,
`detectAndCompute`) in three ways nobody had measured: it ranked the top-k by
keypoint probability alone, ignoring the reliability head the network
computes for that purpose; it sampled descriptors bilinearly from the raw map,
where upstream samples bicubically from the per-cell normalised map; and it
kept keypoints on the last row and column, which upstream's sampling drops.

**Truth, not a fitted inlier count.** `tools/studies/xfeat_reliability.py`
warps real frames from four archive clips (Mirpur torpedo, torpedo_1, gate;
the clear RoboSub torpedo) by a homography it chooses, with blur, noise and a
gain change. A match is correct when it lands within 3 px of where the true
homography sends it; a fit is right when the anchor's own estimator (MAGSAC,
3 px, at least 15 inliers) puts the corners within 3 px of the truth, over the
whole frame and over a centred box 40 % of the frame on a side, the size of a
held target. 120 pairs, seed 1, ONNX 320x240 on the dev box.

**Bar, written before the run:** adopt a change when correct matches rise by
at least 5 % and precision falls by no more than a point on any clip.

| method | correct / pair | precision | fit right, frame | fit right, target box |
|---|---|---|---|---|
| shipped before (keypoint rank, bilinear) | 168.3 | 44.8 % | -- | -- |
| keypoint rank, upstream sampling | 187.3 | 48.8 % | 42.5 % | 56.7 % |
| **reliability rank, upstream sampling (shipped)** | **232.6** | **55.9 %** | **51.7 %** | **61.7 %** |
| semi-dense, every cell centre (was `anchor_semi_dense`) | 201.4 | 36.1 % | 25.8 % | 38.3 % |
| upstream sparse, torch | 229.4 | 56.9 % | 45.8 % | 61.7 % |
| upstream XFeat*, two scales and the refinement MLP | 216.6 | 82.6 % | 60.0 % | 55.0 % |
| upstream XFeat*, one scale | 136.8 | 74.2 % | 40.0 % | 52.5 % |
| upstream sparse + LighterGlue matcher | 272.3 | 78.5 % | 59.2 % | 69.2 % |

Reliability alone, against keypoint rank with the same sampling: +24.2 %
correct, precision up on every clip (4 to 7 points); NMS leaves more than 1024
keypoints on 97 % of frames, so the ranking decides the set almost always.
Bicubic alone, against bilinear with reliability: +10.5 % correct, +4.1
points. Normalising the map first changes nothing measurable (231.9 against
231.8) and is kept so the descriptors are upstream's own.

**On the chip** (Kutum, `XFeatHailo`, 48 pairs from the same clips):
reliability rank 218.8 correct at 56.3 % against 173.8 at 48.8 % by keypoint
rank (+25.9 %); detection 16.7 ms a frame including the post-process. The
quantised chip shares 72 % of its keypoints with ONNX (mean, 12 frames) and
finds about 5 % fewer correct matches.

**Fidelity.** With upstream's own selection code on the same network output,
our keypoint set is upstream's on 16 of 16 real frames, and the descriptors
agree to 8.8e-7. `test_xfeat_is_upstream.py` holds it against upstream's
answer recorded for seeded heads; each of the four behaviours was removed in
turn and the test failed.

**Rejected, with the numbers above.** Semi-dense: its "2.1-2.6x inliers" were
MAGSAC inliers among 8 px cell-centre matches that agree with a 3 px threshold
without being right; it fits the true view change half as often. Reliability
as a per-keypoint gate on top of the ranking (bars 0.05 to 0.3): precision
rises to 77 % but the target-box fit falls from 61.7 % to 40.8 %. The
inherited settings, moved one at a time (cosine bar 0.7, 0.76, 0.88, none;
top_k 512, 2048; threshold 0.02, 0.1), are within a pair or two of the shipped
0.82 / 1024 / 0.05 or worse.

**Downstream: the loop-closure bar still holds.** `CLOSURE_INLIERS = 100`
was set from section 24's near/far inlier separation under the old XFeat, and
more surviving matches can move both. `floor_place_recognition.py` re-run on
the same three downward clips (24 frames each, both versions, same pairs; the
old one reproduces section 24 exactly):

| floor | near p50, old / new | far pairs at 100 or more, old / new | far max, old / new |
|---|---|---|---|
| octagon_1 (caustics) | 76 / 90 | 0 % / 0 % | 53 / 71 |
| octagon_Bottom | 168 / 168 | 0 % / 0 % | 107 / 111 |
| bin | 192 / 228 | 8 % / 8 % | 262 / 301 |

The share of different-place pairs clearing the bar is unchanged on every
floor, and same-place pairs clear it more often (octagon_1 42 % to 50 %); the
bin's 8 % is the revisit-or-alias tail section 24 already describes. The bar
stays at 100.

**Real pairs, seconds apart: the gain shrinks and LighterGlue's lead goes.**
Everything above warps ONE frame, so both images share one instant, the same
particles and no change of viewpoint in depth, while the anchor matches a
reference stored seconds earlier. `tools/studies/xfeat_real_pairs.py` scores
real frame pairs 0.5 to 2 s apart (15, 30 and 60 frames), with truth from a
homography chained through the frames between them at a 3-frame step by two
different matchers (a pair is kept only when the chains agree to 1.5 px and
every step had 60 inliers). 26 of 168 pairs survived the filter, mostly the
15-frame gaps: this is the easy regime, and one pair is 3.8 points.

**Bar, written before the run:** shipped beats the pre-upstream code by at
least 15 % correct matches and 3 points on the target-box fit; semi-dense fits
fewer pairs than shipped; LighterGlue at 1024 fits more target boxes.

| method (26 real pairs) | correct / pair | precision | fit right, frame / box |
|---|---|---|---|
| pre-upstream (keypoint rank, bilinear) | 323.5 | 51.4 % | 61.5 / 84.6 % |
| shipped (upstream XFeat) | 350.0 | 54.8 % | 61.5 / 80.8 % |
| semi-dense | 572.7 | 55.3 % | 30.8 / 53.8 % |
| LighterGlue, 1024 points | 303.2 | 62.5 % | 53.8 / 80.8 % |

**Result.** Two of the three bars are reversed. The upstream port gains 8.2 %
correct matches and 3.4 points of precision on real pairs, not 38 %, and the
fit rates are equal (the box difference is one pair); what survives is that it
is not worse, it is more precise, and it is upstream's own code. Semi-dense
stays rejected (30.8 % against 61.5 %). LighterGlue's 9-point lead on warped
frames does not appear: it fits less often than the cosine matcher and ties on
the box, with better precision. Section 93's quality bar is not met on real
pairs either.

**The 24-start rerun, and EdgePoint2.** `tools/studies/xfeat_real_pairs.py
--starts 24 --edgepoint2`: 78 of 504 real pairs survived the truth filter
(forward and downward clips, gaps of 15, 30 and 60 frames; 3 times the 26
above). EdgePoint2 (HITCSC, 14 variants exist; T32, S32 and S64 run, 1024
points, the 5x5 NMS and 4 px border of its own wrapper, our cosine matcher at
0.5 and 0.82) was scored by a paired bootstrap of 10 000 resamples, bar
written before the run: a Hailo compile is earned only if the lower 95 % bound
of its fit-rate difference to shipped is above -5 points, frame and box.

| method (78 pairs) | correct / pair | precision | fit right, frame / box |
|---|---|---|---|
| shipped (upstream XFeat) | 359.0 | 56.9 % | 65.4 / 84.6 % |
| pre-upstream | 330.0 | 52.8 % | 67.9 / 83.3 % |
| semi-dense | 560.8 | 55.6 % | 34.6 / 67.9 % |
| LighterGlue, 1024 points | 323.9 | 65.2 % | 57.7 / 83.3 % |
| EdgePoint2 S64 | 210.2 | 66.8 % | 42.3 / 75.6 % |
| EdgePoint2 S32 | 207.7 | 66.3 % | 42.3 / 71.8 % |
| EdgePoint2 T32 | 195.7 | 65.9 % | 41.0 / 71.8 % |

Difference to shipped, frame fit / box fit, points, 95 % interval:

| method | frame fit | box fit |
|---|---|---|
| EdgePoint2 S64 | -23.1 [-33.3, -12.8] | -9.0 [-16.7, -2.6] |
| EdgePoint2 S32 | -23.1 [-33.3, -12.8] | -12.8 [-20.5, -6.4] |
| EdgePoint2 T32 | -24.4 [-34.6, -15.4] | -12.8 [-20.5, -6.4] |
| LighterGlue 1024 | -7.7 [-15.4, -1.3] | -1.3 [-5.1, +2.6] |
| pre-upstream | +2.6 [-3.8, +10.3] | -1.3 [-6.4, +2.6] |
| semi-dense | -30.8 [-42.3, -19.2] | -16.7 [-26.9, -6.4] |

**Result.** EdgePoint2 is rejected, by a margin no spread rescues: 23 points
below shipped on the frame fit, with an interval that never comes within 12
points of the -5 bar, and 150 fewer correct matches a pair. It is more precise
(66 against 57 %) and cheaper (0.5 to 0.6 GFLOPs against XFeat's 1.33 in the
authors' table), which is the trade its paper makes, and the anchor needs the
fit. The two matcher thresholds gave the same numbers. No Hailo parse is
attempted. This also answers the earlier worry that 26 pairs were too few to
judge a 1 to 2 point edge: the verdict is not an edge.

The same table moves a second conclusion. LighterGlue at 1024 points, the one
option that beat shipped on warped frames, is **below shipped on frame fit
(-7.7, interval excludes zero) and level on the box (-1.3, [-5.1, +2.6])**,
with higher precision. Section 93's quality bar is not met on real pairs at
any sample size here, so the Hailo port of LighterGlue is carried on to its
own emulation bar and a finished result, but it has no measured benefit to
buy: adopting it would need a case this study does not show.

**LiftFeat (2026-11-20), same 78 pairs, same bar.** `--liftfeat DIR`, a
clone of lyp-deeplearning/LiftFeat at its own `extract`, the 1024 best points
by score, our cosine matcher at 0.5 and 0.82, written before the run to the
EdgePoint2 bar (and to its bead's: adopt only at +5 points). Its first run
read 0.0 correct matches, and that was **the harness, not the model**: its
`extract` normalises over the keypoint axis (descriptor norm 0.3), so every
cosine score fell under the cut; the harness now makes the rows unit and a
frame matches itself 726 of 726 before the study runs.

| method (78 pairs) | correct / pair | precision | fit right, frame / box | frame fit vs shipped | box fit vs shipped |
|---|---|---|---|---|---|
| shipped | 359.0 | 56.9 % | 65.4 / 84.6 % | -- | -- |
| LiftFeat @0.5 | 306.2 | 61.7 % | 57.7 / 79.5 % | -7.7 [-15.4, +0.0] | -5.1 [-11.5, +0.0] |
| LiftFeat @0.82 | 306.2 | 62.4 % | 57.7 / 76.9 % | -7.7 [-15.4, +0.0] | **-7.7 [-14.1, -1.3]** |

LiftFeat is rejected: the lower bound of the box fit is -11.5 and -14.1
against the -5 bar, 53 fewer correct matches a pair, and it costs 4.96 GFLOPs
against XFeat's 1.33 in its own table. It is more precise than shipped, as
EdgePoint2 was; the anchor needs the fit. No Hailo parse is attempted.

**Open.** What LighterGlue costs on the chip, if it quantises (bead
po7.15.1.1), is still worth knowing and is being measured.

**Where the frame goes, on Kutum.** One downward frame through the shipped
Hailo path, 1024 points, 40 runs: 15.69 ms p50, of which 6.23 ms is the chip
and the copy and 9.46 ms is the CPU post-process. Inside the post-process,
the bicubic descriptor sampling took 6.47 ms; softmax and pixel shuffle 0.82,
NMS 0.41, reliability 0.29, map normalisation 0.17. The sampler is now one
float32 gather of a pixel-major copy per tap instead of a float64
boolean-indexed loop: 2.77 ms against 23.66 ms on Kutum for the sampler
alone on random maps, the largest difference from the old sampler 7.2e-7.
End to end on the same camera frame, 60 runs: **15.77 ms to 11.35 ms p50**
(p90 15.98 to 11.41), the same keypoints and a minimum descriptor cosine of
1.000000 between the two. Moving the post-process onto the chip is now worth
at most the remaining ~5 ms.

## 93. LIGHTERGLUE ON THE ANCHOR'S CPU — better fits, but not inside the 333 ms anchor cycle (2026-11-19)

Section 92 left LighterGlue as the one matcher that beat the shipped path.
`tools/bench/lighterglue_export.py` writes it to ONNX (all six layers, no
pruning or early stop, which do not export; the log-assignment agrees with
kornia's unpruned network to 3.4e-4), and `xfeat_reliability.py --glue`
scores it on the shipped keypoints and descriptors, same 120 pairs.

**Bar, written before the run:** ship it if the target-box fit rises by at
least 5 points over the shipped matcher and the per-frame cost fits the
anchor's 333 ms at 3 Hz with the detectors running.

| matcher on the shipped features | points | correct / pair | precision | fit right, frame / box | Kutum, 2 threads / 4 threads |
|---|---|---|---|---|---|
| cosine, mutual, 0.82 (shipped) | 1024 | 232.6 | 55.9 % | 51.7 / 61.7 % | -- |
| LighterGlue | 1024 | 282.0 | 79.0 % | 61.7 / 70.8 % | 378.5 / 292.0 ms |
| LighterGlue | 768 | 217.5 | 79.6 % | 60.0 / 65.8 % | -- |
| LighterGlue | 512 | 144.3 | 78.9 % | 56.7 / 55.8 % | 130.6 / 96.9 ms |
| LighterGlue | 256 | 66.7 | 73.3 % | 45.0 / 43.3 % | 52.6 / 39.2 ms |

Kutum's times are one pair, matcher alone, idle stack; the bank matches up to
four references a frame.

**Decision.** Not in the per-frame path. On warped frames at 1024 points it clears the
quality bar by 9.1 points (section 92's real pairs did not confirm it) and costs one anchor cycle per pair; at 768 it fits
the time and misses the bar (+4.1). It beats upstream's own sparse-plus-glue
pairing (section 92) because the shipped features are now upstream's with
the edge rule.

**A second chance does not work as written.** The plan was to call
LighterGlue only when the cosine matcher's fit missed the 15-inlier bar. On
all 120 pairs the cosine fit cleared 15, including the ones whose fit was
wrong, so the trigger never fired. An inlier count cannot say when the fast
matcher failed; that needs a different signal, or a caller that is already
off the 3 Hz cycle: loop-closure verification and re-acquisition after the
lock is lost.

## 94. VISUAL ODOMETRY FROM XFEAT — LK already does it better inside the same solver (2026-11-19)

The flow node fits one similarity transform per interval
(`flow_math.solve_planar_motion`): the optical axis's translation, the image
yaw rate and the scale rate, from LK tracks. An XFeat odometry rung could
only earn its chip time by giving that same solver better correspondences.
`tools/studies/vo_downward.py` feeds the shipped solver from both trackers
and changes nothing else. Truth is exact: real downward archive frames (three
clips, caustics included) moved by a known similarity each step, each frame
degraded independently; 4 base frames a clip, 20 steps, two regimes.

**Bar, written before the run:** XFeat earns a rung only if, at large steps,
it refuses at least 20 points fewer intervals or its yaw error is at most
0.7x LK's with translation no worse, and at small steps it is within 10 % of
LK on both.

| regime | tracker | refused | translation err p50 / p90 | yaw err p50 / p90 | dev-box CPU |
|---|---|---|---|---|---|
| small (1-3 px, <= 0.5 deg) | LK, shipped | 0.8 % | 0.10 / 0.51 px | 0.021 / 0.117 deg | 11.1 ms |
| small | XFeat | 0.0 % | 0.41 / 0.92 px | 0.092 / 0.239 deg | 145.7 ms |
| large (8-30 px, 2-8 deg) | LK, shipped | 3.3 % | 0.21 / 1.01 px | 0.084 / 0.369 deg | 13.7 ms |
| large | XFeat | 0.0 % | 0.33 / 0.65 px | 0.095 / 0.252 deg | 147.3 ms |

On real consecutive frames (no truth; availability only) both fit 100 % of
24 intervals at a 1- and a 6-frame gap; LK's one-motion residual is lower
(0.18 against 0.86 px, 0.54 against 1.07 px).

**Decision.** No XFeat odometry rung: at the step sizes the downward camera
sees, LK is four times more accurate, and at large steps XFeat's only
advantage is a 3-point refusal rate and a shorter tail. XFeat keeps the job
LK cannot do, finding a place again seconds or minutes later (the anchor and
loop closure). XFeat's time here is ONNX on the CPU; on the chip the whole
frame is 11.4 ms (section 92), which changes the cost, not the accuracy.

**Not tested here**: the image yaw as an observation of the board gyro's bias
in the localiser. Today it estimates the camera-to-gyro time offset and
cross-checks the gyro's axis and sign, and the localiser does not read it.

## 95. ONE HAILO-8, THREE NETWORKS — XFeat at the anchor's rate costs the detectors nothing, and scheduler priority buys nothing (2026-11-19)

`tools/bench/hailo_share.py` on Kutum: the shipped `HailoDetector` (forward
`gate_sharks`, downward `bin_fire_blood`) and `XFeatHailo` on the process's
one VDevice under ROUND_ROBIN, each in its own thread, paced at its own rate,
one real downward frame for all, 15 s per condition. Latency is the call,
submit to result, host decode included.

**Bar, written before the run:** sharing is acceptable when, with XFeat at
the anchor's 3 Hz, both detectors keep their rate within 2 % and neither
detector's p90 rises more than 5 ms. Priority is worth setting when, with
XFeat flat out, it brings the detectors' p90 back within 5 ms of alone.

First run, downward asked for 60 Hz:

| condition | forward Hz, p50 / p90 ms | downward Hz, p50 / p90 ms | XFeat Hz, p50 / p90 ms |
|---|---|---|---|
| detectors alone | 30.1, 23.91 / 28.88 | 44.9, 22.74 / 26.32 | |
| + XFeat at 3 Hz | 30.1, 24.48 / 29.36 | 42.6, 23.11 / 27.43 | 3.1, 26.27 / 30.39 |
| + XFeat flat out | 30.1, 28.89 / 31.46 | 31.1, 32.23 / 38.57 | 30.1, 32.86 / 40.22 |
| flat out, detectors at priority 31 | 30.0, 28.82 / 30.28 | 30.7, 32.38 / 38.56 | 29.5, 32.80 / 39.68 |

**FAIL on all three.** The downward detector never reached 60 Hz even alone
(44.9 Hz): a saturated stream, so any other work comes out of its rate, and
XFeat at 3 Hz took 5 % of it. A second run, with the downward detector at a
rate it holds (30 Hz), reported separately and not as a re-scoring:

| condition | forward Hz, p50 / p90 ms | downward Hz, p50 / p90 ms | XFeat Hz, p50 / p90 ms |
|---|---|---|---|
| detectors alone | 30.1, 33.03 / 33.49 | 30.1, 20.89 / 29.03 | |
| + XFeat at 3 Hz | 30.1, 33.11 / 33.79 | 30.1, 20.98 / 25.58 | 3.1, 27.14 / 28.22 |
| + XFeat flat out | 30.0, 31.96 / 37.98 | 30.1, 27.55 / 32.95 | 28.7, 33.73 / 41.42 |
| flat out, detectors at priority 31 | 30.0, 29.81 / 39.02 | 30.1, 26.32 / 35.22 | 30.1, 32.94 / 39.17 |

PASS at the anchor's rate and flat out; priority FAIL.

**Result.** A call takes 20 to 33 ms where the chip needs about 10 (the
comment in `detection/hailo_device.py`) and XFeat's chip share is 6.2 ms
(section 92): the three networks queue for the host, not for the chip (retracted below: it is the chip). At
3 Hz XFeat moves no detector rate and no p90 beyond noise when the detectors
run at rates they hold. Scheduler priority 31 for the detectors changed
nothing in either run (p90 within 1.5 ms, once worse), as expected when every
caller is a blocking thread with one frame in flight: there is never a queue
for the scheduler to reorder. So the stack sets no priority. The downward detector's own 45 Hz ceiling
with two detectors is the larger finding, and is its own item.

**Retracted the same day: the queue is the chip, not the host.** The sentence
above inferred host time from a call longer than an assumed 10 ms of chip; it
was never split. `tools/bench/hailo_stages.py --pair` times each step of
`HailoDetector.infer` on Kutum, forward `gate_sharks` at 30 Hz and downward
`bin_fire_blood` at 60 Hz, one Sonix frame, 12 s per condition. Bar written
before the run: the stage whose median grows by at least half the downward
call's growth from alone to paired owns the ceiling.

| network, condition | letterbox | ready | chip (run_async + wait) | decode + boxes | call | rate |
|---|---|---|---|---|---|---|
| forward, alone | 0.36 | 0.03 | 15.82 | 0.03 | 16.24 | 30.1 Hz |
| downward, alone | 0.35 | 0.03 | 13.49 | 0.07 | 13.94 | 60.1 Hz |
| forward, paired | 0.41 | 0.03 | 24.62 | 0.03 | 25.42 | 30.1 Hz |
| downward, paired | 0.38 | 0.03 | 22.60 | 0.07 | 23.09 | 45.1 Hz |

(p50, ms.) The downward call grew 9.14 ms, of which the chip stage 9.11:
**the ceiling is the chip.** Host work is under 0.5 ms a call. Each network
needs 13.5 to 15.8 ms of chip alone, not 10, and 30 Hz forward plus 60 Hz
downward asks for 30 x 15.8 + 60 x 13.5 = 1284 ms of chip a second: 128 %
of one Hailo-8. Paired, each call waits for the other network's turn, and the
downward rate settles where the chip is full (45 x 13.5 + 30 x 15.8 = 1081 ms
a second, the switching between network groups included). XFeat's 6.2 ms at
3 Hz is 1.9 % of the chip. What buys downward rate is chip time: a smaller
input for the downward model, or a lower asked rate; host work cannot.


## 96. STARK-LIGHTNING AS A LADDER RUNG — 6.7 ms a call on the Hailo-8, and no longer a hold than the follower (2026-11-20)

`tools/studies/stark_rung.py` on Kutum, `stark_lightning_repvgg_a0` from
Hailo Model Zoo v2.20 compiled for the Hailo-8 (the Model Zoo's own crop
factors and corner decode), against the shipped follower (`tracking/follower.py`)
and a `frozen` seed box. Truth is the detector's strong boxes (conf >= 0.45,
`gate_sharks`), hidden from all three after the seed; a rung holds while IoU
>= 0.5, up to a 2.5 s horizon (the measured p99 gap). Four archive clips:
gate.mkv, gate90.mp4 (class gate), torpedo.mkv, torpedo_1.mkv (class shark).
Bar written before the run (bead po7.16): the paired hold difference, STARK
minus follower, has median > 0 and a 95 % bootstrap lower bound > 0 over at
least 30 windows; then a chip-cost run. Falsifier: the frozen box must hold
least.

**The first full run failed its falsifier.** Over all 575 windows the frozen
box held a median 2.50 s (96 % of gate.mkv's 459 windows to the horizon): the
gate barely moves in frame, so standing still scores perfectly and the test
cannot rank following. The bar was then restricted to MOVING windows, chosen
from truth alone (the frozen box fails inside the horizon). That rule came
after seeing the failure and is stated as such in the script.

| windows | n | follower median | STARK median | frozen median |
|---|---|---|---|---|
| all | 575 | 2.50 s | 1.73 s | 2.50 s |
| moving | 49 | 2.10 s | 2.50 s | 1.67 s |
| moving, gate.mkv | 19 | 1.39 s | 2.29 s | -- |
| moving, gate90.mp4 | 23 | 2.50 s | 2.50 s | -- |
| moving, torpedo + torpedo_1 | 7 | 1.67, 1.75 s | 2.50 s | -- |

Paired over the 49 moving windows: STARK minus follower median +0.00 s, 95 %
interval [+0.00, +0.00], mean +0.16 s. Falsifier ok on these windows. STARK
call p50 6.7 ms (crop and copy included) on the Pi with nothing else on the
chip.

**Result: STARK is rejected as a rung.** The bar asks for a paired median
above zero and it is zero: on most moving windows both rungs reach the
horizon. Where they differ STARK tends to hold longer, but 49 windows do not
show it, and on the still windows it is clearly worse: on gate.mkv it loses
the gate in a median 0.25 s where the follower holds 2.50 s (a large, thin,
hollow target; the template is mostly water). A rung that drops a still
target is a regression the moving-window gain does not buy back. The chip-cost
run was not made (the accuracy clause failed first). Reopen with a footage
set that has more motion in frame, and score still and moving windows
separately.

## 97. MONOCULAR DEPTH ON THE HAILO-8 — no network in the Model Zoo carries the floor's scale, so none can give flow its height (2026-11-20)

`tools/studies/depth_scale_check.py` on Kutum. Flow refuses without the
height above the floor (V-9); a network reading metric height off one frame
would remove that input (bead po7.17). Exact truth without a rig: crop the
central 1/z of a floor frame and resize it back, which is the same flat floor
seen from 1/z of the height. A metric network must report the centre median
depth scaled by 1/z (or disparity by z). Bar written before the run: within
10 % of that, at z = 1.5 and 2.0, median over frames. Falsifier: `--control`
scales each output to unit median, as an affine-invariant network does, and
must fail. 30 downward archive frames (octagon bottom, bin, torpedo down).

| network (HAILO8 HEF) | call | ratio at z 1.5 (needs 0.667 / 1.5) | ratio at z 2.0 (needs 0.5 / 2.0) |
|---|---|---|---|
| scdepthv3 (256x320) | 5.6 ms | 0.997 [p10 0.972, p90 1.021] | 0.987 [0.965, 1.017] |
| fast_depth | 3.2 ms | 0.873 [0.697, 1.176] | 0.864 [0.615, 1.101] |
| depth_anything_v2_vits (224x224) | 36.3 ms | 1.092 [0.709, 1.475] | 1.008 [0.547, 1.702] |
| control (unit-median scdepthv3) | -- | 0.997 | 0.987 |

**Result: all three refused for height.** None moves toward either target;
scdepthv3 reads the same as the unit-median control, so its output carries no
scale at all, and the other two scatter around 1. This is what their training
predicts (scdepthv3 self-supervised up to scale, Depth Anything relative,
fast_depth indoor supervised on NYU at a different camera), and the water
does not change it. The falsifier failed as it must. There is no positive
control (no network on hand is known to carry scale on this camera), so a
pass would have needed the bench and water checks the bead names before
shipping. Height stays the barometer plus `pool_depth_m`, or the downward
flow's implied height (section 5, 0.69 to 0.72 m against 0.72 taped).

## 98. THE DETECTOR FAMILY — yolov8n matches yolo11n after INT8 and runs 3.3x faster on the Hailo-8 (2026-11-20)

**Question.** Both cameras are to be 120 fps global-shutter. Section 95 has two
3-context YOLO11 models sharing the chip at about 51 inferences a second. Does a
single-context family give that rate back without losing targets?

**Bar, written before the compile** (bead po7.15.7): yolov8n becomes the training
default if its INT8 HEF is within 0.02 mAP50 of yolo11n on the held-out test
split, compiles single-context, and runs at least twice yolo11n's chip rate.

**Method.** Same data (torpedo_v1, 5 classes), same 80 epochs, same harness
(`tools/bench/hailo_compile.sh --finetune off`, DFC 3.34, 1024 real calibration
frames). Chip rate: `hailortcli benchmark --time-to-run 10`, HW-only, Kutum,
nothing else on the chip. Accuracy: every test image through the compiled HEF on
the Hailo (`HailoDetector`, conf 0.001), scored against the labels, COCO
101-point AP at IoU 0.5. The scorer's self-test reads 0.995 for labels fed back
as predictions (the 101-point ceiling, which is also why training read 0.995)
and 0.000 for boxes shifted one width.

| | contexts | chip FPS | HW latency | INT8 mAP50, test (42) | valid (13 readable) |
|---|---|---|---|---|---|
| yolo11n | 3 | 97.8 | 8.33 ms | 0.981 | 0.995 |
| yolov8n | **1** | **319.3** | **6.27 ms** | **0.981** | 0.995 |

The shipped gate_sharks (yolo11, 3 contexts) reads 95.3 FPS by the same method,
which agrees with the 51 a second two of them share in a live launch.

**Verdict.** Passes every clause: equal accuracy, single context, 3.27x the
rate. yolov8n is the training default from here. Per class the two differ only
in which class costs them (yolo11n loses on class 3, yolov8n on class 2), on 42
images; a larger held-out set is what would separate them, if anything does.

**Against the uncompressed models** (2026-12-15, the same 42 images and `hef_map.py` scorer, conf 0.001,
IoU 0.7): yolov8n 0.982 and yolo11n 0.988, so INT8 cost 0.001 and 0.007. The script the compiler stored in
each `.har` has fine-tune off as asked, and every class output ends in a sigmoid.
At two cameras of 120 fps, yolov8n asks 75 % of the chip (240 / 319); yolo11n
could not (245 %).

## 99. LOCALIZATION ON A REAL BENCH RECORDING — state, verdict and verbs replayed; 7 cm at rest, ZUPT rate is not the limit (2026-11-20)

**What.** `bag_srot_bench_rest_20260924_145631`: 30 min of the real SROT board on the
bench, disarmed, hull still, so the true displacement is zero. `/arati/imu` and
`/arati/state` replayed at 1x on Kutum (Jazzy; Humble's `ros2 bag` cannot read this
bag's metadata) into this branch's `localization_node`; a probe on the same graph
recorded `/arati/localization/state` and called `locate` and `go_to` through the real
`LocalizationBridge` before and after publishing an anchor heading. The bag holds no
demand, so a zero demand was streamed at 20 Hz, as a disarmed board reports it.

**Bars, written before the run.** State at 10 Hz +-10 %. ZUPT on: aided, NOT usable
with reason "heading not anchored" until the anchor, usable after it, drift under 5 cm
(the 2026-09-11 bar). ZUPT off (control): unaided, runaway over 1 m. `locate` and
`go_to` refuse before the anchor; after it `go_to` refuses while sigma exceeds the
tolerance.

| run | state rate | verdict before / after anchor | max drift from start | sigma at end | ZUPTs | gaps |
|---|---|---|---|---|---|---|
| ZUPT on | 10.00 Hz | not anchored / USABLE | 0.070 m to 98 s; 0.206 m at 100 s, back to 0.10 m | 1.11 m | 232 / 240 s | 0 |
| ZUPT off | 10.00 Hz | not anchored / unaided | 9 m at 10 s, 78 m at 30 s, 1665 m at 140 s | 163 m | 0 | 0 |

- **Verdicts: pass.** Every refusal named the right reason; `go_to` was refused after the
  anchor at sigma 1.06 m against a 0.30 m tolerance, which is correct: nothing had fixed
  position. The accepting path of `go_to` was NOT exercised on this data (it needs a fix
  or flow); its unit tests cover it.
- **Drift: fails the 5 cm bar by 2 cm**, the same 7 cm the 2026-09-11 live run reported
  in x. The recording is not perfectly still: the gyro exceeds 0.02 rad/s at 3 s and
  at 98-99 s, which is where the 7 cm and the 0.21 m spike are; between them the
  position walks about 1.4 mm/s.
- **The ZUPT rate is not the limit.** A/B, bar written first (treatment passes if drift
  goes under 5 cm with 0 gate flips): a sliding stillness window, ZUPT up to 50 Hz
  instead of about 1 Hz. The counter proved the knob took (11 420 ZUPTs vs 232); drift
  0.171 m vs 0.203 m, end sigma 1.01 vs 1.11 m. **Rejected**: no material gain for 50x
  the updates.
- **Caution: "aided" is not "position good".** In the ZUPT-off control the gate read
  `aided` for the first 20 s while the position ran 9 m, because a cold filter's
  velocity sigma sits under the gate by design (inekf `_velocity_is_observed`). `usable`
  can therefore read true in that window after an anchor; `go_to` still refuses on
  sigma (5.6 m at 10 s). Read sigma, not the word.
- **Fixed by this run (BUGS B-132).** Before any input the node logged "aiding
  restored"; and a hull never thrust waited the 3 tau coast settle for its first ZUPT:
  **0.707 m in the first 2.7 s** before the fix, **0.083 m** after, same replay.

**Method trap.** Background jobs of a non-interactive shell ignore SIGINT, so `kill -INT`
left three bag players running; their interleaved IMU read as 10 359 gaps and positions
of 10^6 m. Every number above is from a run with 0 gaps and no player left after it.

**Added the same day.**

- **The go_to accepting path, on the same recording.** After a prop-style fix at
  (0, 0), sigma 0.05 m, the state read sigma 0.06 m and `go_to(1, 0)` was accepted: 30
  frames at 10 Hz of `lat -0.30` (30 % to port; the hull faced 90 deg, the goal was due
  north), no yaw or depth, ending neutral; TIMEOUT after 3 s, true, the hull never moved.
  A goal inside the tolerance: ARRIVED, one neutral frame.
- **`usable` needs a measured velocity** (`AID_MAX_AGE_S` = 2.0 s): a flow or ZUPT fused
  within 2 s. A still hull ZUPTs about once a second (232 in 240 s above), so this allows
  one missed window. It closes the 20 s of "aided" on a cold, unaided filter.
- **The tile grating needs `tile_decimate` >= 2.** Rendered grid, 40 px period, Gaussian
  blur sigma 3 px, noise sigma 10, angles 0-85 deg in 5 deg steps: at x1 every angle was
  refused (peak share 0.008-0.019 against the 0.01 bar, the peak spread over more bins
  than the share window holds); at x2 and x3 every angle read within 0.2 deg, share
  0.034. The node now refuses x1 while `tile_m` is set.
- **The accelerometer bias prior was 17 sigma off what this board measures.** The
  ledger's static IMU table measures the bias at 0.167 m/s^2; the filter's prior was
  0.01 (`P0_bias`, shared with the gyro), so it could not learn it, and every ZUPT
  shoved position by the same biased innovation. A/B, bar written first (pre-anchor
  drift under 5 cm, no new rejects or gate flips), same 240 s replay, prior printed
  in-process by the node:

  | `ACCEL_BIAS_PRIOR` | first 5 s | walk 5-95 s | after anchor, 120 s | rejects | flips |
  |---|---|---|---|---|---|
  | 0.01 | 0.083 m | 0.155 m | 0.078 m | 0 | 1 |
  | **0.2** | 0.083 m | **0.0094 m** | **0.0089 m** | 0 | 1 |

  **Shipped 0.2** (covers 0.167). The bar as written still fails on the first second:
  0.083 m is the bias integrated before the first ZUPT can fire, 0.5 * 0.167 * 1^2,
  on deck and before any anchor or fix. After it the still hull holds under 1 cm,
  through the 98 s bench knock that moved the old filter 0.21 m.
- **Truth, before water: `tools/studies/localization_candidates.py`.** A 60 s pool route
  (15.2 m, two cruises at 0.4 m/s, a 90 deg turn, four stops) flown kinematically, every
  input synthesised at the node's rates and sigmas (board numbers from the static IMU table
  above), the real `RIEKF` scored against the route; 5 seeds per arm. Bars in the file's
  docstring, written first. `--self-test`: perfect sensors 0.001 m; a 5 % scale error
  chosen on purpose reads 3.71 % of distance (window 3.5-6.5 %). PASS.

  | arm | result | bar |
  |---|---|---|
  | A1 bias prior 0.01 / **0.2**, in motion | rms 0.051 / **0.050 m** | 0.2 within +10 %: **PASS** |
  | A2 flow scale 0 / 2.5 / 5 % | final 0.58 / 1.65 / 3.46 % of distance | characterisation |
  | A3 one fix at 6 s, 5 % scale, second correct fix at 59 s, **no floor** | **accepted 2 of 5**; believed 0.153 m, was 0.5-0.7 m off | after <= own error + 5 cm: **FAIL** |
  | A3 the same, fix at 20 s, no floor | accepted 4 of 5 | **FAIL** |
  | A3 both, **`FLOW_SCALE_SIGMA` 0.036** | **accepted 5 of 5, and 5 of 5**; believed 0.59 / 0.39 m | **PASS** |
  | A4 12 s flow dropout mid-cruise | 0.099 m at its end, against 0.088 m with no dropout | characterisation |

  The bar first written for A3, "under 0.30 m after the fix", failed in every arm including
  the accepted ones: a sigma-0.15 m fix lands over 0.30 m from truth 13.5 % of the time on its
  own, so that bar scored the fix's noise, not the filter. Kept here; the bar meant was
  "accepted, and no worse than the fix's own error plus 5 cm".

  **Shipped: `FLOW_SCALE_SIGMA = 0.036`** (`inekf.py`), the worst of the three §13 slides,
  the same value as arati_vision's `FLOW_SCALE_SIGMA_FRAC` (`test_one_scale_error.py`
  holds them equal; it first shipped as a hand-rounded 0.035, and the table above was re-run
  at 0.036 with the same verdicts): after a fix the horizontal sigma is held at no less than
  sqrt(sigma_fix^2 + (0.036 x distance)^2). Without it the filter's position sigma came from
  per-sample flow noise only, which integrates like a square root while a scale error grows
  with distance; a filter one fix in was certain and wrong, and refused the correction.
  A1, A2 and A4 are unchanged by it to the millimetre. `test_scale_error_floor.py` fails
  with the floor removed. Consequence for `go_to`: from a 0.15 m fix, sigma reaches the
  0.5 m default tolerance after about 13.2 m (7.2 m at 0.3 m), and `go_to` then stops until
  the next fix, which is the honest answer. The DSL's `go_to` warns before a leg longer than
  that (`reach_m`, `test_go_to_reach.py`), so a route is planned with a fix every ~10 m.

  Not covered by 0.036: a sloping floor. Flow scale is height above the floor; the course
  file's floor goes from 1.28 to 2.0 m, so one assumed depth is up to 30 % wrong at 0.5 m
  hull depth. A floor-depth map is bead es5.7.

- **ZUPT stillness, magnitude against per axis (B-139), 2026-11-20.** Bar, written first: on
  the real bench recording (1x on Kutum, zupt on, anchor at 120 s, 240 s), the per-axis
  veto applies no fewer ZUPTs and walks no further at rest than the magnitude veto it
  replaces, within 1 mm. Result: 232 and 232 ZUPTs; still-hull walk 5-95 s 9.3 and 9.4 mm;
  after the anchor 9.3 and 8.9 mm. **PASS**. The case it exists for, +-0.4 m/s^2 sideways
  with the gyro quiet, applied 3 ZUPTs in 3 s under the magnitude veto and none per axis
  (`test_a_hull_shaking_without_turning_is_not_still`). `STILL_ACCEL_SPREAD` 0.25 m/s^2 is
  unchanged; it now bounds each axis.

---

## 100. HEIGHT FROM A DEPTH CHANGE: passes a flat synthetic floor, fails real water (2026-11-21)

`tools/studies/heave_height.py`, bead dg7. The question: before the first prop fix, a
sloping untiled floor leaves flow on the middle of the soundings, up to 0.36 m off at a
0.72 m spread. Sink by dd and the floor's image magnifies by s = h_before / h_after, so
height = dd / (s - 1): the barometer and the tracked points alone, with focal length and
refraction cancelling. Each bar below was written before its run.

| run | estimator | result | bar |
|---|---|---|---|
| synthetic, 60 heaves of 0.15 m, 5 mm baro | two-point dd / (s - 1) | RMS 4.8 cm, worst 15.3 cm | **missed** (3 cm, 8 cm) |
| same, ECC-refined scale | | RMS 4.80 cm: no change | the error is the barometer |
| synthetic, 0.5 m descent, **16.4 mm** baro at 22 Hz (§ "Bar30 noise") | line of depth against 1 - 1/s over every sample | RMS 1.47 cm, worst 4.56 cm, \|err\|/sigma p99 2.28 | **pass** |
| synthetic slope 1.28 to 2.00 m | same | worst 0.048 m against the middle's 0.360 m | **pass** (0.08 m) |
| **AQUALOC harbour, real water** | same, fisheye undistorted | **58 of 74 heaves answered, median 36 %, p90 84 %, bias -17 %; 67 % within 3 sigma** | **falsified** (median 15 %) |

Two simulator corrections came before the passing runs, each logged in dg7 before its rerun:
the first bar assumed 5 mm barometer noise where the ledger says 16.4 mm, and the first
texture (256 px/m) was a blur below 0.7 m, so the study measured its renderer.

Real water does not improve with a larger change (|dd| >= 0.3 m: 53 %; >= 0.45 m: 37 %), and
no time shift between pressure and frames removes it (a sweep of -1 to +1 s on sequence 1:
best median 21 % at 0 s, dives and rises both low). The model assumes a flat floor and a
magnification-only image change; a hull that translates and pitches over a seabed with
relief breaks both. A tiled pool floor is flatter than a harbour, so this is not proof it
fails in a pool, but nothing ships on a synthetic pass: the estimator lives in the study,
not in flow.

**What closes the gap instead:** `tile_m` (the grating is a direct height and comes first),
an early first prop fix, and the real ask, a downward range sensor (hardware team).

---

## 101. THE TILE GRATING WITH A LANE LINE IN VIEW: fixed on rendered truth, unproven on real footage (2026-11-21)

`flow/tile_grating.py`, `tools/studies/tile_grating_real.py`, bead v8j, BUGS B-144. Flow
takes its height from the grating first, and it had only ever seen tiles with nothing else
on the floor. Each bar was written before its run.

| case (rendered, 60 floors each; `measure()` at /3 as flow calls it) | before | after |
|---|---|---|
| tiles only | median 0.34 %, worst 0.9 % | median 0.02 %, worst 0.14 % |
| lane 0.3x period | 16/30 answered, median 56 %, worst 113 % | 60/60, median 0.12 %, worst 0.84 % |
| lane 0.8x period | 9/30 answered, median 65 %, worst 146 % | 57/60, median 0.23 %, worst 1.59 % |
| lane-free sweep, 780 floors (period 40-90 px, angle 0-89 deg) | -- | 0 wrong, 0 refused, median 0.023 % |

Bar: >= 90 % answered, median < 2 %, worst < 5 % with a lane; no worse without. Met.

**Real footage** (archive `final_run/octagon_Bottom.mkv`, RoboSub, real tiled pool): there
is no tape in it, so the witness was the lane line, whose width over the tile period is the
same at every height. The run did not grade the grating: the lane detector also took basket
shadows (lane/period MAD 20 %), and the clip's fisheye and tilt make the two tile axes read
1.00 to 1.33 apart (median 1.11). That exposed a real limit, not a fix: on a view where the
tiles look non-square the grating takes the long axis in 45 % of frames and the short one
otherwise, so its height flips by that aspect. Our downward camera is a 64 deg lens with
mild distortion, so on the vehicle the aspect comes mainly from tilt.

**What a pass here does not prove.** The lane ratio and the axis ratio catch a reading that
jumps (a harmonic, a lane, glare). They cannot catch an error that scales every reading
alike: a wrong `tile_m`, or the focal length in air (the water one is 1.333x). Only a tape
does: `tile_grating_real.py VIDEO --tape-m H --tile-m T [--water]`, bar median < 3 %, p95
< 6 %. On a synthetic clip with known truth it reads 0.2 %, and fails a 7 % wrong `tile_m`.

## 102. ONE TEAM HELD OUT: yolov8n stays, the held-out drop is inconclusive (2026-11-21)

`tools/studies/pool_holdout.py --holdout sauvc-finals`, after the `pole` class-map fix
(perception/model-pipeline.md). Train: ten other sources' own train splits (50 371 images);
test: the held-out team's own test split (237 images, 445 boxes); in-pool: each other source's
own test split, scored alone. COCO start, 20 epochs, imgsz 640, batch 16, seed 0, `yolo val`
at its defaults.

**Bar, written before training** (`arati_data/holdout/sauvc-finals/BAR.md`):
premise confirmed if held-out mAP50 is more than 0.05 under the model's in-pool mean, rejected
if within 0.01, inconclusive between; yolo11n replaces yolov8n only at +0.02 held-out or more.

| in-pool source (own test split) | yolov8n mAP50 | yolo11n mAP50 |
|---|---|---|
| firizki sauvc-2025 | 0.980 | 0.978 |
| mahindra drum | 0.994 | 0.994 |
| mahindra gate-flare-combined | 0.973 | 0.972 |
| malocclusion sauvc | 0.837 | 0.811 |
| mdp sauvc-2025 | 0.995 | 0.995 |
| mecatron-2024 sauvc | 0.952 | 0.946 |
| muhammad-firzha-farhan sauvc | 0.849 | 0.857 |
| ntu sauvc-v3 (10 images) | 0.751 | 0.792 |
| sauvc flare | 0.971 | 0.980 |
| **mean** | **0.922** | **0.925** |
| **held-out team** | **0.882** | **0.872** |
| held-out gate / flare / drum | 0.992 / 0.680 / 0.975 | 0.992 / 0.687 / 0.937 |

**Result.** Family: FAIL for yolo11n (-0.010 against +0.02); yolov8n stays. Premise: yolov8n
0.040 inconclusive, yolo11n 0.053 confirmed, so inconclusive as a whole. One seed; a 0.01
difference is inside what a second seed could move.

## 103. BRIDGE COMPRESSION: off buys no latency, so it stays on (2026-11-21)

Kutum's bench (replay, the forward clip at 30 fps), the dev box over Tailscale. Two
foxglove_bridge instances on Kutum side by side, one with `use_compression` on (8765, the
shipped one), one with it off (8766); a websocket client on the dev box subscribed to
`/arati/vision/forward/stream/compressed` on both at once, for 15 s, and took receive time
minus the frame's header stamp. Both share the clock offset, so their difference is real.

**Bar, written before the run:** turn compression off only if that lowers the median by 5 ms
or the p95 by 10 ms, with no loss of rate.

| run | compressed median | other bridge median | p95, both |
|---|---|---|---|
| A/A (both compressed) | 17.5 ms | 21.9 ms | -- |
| A/B 1 (8766 uncompressed) | 19.3 ms | 16.9 ms | about 22 ms |
| A/B 2 | 19.2 ms | 17.8 ms | about 22 ms |

**Result.** FAIL for turning it off: the gain is 1.4 to 2.4 ms against a 4.4 ms difference
between two identical bridges, and the p95 does not move. Compression stays on
(`batighor.launch.py`); it is the tether's bandwidth it saves, which a slower link needs.

## 104. THE XFEAT ANCHOR costs each composed detector a third of its rate (2026-11-21)

Kutum's bench: fake board, `replay:=true batighor:=true`, the forward and downward clips
at 30 fps, both detectors unpaused, the B-147 fix in. A websocket client on the dev box
subscribed to both `detections` topics at once for 20 s, twice per condition. Only
`lock_anchor` changed (in the installed `vision_pi.launch.py`, restored after), checked
in the log (`follow=True anchor=False`).

**Bar, written before the run:** the anchor is the cause of the forward shortfall if,
with it off, forward detections reach 18.3 Hz (B-147's bar). Forward under 17 Hz with it
off falsifies that.

| condition | forward Hz | downward Hz | forward median / p95 age |
|---|---|---|---|
| anchor on (A) | 14.7, 13.2 | 14.7, 15.5 | 40.6 / 62.7 ms |
| anchor off (B) | 22.0, 21.8 | 20.9, 22.7 | 36.7 / 46.8 ms |
| anchor on (A) | 14.6, 14.2 | 12.5, 13.7 | 47.6 / 69.7 ms |

**Result.** PASS: the anchor is the cause. Off, both cameras run at the lock-off rate
(22.9 Hz, B-147), so the replay path costs nothing more. A GIL profile
(`py-spy --nonblocking --gil`, 20 s, anchor on) placed 21 % of held-GIL samples in
`_enrol_or_locate`: XFeat's host post (`keypoints_and_descriptors`, `sample_bicubic`)
and the bank match, in NumPy. Section 95 measured only XFeat's share of the chip, at
3 Hz, and that still holds; this is host time in the detectors' process, at the shipped
4.5 Hz per camera. The same cost applies with live cameras. Bead `arati-7ue`.


## 105. A TAB SWITCH IN THE DESKTOP APP blocked the page for seconds; Vulkan ends it (2026-11-21)

The dev box (RTX 2060 Mobile beside an Intel UHD 630, NVIDIA driver), Lichtblick 1.27
desktop at scale 2, on Kutum's bench (fake board, replay, both detectors unpaused). Found
when a pilot lost the helm on opening the Vision view: the Control Center's heartbeat is
a 1 s timer and the helm lets go after 3 s of silence.

**Method.** A 50 ms `setTimeout` chain in the page records the longest gap between its
runs; reset, click a tab (no screenshot, which blocks on its own), read it 4 s later.
Ten views, two rounds per condition, the app restarted between conditions with only the
ANGLE backend changed. A CPU profile of one switch (Map, 8 s) put 6.2 s in
`getShaderInfoLog`/`getProgramInfoLog` and 0.9 s in `getContext`: Lichtblick builds its
WebGL panels again on every switch, and three.js reads each shader's log, which waits for
the compile.

**Bar, written after the OpenGL rounds and before the Vulkan ones:** a switch must block
the page for less than the heartbeat's 1 s period on every view.

| backend | longest block per switch, ten views, two rounds |
|---|---|
| ANGLE on OpenGL (the default) | 1.5 - 4.9 s |
| ANGLE on Vulkan (`--use-angle=vulkan`) | 70 - 392 ms |

**Result.** PASS. Vulkan drew every view as OpenGL did (cameras with their overlays, the
hull in 3D, plots), and a pilot held the helm through 15 switches, the longest gap between
beats 1.1 s. With no Vulkan driver (`VK_ICD_FILENAMES` pointed at nothing) the flag left
the app with no WebGL at all, so `batighor_desktop.py` gives it only where the kernel's
GPU driver has its Vulkan ICD installed (`vulkan_flag`); `--no-vulkan` turns it off. A
browser on Kutum's page chooses its own backend: Chrome on another desk (GTX 1660 SUPER,
ANGLE on OpenGL ES) blocked 89-187 ms per switch over seven views, one round. That is a
different machine and backend, not an A/B against the desktop app.

## 106. THE BOARD'S YAW AT REST drifts 0.001 deg/min over ten minutes (2026-11-22)

The SROT board (rev 14, BNO085 AHRS) on Kutum's USB, on a desk, untouched, no Bar30, the
stack up (`bringup.launch.py vision:=true batighor:=true`). YAW_REF read `refused: noise`
throughout: the magnetic reference was not locked, so this is the fused heading without an
accepted magnetic fix.

**Method.** `/arati/state` yaw for 600 s, unwrapped; the drift is the least-squares slope,
the span max minus min. The scorer was run for 5 s first and read a still board as still
(+0.009 deg/min, span 0.001 deg). An earlier run was discarded: the board was turned
during it (heading 22 to 342 deg).

**Bar (bead 5ag.9, still half):** record the drift in deg/min; no pass/fail at rest.

| run | samples | drift | span |
|---|---|---|---|
| 10 min still | 13 134 over 600 s | +0.001 deg/min | 0.064 deg |

**Result.** At rest the board's heading does not drift measurably: 0.06 deg in ten
minutes. That is not the heading error that remains in the AQUALOC replay (bead 5ag.8,
75-177 deg), which comes from motion; the hand-yawed half against a heading truth
decides it. Not checked here: drift under rotation, with thrusters' magnetic fields, or in
water.

## 107. DE-ROTATION, FITTED ON A RIGID RIG: 98.5 % of a taped slide, against 63 % off (2026-11-22)

The SROT board (rev 14) on Kutum's USB with the Sonix downward camera taped rigidly to its
back (image top away from the USB connector), held by hand 0.445 m (tape) over a floor in
air. The board's gyro (`/arati/imu_rates`, 50 Hz) against the camera at 640x360.

**Method.** `tools/bench/flow_derot_calibrate.py` on a tilt about the lens, 30 s per axis,
k-fold held-out slope. Then `tools/bench/flow_derot_ab.py --lateral` on three 30 cm slides
along a ruler: every arm is a flow node on the same frames, so arms differ only by gain.
Height is a stand-in (`pool_depth_m` 0.445 with depth 0: no barometer is fitted).

**Bar, from the tool, before the slides:** a gain that fits better ships only if it reads
nearer the tape than the shipped value on every slide.

| fit | coupling S | gain | R2 | held-out rms | predicting zero |
|---|---|---|---|---|---|
| roll | +1.102 | -1.102 | 0.952 | 6.44 px | 29.43 px |
| pitch | +1.024 | -1.024 | 0.823 | 14.83 px | 36.42 px |

| arm, 30 cm truth | slide 1 | slide 2 | slide 3 | median | intervals used |
|---|---|---|---|---|---|
| shipped, gains 0 | 61.7 % | 75.6 % | 63.0 % | 63.0 % | 10-22 of 70-136 |
| fitted, -1.102 / -1.024 | 96.4 % | 98.5 % | 99.6 % | 98.5 % | 44-47 of 113-168 |
| old lens rig, +1.058 / +0.830 | 109.6 % | 108.2 % | 108.7 % | 108.7 % | 46-50 of 112-167 |

**Result.** PASS on this rig: the fitted gains read nearest the tape on all three slides,
with a spread (28.9-29.9 cm) far inside the arms' separation. Off, flow refuses most
intervals as rotation-dominated and loses a third of the travel; the old rig's gains,
opposite in sign, read 9 % long. The sign flip is the mount: S is a property of how the
camera sits on the IMU (section 12 said so), so these numbers do not carry to the hull.
The shipped default stays 0 until the hull's own fit passes this same A/B (bead po7.13).

**Changed the same night, by the owner's decision:** the fitted pair ships as the default
(`_GYRO_GAIN_X_DEFAULT` / `_Y`), because the hull will be re-fitted before any water run. Two
guards hold the gap: the flow node warns at start-up that the gains are the rig's, and the
published sigma keeps the full uncorrected rotation term for them (only gains set for the
mount earn the 0.10 residual), so a hull whose coupling differs is not reported as corrected.
Not covered: water, the hull's pivot, slides along the other axis.

## 108. THE CAMERA-TO-GYRO OFFSET IN THE FLIGHT MODE: td = -13.4 ms (2026-11-22)

The rig of section 107 (Sonix downward camera taped to the SROT board, rev 14, on Kutum),
twisted by hand about the optical axis at changing speed, 45 s per run, 0.445 m over the
floor. `tools/bench/td_measure.py` correlates the image's planar-fit yaw against all three
gyro axes; its `--self-test` recovered +23.0 / -11.0 / +4.0 ms injected offsets to within
0.3 ms and refused a steady turn before the run.

**Bar, from the tool, before the run:** every 15 s window at or above quality 0.5, and the
windows within 2.0 ms of each other.

| camera mode | td, whole run | quality | 15 s windows | spread | verdict |
|---|---|---|---|---|---|
| 1280x720 @ 60 (the tool's old fixed mode) | -11.43 ms | 0.77 | -11.90 / -10.87 | 1.03 ms | MEASURED |
| **640x360 @ about 200 fps (the flight mode)** | **-13.38 ms** | 0.90 | -13.36 / -13.34 | 0.02 ms | **MEASURED** |

**Result.** td = **-13.4 ms** in the flight mode, image yaw on gyro z with sign -, as on
2026-10-03. The two modes differ by 2 ms, so the offset belongs to the camera mode and a
value from another mode is not a substitute: the October entry (-11.3 ms, 1280x720,
which did not clear its own bar) is replaced as the flow node's starting value
(`FLOW_TD_MEASURED_S`). `td_measure.py` now records in the flight mode by default
(`--mode`). 13.4 ms is nearly three frames at 210 fps, so it is fed, never ignored.
Not covered: water, the hull's own mount, a change of the camera's exposure mode.

## 109. THE BOARD'S HEADING UNDER HAND MOTION: 3.5 deg rms AT NINE RETURNS (2026-11-22)

The rig of section 107 (SROT board rev 14 with the downward camera, on Kutum, manager running,
vision off), yawed freely by hand for 9.4 minutes: lifted to knee height, turned left and right
in full turns at any speed, and returned again and again to rest flush against one wall edge.
The truth is that edge: every rest has the same true heading, so any change in the board's yaw
between rests is error. Rests are found from the board's own gyro (every axis under 0.03 rad/s
for 4 s), not from the operator. `tools/bench/yaw_returns.py`, whose `--self-test` recovered a
chosen 2.0 deg/min drift and a chosen image bias and refused a run with no rests.

**Bar, from bead 5ag.9, before the run:** the board's yaw drift in deg/min recorded; image-rotation
yaw fused only if it cuts the heading error at the rests by at least half against the board's.

| rest | t (s) | board yaw error (deg) | image yaw error (deg) |
|---|---|---|---|
| 1 (reference) | 0 | 0 | 0 |
| 2 | 43 | +6.48 | +35.3 |
| 3 | 79 | +0.22 | +26.4 |
| 4 | 113 | -0.36 | +7.7 |
| 5 | 201 | -2.43 | -33.5 |
| 6 | 272 | -2.40 | -41.0 |
| 7 | 285 | +1.43 | -59.2 |
| 8 | 365 | +1.42 | -62.3 |
| 9 | 393 | -6.33 | -69.3 |
| **rms** | | **3.50** | **46.1** |

**Result.** The board's heading returns to the edge within **3.5 deg rms, worst 6.5 deg**, and the
error changes sign from rest to rest: it is scatter, not a drift (the line fit, -0.76 deg/min, is
carried by the last rest alone; at rest the same board drifts 0.001 deg/min, section 106). The
scatter includes how flush a hand sets the rig against a wall, so 3.5 deg is an upper bound on
the AHRS's own error. **Image-rotation yaw is not fused:** 46 deg rms, thirteen times the board's
error, against a bar that asked for half. Its integration loses every frame the planar fit
refuses, and hand turns lifted off the floor refuse often, so the method needs a steady view of
the floor that a hull at depth has and this rig did not. Not covered: water, a hull with
thrusters running (their currents near the magnetometer), turns at the hull's own rates.

## 110. ONE HAILO COMPILE, TIMED: 53.8 min, OF WHICH THE GPU OPTIMISE IS 24.5 (2026-11-22)

`octagon` (YOLOv8n, 4 classes: sos, rescue, survey, repair) compiled for the Hailo-8 on the dev
box: DFC 3.34.0, RTX 2060 (6 GiB) named by `hailo_compile.sh`, nothing else on the GPU, under
`/usr/bin/time -v` (`arati_data/hailo_logs/octagon_2026-11-22e.*`). Competition speed rule:
every step timed.

| step | time | note |
|---|---|---|
| calibration set, first draw | 178 s | 1024 distinct keyframes from 37 clips (2 duplicate clips read once); was over 23 min with seeking reads |
| calibration set, cached | 3.5 s | the same 1024 frames from `~/hailo_work/calib/`, keyed on clips, size and seed |
| optimise (fine-tune), GPU | 1467 s | the largest single step |
| parse, INT8 check, allocate and compile | about 1760 s | by difference from the wall clock; the allocator is most of it |
| **total** | **53 min 50 s** | peak RSS 4.4 GB |

**INT8 against float, 100 held-out frames of a clip the calibration excluded (86 with a match):**
median shift **+0.077** of confidence, p90 +0.099. The bar is `MAX_INT8_SHIFT = 0.10` on the median
(`hailo_compile.py`), so this **passes with little room**; a model whose shift climbs past it is
refused. The HEF runs as **3 contexts** on the chip (`hailortcli parse-hef`), so its rate on
Kutum is measured before it is quoted, not assumed from the single-context models. Not covered:
`compiler_optimization_level=max`, which the DFC suggests and which lengthens the compile; it
is a candidate only with its own timing and a rate gain measured on Kutum.

**The max level, tried (2026-11-22, `arati_data/hailo_logs/octagon_max_2026-11-22.log`).** The
same `octagon_optimized.har` (weights untouched) allocated again with
`performance_param(compiler_optimization_level=max)`. One context failed ("recoverable single
context error"); two contexts were partitioned and then failed to map, by timeout, at 100, 90,
80 and 70 % utilisation; it settled on **3 contexts again**, in **6 h 35 min** of wall clock against
about 29 min for the allocation at the default level. So the max level does not drop a context
for this network on a Hailo-8. Its partition may still differ; the HEF
(`hailo_work/octagon_max.hef`) is adopted only if `hailortcli run` on Kutum, chip otherwise
idle, beats the default HEF's rate. Not yet measured.

## 111. COLOUR IN THE DETECTOR BEATS A HUE READER AFTER IT: AP50 0.237 AGAINST 0.179 (2026-11-23)

The bar was written before either model trained (`arati_data/holdout/colour_ab/BAR.md`,
2026-11-22). Two arms, same data and settings (YOLOv8n from COCO, 20 epochs, imgsz 640, batch 16,
seed 0), scored on one held-out team's 183 test images that neither saw:
A, one detector whose classes carry the colour (gate, flare red/yellow/blue/orange, drum
red/blue, ball); B, a gate/flare/drum detector whose flare and drum boxes are coloured by a hue
reader learned from A's training boxes (7325 samples). One AP50 routine scores both against the
same fine labels (`tools/studies/colour_ab.py`); its self-test passed first.

| class | ground truth | A, colour in the detector | B, hue reader after |
|---|---|---|---|
| gate | 73 | 0.479 | 0.494 |
| flare_red | 42 | 0.159 | 0.218 |
| flare_yellow | 64 | 0.304 | 0.197 |
| flare_blue | 18 | 0.162 | 0.036 |
| flare_orange | 38 | 0.002 | 0.000 |
| drum_red | 197 | 0.248 | 0.111 |
| drum_blue | 74 | 0.301 | 0.194 |
| **mean of the 7 shared** | | **0.237** | **0.179** |

Bar: a win needs a margin of 0.02. **A wins by 0.058.** The secondary condition holds: on 160 empty-water
frames of our own, A raises 1.14 boxes per frame at confidence 0.25 against the coarse detector's
1.81, inside the 1.5x allowance. Ball (A only): 0.040 on 33.

What it does not show: the absolute numbers are low because the held-out team's pool, camera
and props differ from every training team's, which is the condition the bar was written for
(transfer, not fit). Orange flares are not found by either arm. Decision: a model for props told
apart by colour carries the colour in its class names, and no hue reader is built.

## 112. THE ANCHOR OFF THE LOCK TICK: NO MEASURABLE LOCK-AGE GAIN (142 -> 87 ms RETRACTED, 2026-11-24)

**Method.** Kutum, `preview_up` bench (two curated clips in replay, the real board on USB),
`tools/bench/lock_score.py 90` per arm, one run each, the footage segment not aligned between
arms. py-spy 0.4.1 (`--nonblocking --threads`, 200 Hz, 30 s) first attributed the time: each
lock thread spent 42-50 % of wall in `bank_lookup.locate` inside `_ladder_tick`, at 3.7-4.5
locates a second, so one locate is ~100-125 ms. The shared Python lock was held 39 % of wall.

| arm | forward p50 / p95 ms | downward p50 / p95 ms | detections Hz (fwd / dwn) | unbridged s |
|---|---|---|---|---|
| anchor in the tick, 4.5 Hz (release 3f9fca1e) | 141.7 / 317.2 | 144.8 / 317.9 | 11.9 / 10.7 | 0 / 0 |
| anchor in the tick, 0.5 Hz (deck override) | 97.4 / 263.7 | 88.4 / 215.6 | 12.7 / 13.3 | 0 / 0 |
| worker thread, idle while a detection holds (2d125045) | 86.9 / 210.5 | 85.8 / 185.7 | 14.0 / 13.5 | 0 / 0 |

**Bar, written before the change (bead a2c):** p50 down at least 50 ms and p95 at least 100 ms
on both cameras, no unbridged loss. Met. A third clause, the anchor's average rate within 20 %
of baseline, fails by design: the owner's rule moved the locate to once a second while a fresh
accepted detection holds (`ANCHOR_KEEPWARM_S`, a choice, not a measurement), so the average
fell from 3.7-3.9 to 0.9 Hz; its shortest interval stayed 0.234 s, the full `anchor_hz`, inside
detection gaps. The remaining ~86 ms is upstream of the lock (detect ~35-40 ms, track, hops).
Not yet shown: target-hold on a starved detector with labelled truth (bead 102.12).

**Retracted 2026-11-24.** The table above is one 90 s run per arm on footage that was not
aligned between arms, and the baseline run happened to be slow. Re-measured as three A-B pairs,
each run restarting both clips at frame 0 (release 4dc5099e, anchor in the tick at 4.5 Hz,
against the worker on main):

| run | forward p50 ms, tick / worker | downward p50 ms, tick / worker | forward p95 ms, tick / worker |
|---|---|---|---|
| 1 | 96.0 / 92.6 | 88.0 / 88.1 | 220.9 / 193.5 |
| 2 | 100.7 / 107.9 | 104.3 / 96.5 | 220.9 / 223.9 |
| 3 | 114.6 / 124.4 | 105.9 / 117.2 | 234.3 / 276.7 |

Bar, written before the re-runs: every worker run below every tick run on both cameras. It
fails; the paired median difference is +7.2 ms forward and +0.1 ms downward. The worker has no
measurable effect on lock age. Both arms grow slower run to run, for a reason not yet found.
The worker stays, for what its tests show (the tick never waits on a locate), not for speed.

## 113. FOUR MORE TEAMS' DATA AND 40 MORE EPOCHS DO NOT TRANSFER: mAP50 0.879 AGAINST 0.882 (2026-11-24)

The bar was written before training (`arati_data/holdout/sauvc-finals-wide/BAR.md`,
2026-11-23, beads 5ew and qqd). Same held-out team and split as section 112's predecessor
(`pool_holdout.py --holdout sauvc-finals__v7`, 237 test images, 327 held-out copies dropped by
hash), with 14 training sources instead of 10. Run: yolov8n, started from the incumbent's
`best.pt`, 40 more epochs, imgsz 640, batch 16, seed 0. More data and more epochs are confounded
on purpose: the incumbent is the reference, not a controlled arm.

Both models were scored in one session with `yolo detect val split=test imgsz=640`. The
incumbent re-scores to its recorded 0.882 exactly, so the scorer is the one the bar was written
against.

| model | mAP50 | gate | flare | drum | mAP50-95 |
|---|---|---|---|---|---|
| incumbent (10 sources, 20 epochs) | 0.882 | 0.992 | 0.680 | 0.975 | 0.563 |
| wide (14 sources, +40 epochs) | 0.879 | 0.988 | 0.674 | 0.974 | 0.569 |

Bar: replace at 0.902, or at flare 0.75 with gate and drum within 0.02; **fail below 0.882.
It fails (0.879).** Flare recall stays at 0.51. Decision: the incumbent stays the teacher and
the shipping candidate, and the next lever for the flare is the labelling convention across
sources (bead wk5), not volume.


## 114. DROPPING SIDEWAYS FLARES FROM TRAINING MAKES THE MODEL WORSE: flare AP50 0.635 AGAINST 0.680 (2026-11-25)

**Why it was run.** 2,859 of the 50,371 SAUVC training images carry a flare box wider than
tall: rotated frames from two teams' published augmentations, and the vehicle never rolls
90 degrees (bead wk5).

**Method.** As in section 102: the same held-out team's test split (237 images), yolov8n,
COCO start, 20 epochs, 640, batch 16, seed 0. One change: every training image with a
sideways flare box dropped. Training 3 h 39 min on an RTX 2060.

**Bar, written before training** (`arati_data/holdout/sauvc-finals/BAR.md`): pass at
held-out flare AP50 0.75 or more with gate and drum within 0.02 of the baseline; fail under
0.68, or gate or drum down more than 0.02.

| held-out | gate AP50 | flare AP50 | drum AP50 | mAP50 | mAP50-95 |
|---|---|---|---|---|---|
| baseline | 0.992 | 0.680 | 0.975 | 0.882 | 0.563 |
| upright only | 0.989 | 0.635 | 0.973 | 0.866 | 0.579 |

At the same fixed cutoffs, same pictures, IoU 0.5 (`side_by_side.py` beside the bar):

| model, cutoff | gates found of 123 | flares found of 204 | false flares | empty frames with a box, of 45 |
|---|---|---|---|---|
| baseline, 0.25 | 85 | 162 | 57 | 5 |
| upright, 0.25 | 78 | 149 | 89 | 2 |
| baseline, 0.45 | 79 | 143 | 43 | 0 |
| upright, 0.45 | 71 | 128 | 39 | 1 |

**Result.** FAIL. The baseline yolov8n stays the best SAUVC detector; the upright weights
are not shipped or compiled. Removing those frames also removed their gates and their
other flares, so this does not show the rotated frames were harmless, only that dropping
whole images costs more than it gains. One seed. Neither model is on the vehicle: the
vehicle's models are the development harnesses in `src/arati_vision/models/`.

## 115. THE FINAL CAD, READ FROM THE STEP: SEVEN THRUSTERS, RANK 6, AND A HULL SHADED BY ITS OWN NORMALS (2026-12-03)

**Why it was run.** The site, the allocator, Batighor and the control bench all described
the CAD of 2026-09-23: five thrusters, roll unactuated. The final CAD (`Arati.step`,
exported from Onshape 2026-11-30, sha256 `8ca3353b...275b0`) has seven.

**Method.** `tools/site/step_to_glb.py` reads the STEP with OpenCascade, composes every
placement in the assembly tree and writes each motor and propeller's placement; a thruster's
position is its propeller hub, never a bounding box. The origin is the hull axis at
mid-length, STEP (-19.693, 21.668, 3.822) mm. PR #534 read the same file by another route;
`test_geometric_allocation.py` requires the two to agree to 0.01 mm after the 1 mm datum
difference, and they agree to 0.5 um.

| quantity | earlier CAD (to 2026-12-03) | final CAD |
|---|---|---|
| thrusters | 5 | 7: lateral pair, vertical pair, axial, roll pair |
| allocation rank | 5 of 6, roll unactuated | 6 of 6, nullity 1 (four verticals span three rows) |
| lateral pair | 350.0 mm apart | 353.1 mm (z +177.358 / -175.699), 1.061 mm below the axis |
| vertical pair | 519.0 mm | 519.0 mm (z +258.5 / -260.5) |
| roll pair | none | 231.5 mm apart (x -115.941 / +115.571), 0.37 mm asymmetric |
| axial | in the nose | on the hull axis at z +323.55 mm: no moment |
| envelope, long x wide x tall | 702.0 x 176.1 x 172.1 mm | 702.0 x 176.1 x 171.1 mm; 319.5 mm wide across the roll pods |
| fineness | 3.99 | 4.04 (k1 0.0803, k2 0.8616, kp 0.6128, ratio 1.723) |
| free-flooding tunnels | | 3.027 L (extents 148.3 and 124.8 mm) |
| bodies | 40 | 72 |

Frontal area, rasterised from the tessellated solids along the long axis: **297.8
cm2** for the vehicle, **219.8 cm2** without the roll pods. The rasteriser was first run on
a disc and a square of known area and came within 0.3 %. The four bores' aperture is 221.7
cm2, 1.01 times the body's frontal area. The pressure can (STEP Part 21) is a square tube,
113 x 113 mm inside with a 3 mm wall, 248 mm long: about **3.17 L** inside the tube. The end
caps leave a 1 to 5 mm flange region, so the sealed volume is not settled by the STEP.

**Retracted.** The earlier page's frontal area 160.9 cm2, wetted area 1.107 m2 and can
volume 3.310 L. None has a recorded method, and none can be re-derived from the old CAD's
mesh; they are dropped, not replaced with a guess. The 346.6 / 520.4 mm pair separations
read off a decimated mesh were retracted earlier (the old CAD's true 350.0 / 519.0).

**The site's model.** The viewer flat-shaded every triangle, so a curved fairing read as
facets however fine the mesh. On a 2800 px close-up, faceted at 0.25 rad and with B-rep
normals at three angular deflections, each against the finest (0.1 rad, 2,763,491
triangles, 48.9 MB):

| mesh | pixels off by more than 16 grey levels | more than 48 | container |
|---|---|---|---|
| flat-shaded, 0.25 rad, 0.9 mm weld (as shipped before) | 58,475 | 4,569 | 1.4 MB |
| normals, 0.25 rad | 3,527 | 782 | 12.6 MB |
| normals, 0.15 rad, 0.1 mm (shipped) | 2,394 | 367 | 23.2 MB |

Of 4,900,000 pixels. The normals are the change the eye sees; the triangle count only
rounds silhouettes. Shipped: 0.15 rad, 0.1 mm chordal, a 0.05 mm weld that never joins
vertices whose normals differ, so machined edges stay sharp: 1,175,520 triangles and 745,345
vertices. The elevations are no longer traced from a raster:
`tools/site/hull_elevations.py` runs OpenCascade's exact hidden-line removal over the solids.

**What the full mesh costs, and the layout that cut it.** Git stores every blob zlib
compressed and GitHub Pages serves this file gzipped (checked: `Content-Encoding: gzip` on
the live `hull.arti`), so the cost a clone or a visitor pays is the compressed size, not
the 23.2 MB on disk. Git LFS was rejected: Pages serves an LFS pointer, not the object, so
the page would load no hull. Same mesh, same quantisation, gzip -9:

| container | on disk | gzipped |
|---|---|---|
| version 4: vertices in weld order, interleaved, indices as stored | 23.2 MB | 7.7 MB |
| version 4 with vertices renumbered by first use, nothing else | 23.2 MB | 8.1 MB |
| version 5: first-use order, indices as `next - index`, byte planes per component | 23.2 MB | 4.7 MB |

Renumbering alone made it worse; the relative indices and the planes are what gzip can use.
Version 5 is lossless: decoded by the site viewer's own parser (in node) and by Batighor's
reader, every one of the 1,175,520 triangles matches a version 4 triangle exactly in
position, colour, normal and part id, winding kept.

**Still unknown.** Mass, centre of mass and inertia: Onshape assigns no material to any
part. Which end is the bow. Net buoyancy, which a float test measures better than CAD.

## 116. THE DECXIN PAIR ON KUTUM: 60.06 fps AT 1280x720, AND 1280x720 IS A CROP (2026-12-03)

**Why it was run.** The forward cameras are now two DECXIN AR0234 global-shutter modules
(`perception/four-cameras.md`). Every number about them was a vendor claim; the profiles
need delivered rates, the udev rules need to know which unit is left, and the bearing
fallback needs the field of view of the mode that runs.

**Setup.** Kutum, both cameras plugged straight into the Pi, one per USB controller
(`xhci-hcd.0` and `xhci-hcd.1`, the board's CH340 beside the second). Room light, auto
exposure, free-running trigger mode. Rates from raw `v4l2-ctl --stream-mmap` (no OpenCV),
never from what the driver reports back.

**Identity.** Both units report `ID_MODEL=DECXIN_CAMERA`, USB `1bcf:2cd1` and
`ID_SERIAL_SHORT=01.00.00`: identical. Only the port tells them apart.

**Which one is left.** One frame from each, side by side on the bench, 1019 ORB matches
surviving a fundamental-matrix RANSAC at 1 px: x in the `xhci-hcd.1` camera minus x in the
`xhci-hcd.0` camera is positive for every one (median 41.8 px, 5th to 95th percentile 34.0
to 47.0, at 1280x720). Left minus right is positive in a stereo pair, so `xhci-hcd.1` is
LEFT. The 54.7 px vertical offset is the loose bench mount. Re-measure in the hull.

**Rates (MJPG).**

| mode, requested | one camera alone | both together, one per bus |
|---|---|---|
| 1920x1200 at 90 | 89.95 | 90.08 / 90.09 |
| 1280x720 at 120 | 115.99 / 116.03 | 119.99 / 119.99 |
| 640x480 at 120 | 115.99 / 116.03 | not run |
| 1280x720 at 60 | 60.06 / 60.06 | not run |

**Which part of the sensor each mode sees.** Each mode's frame matched (SIFT, ratio 0.7,
similarity RANSAC at 2 px) against the 1920x1200 frame of the same camera:

| mode | scale to full | sensor columns | sensor rows | HFOV air / water |
|---|---|---|---|---|
| 1920x1080 | 1.000 | 0 to 1920 | 60 to 1140 | 70.2 / 51.1 |
| 1600x1200, 1280x960, 1024x768 | 1.000, 1.250, 1.563 | 160 to 1760 | 0 to 1200 | 60.7 / 44.5 |
| 1280x1024 | 1.000 | 320 to 1600 | 88 to 1112 | 50.2 / 37.1 |
| 1280x720 | 1.000 | 324 to 1604 | 244 to 964 | 50.2 / 37.1 |
| 960x720, 800x600, 640x480, 320x240 | 1.000 to 3.000 | 484 to 1444 | 244 to 964 | 38.7 / 28.8 |

So **1280x720 is a centre crop, not a downscale**, and 640x480 is a crop of 960x720 scaled
down. Only the 1920-wide modes see the lens's whole width. The vendor documents say none
of this. The scales and crops are measured; the angles use the vendor's 4.1 mm focal and
3.0 um pixels and are computed, the water column by Snell at n 1.333 through a flat port,
not measured in water.

**Decode cost** on Kutum, `cv2.imdecode`, one thread, median of 60 on one real frame:
1920x1200 20.91 ms (12.72 at half scale), 1920x1080 18.78 (11.41), 1280x720 8.49 (5.27).
The JPEGs were 563, 507 and 246 kB: the earlier 6.84 ms at 1280x720 was another camera's
JPEG.

**Decision.** `pi_forward` (left) and `pi_forward_right` run MJPG 1280x720 at 60, with
`backlight_compensation` 0 (on this bridge that control is the trigger mode, stored across
power cycles) set at every open. 1280x720 at 60 and 1920x1080 at 30 cost the same CPU;
the crop keeps the detector's 640-wide input at 2x rather than 3x fewer pixels per degree
than the camera, which favours far targets, and the wide mode is a profile edit. The bearing
fallback for an uncalibrated forward camera is the crop's 37.1 deg in water
(`dsl_position.HFOV_WATER_DEG_BY_CAMERA`). Neither unit is calibrated: the shipped
forward file is the Fantech's and records its USB id, so the node refuses it for a DECXIN.

**Not settled.** Calibration of both units (Calibrate tab, deck). The hub, the downward
GXVISION and the colour camera: not plugged in. A 30-minute soak and a hub drop
(`four-cameras.md` section 5). What the JPEG quality does at 90 and 120 fps, where 563 kB a
frame would exceed what USB 2 can carry.

---

## 117. THE BAR30, REFITTED: HEALTHY, 3 CM STEPS, AND THE 15 MBAR BAR HAS 1.28x MARGIN (2026-12-03)

**2026-12-03, on Kutum with the bench SROT board** (Compasless main 12076fb, rev 15), the
Bar30 refitted by the owner. Disarmed, still, in air. Read-only: a pymavlink logger of
`SCALED_PRESSURE2` and `VFR_HUD`, 600 s.

| quantity | value |
|---|---|
| `SCALED_PRESSURE2` | 3000 samples, **5.00 Hz**, board stamps 200 ms apart, no gaps |
| `press_abs` | mean 1002.78 mbar, **sd 1.65**, 999.26 .. 1011.04; one sample beyond 4 sd |
| distinct values | **40**, in five clusters **2.94 mbar** apart (999.3, 1002.25, 1005.2, 1008.1, 1011.0) |
| 1-minute means | 1002.48 .. 1002.97 mbar over 9 minutes |
| `VFR_HUD.alt` | 10.0 Hz, mean +0.034 m, **sd 0.0174 m**, -0.050 .. +0.100; 1-minute means within 5 mm |
| host check window, 6 s (30 samples), 591 windows | peak-to-peak median 5.87, p95 8.76, p99 8.79, **max 11.68 mbar** |
| `bringup_check` the same hour | barometer PASS 1001.9 mbar, spread 5.84; Bar30 health PASS; 0 FAIL |

**The steps are the sensor's OSR, not noise.** Within a cluster the values step by
0.025 mbar, which is the temperature terms drifting, so the raw pressure count is constant
inside a cluster: the firmware reads at OSR 256 (the library default) and each step is
about 3.0 cm of fresh water. Float32 rounding in `MS5837::read` is under 0.01 mbar at these
magnitudes, so it is not that. The fix is a non-blocking conversion at a higher OSR; the
measurement and a bar are on Compasless/srot-control-board #60.

**What it settles here.**
- `depth_sigma` 0.02 m (localization) holds: the depth the filter takes has sd 0.0174 m.
- `BARO_JITTER_MBAR` stays **15.0**, now with its margin stated. A healthy sensor's 6 s
  spread reached 11.68 mbar, so the bar is 1.28 times the worst healthy window. The fault it
  exists for spanned 317 .. 874 mbar (2026-08-02), 37 times the bar. The old comment, "a still
  bench baro is stable to well under 1 mbar", was never measured and is false for this
  sensor at OSR 256. When the firmware's OSR rises, re-run this record: the healthy spread
  should fall by about ten times, and the bar can tighten with it.
- The disarmed `DEPTH_HOLD` <-> `AUTO` transition, ten cycles by `DO_SET_MODE`: every one
  acknowledged and taken, no reboot (uptime 585 to 658 s). The August crash happened ARMED;
  this does not clear it.

## 118. THE MONO FLOW CAMERA: ONE-CHANNEL DECODE TAKES 54 TO 63 % OF THE COLOUR PATH, SAME PIXELS; A FLOW-ONLY DOWNWARD PROCESS, RATE NOT YET MEASURED (2026-12-08)

The vehicle's downward camera is a monochrome module whose only job is optical flow. Three
things in the capture chain assumed colour. The V4L2 reader refused every granted format but
MJPG and YUYV, so a module offering 8-bit `GREY` would not have opened. Every frame was
decoded to BGR and converted back to grey by flow. And the downward camera could not run
without a detector in its process, where flow shares the interpreter and gets about 110 of the
camera's 204 frames a second (section 89).

**What changed.** The reader decodes `GREY` at the driver's row stride. A `mono` camera
decodes to one channel at the source (grey JPEG decode, the luma plane of YUYV, `GREY` as it
is) and publishes `mono8`. `dwn_detect:=false` gives the downward camera to flow alone: no
detector, lock ladder, tracker or pose solver, and no Hailo graph in that process. Default
`false` from 2026-12-08, the owner's decision: the vehicle's mono camera is the flow sensor
and nothing else. `dwn_detect:=true` is the bench arrangement, one colour camera doing both
jobs. The rate below is still owed.

**Bar, written before the run** (`tools/bench/mono_decode_cost.py`): the one-channel decode
takes under 70 % of colour decode plus conversion, and no pixel differs by more than 2 grey
levels. Its `--self-test` shows the pixel comparison fails on a picture shifted 3 px.

**Measured**, dev box, 300 frames from each of two pool clips, resized to 640x360 and
encoded as grey JPEG at quality 85, best of five passes:

| clip | colour decode + convert | one channel | ratio | worst difference |
|---|---|---|---|---|
| water polo pool | 0.567 ms | 0.306 ms | 0.54 | 0 levels |
| gate run | 0.860 ms | 0.538 ms | 0.63 | 0 levels |

The bar holds. These are dev-box milliseconds: the ratio carries to Kutum, the absolute cost
does not, and the frames are re-encoded footage, not this camera's own JPEGs.

**Not measured, and it is the number that matters.** Flow's frame rate with
`dwn_detect:=false` on Kutum. **Bar, written now:** flow takes at least 190 of the camera's
204 frames a second (section 89 measured 193 as its own process and 110 composed beside the
detector), with the forward detector no slower than beside a detecting downward camera.
**Falsified by** fewer than 150, or a slower forward detector; then a flow-only process buys
nothing over the composed one and this section says so. Also open until the module is on Kutum: which formats and rates the
GXVISION offers, its udev line, and its calibration.

## 119. THE VELOCITY UPLINK COSTS 680 BYTES A SECOND, IN THE DIRECTION THAT WAS NEVER FULL (2026-12-08)

**Why this was looked at.** `velocity_uplink` was off with two reasons written beside it: the
stock board drops message 103, and "the link is 51.8 % full at idle". The second reason is
about the other direction. The 51.8 % is board to host (5969 of 11520 bytes a second of
telemetry, the table above that names it); the uplink travels host to board, on the other
wire of the pair, and competes with the heartbeat and commands only.

**Measured**, by packing the frame with the same pymavlink dialect the driver uses
(`MAVLink_vision_speed_estimate_message(...).pack()`, covariance filled, MAVLink 2):

| quantity | value |
|---|---|
| one `VISION_SPEED_ESTIMATE` frame | 68 bytes |
| rate (`PUBLISH_PERIOD_S` 0.1 s) | 10 Hz |
| cost | 680 bytes a second, 5.9 % of 11520 |
| board dispatch budget | 4 messages a 10 ms pass (`task_mavlink.cpp`), 400 a second |

**Shipped.** `velocity_uplink` defaults to true. A stock board still drops the message, so
`/arati/velocity_uplink/status` no longer says a bare `sending`: it says whether the board
announces ingest (`DIST_CAP`, once a second, only from a distance-control build) or does not.

**Not measured.** Anything on the board: the frame is computed, not captured off the wire,
and no board has received it since the default changed. What the board does with the
velocity is firmware #110's distance move, which stock firmware denies.

## 120. FREE HEAP ON HENGLA c7e4c0d IS 78 824 BYTES, FLAT (2026-12-14)

`ros2 run arati_manager connect` on Kutum, board disarmed, firmware `c7e4c0d`
(esp32-icm-arati). Six samples over three minutes: `HEAP` 78 824 every time,
`HEAP_MIN` 78 704. A reading about 50 minutes earlier was 78 952. So it is not a
leak over that span; the September baseline of 156 180 belongs to older
firmware, and against it every run warned.

`HEAP_BASELINE_BYTES = 78824`; the warning stays at three quarters of it (59 118).
Half the heap this board had in September is in use now. The floor that fails the
gate is still 32 768, so the margin is 46 kB. Not measured: a fresh boot, or a
long run with logging.

## 121. ESC STARTUP POWER 102/38: EVERY START UNDER 0.42 S, AGAINST STALLS AND 10 S BEFORE (2026-12-14)

Bench, propellers off, in air, firmware `c7e4c0d`, Bluejay 0.21.0 `J_H_30` 48 kHz on
all seven ESCs. Each trial is a `DO_MOTOR_TEST` from rest (the motor reads 0 rpm for 1 s
first), timed on the board's RPM at 30 Hz. The scorer was written before the run:
a trial fails if the motor does not reach 1000 rpm within 2 s; the bar is 20 of 20 starts
and 90 % of them within 0.5 s.

Bluejay's startup power, raw min/max, from the default 21/5 to 102/38 (on the ESC's
own chip, not in any repository). M2, 40 trials each side (+10 %, -10 %, +5 %, reversal):

| | 21/5 (default) | 102/38 |
|---|---|---|
| failed starts | 5 of 40 | 0 of 40 |
| median start | 0.59 s | 0.12 s |
| p90 start | 1.13 s or longer | 0.30 s |
| speed at 10 % | 5028 rpm | 5034 rpm |

Then all seven at 102/38, 20 trials each: 0 failures on every motor, p90 0.24 to 0.37 s.
M5 (the axial unit) had stayed below 1000 rpm for 3 to 10 s before; it now starts in
0.32 s median. On the earlier tilt test at 21/5, four motors spent 30 to 38 % of the
armed time stalled near 185 rpm.

The setting weakens Bluejay's give-up-when-stalled protection, so a jammed propeller
draws more current before the ESC stops. Not measured: in water, or with propellers.
The values live only on the ESCs: a replaced ESC, or a restore of a backup taken before
this change, brings the default back. Kutum keeps the backup with them,
`~/arati/esc-backup/2026-12-14-startpower-102-38`. Repeat this trial after any ESC change.


## 122. FIRST WATER: HANDS OFF IT HOLDS LEVEL WITHIN 2.3 DEGREES RMS (2026-12-14)

Water polo pool, Bangladesh. Firmware `6135a88`, `FRAME_CLASS` 4, seven thrusters. Driven **by
hand from Bondor**, in STABILIZE unless it says otherwise, held on ropes at 0.2 to 0.6 m. Kutum
relayed and recorded; Arati's manager was stopped, so **no Arati verb, mission, autonomy or vision
ran**. Source: the board's own PID trace (`CTRL_TRACE`, 20 Hz) and MAVLink log. The radio run is in
`docs/evidence/recordings/2026-12-14-first-water.csv`. **The full logs were still on the vehicle
when this was written**; these numbers come from analysis run against them at the pool.

**Hands off.** Degrees rms, over the seconds with no stick and no large tilt:

| start | steady | roll | pitch | yaw | roll P |
|---|---|---|---|---|---|
| 21:13:39 | 26 s | 1.6 | 1.1 | 1.0 | 0.025 |
| 21:29:24 | 99 s | 1.8 | 1.7 | 0.6 | 0.025 |
| 21:32:43 | -- | 2.2 | 2.3 | 0.7 | 0.025 |
| 21:33:38 | 33 s | 1.2 | 2.1 | 0.6 | 0.05 |
| 21:36:15 | 34 s | 1.6 | 2.2 | 0.9 | 0.05 |
| 21:37:10 | 86 s | 2.2 | 1.3 | 0.9 | 0.05 |
| 21:53:45 | 51 s | 1.6 | 1.2 | 0.5 | 0.05 |

Ropes steady a hull too, so this says the loop does not shake or drift. It does not say how
well it would hold free.

**Pushed over by hand.** Yaw came back from 18, 89, 111 and 109 degrees to within 3 in 0.3 to
1.3 s after leaving the peak, overshooting 1 to 14 degrees, and then sat 4 to 9 degrees off for
several seconds while the integral unwound.

**Roll strength is not measured. Retracted: "too weak, it hangs at 15 to 25 degrees."** At
`ATC_RAT_RLL_P` 0.05 the hull did sit at 15, 23 and 25 degrees with the roll pair at 30, 47 and 62 %.
But at 22:03:10 it sat still at 23 for 1.5 s (rates within 2 degrees/s) while the effort rose from 45 to
50 %, then came back from 22 to 5 degrees in 0.6 s while the effort was *falling* to 39 %. Something
outside let go. The owner confirmed it: the hull was held with a rope from about 22:03 to 22:06.

Checked by running the recorded roll through the firmware's own `stabilize()` in the control bench, then
fitting one-axis hull models to that release. 152 of 648 models match it within 3 degrees rms. Left
alone from 23 degrees, every one of them would have been at 7 to 11 degrees after 1.5 s; the hull was at
22. The replayed effort matched the recorded one to 0.048 rms, **outside the 0.03 set beforehand**, and reads
about a fifth high on the long holds, so the models are a guide and not a measurement.

| gains, 30 degrees, free | settles within 5 degrees | overshoot | still swinging after 4 s |
|---|---|---|---|
| P 0.05, D 0.0008 (flown) | up to 1.72 s, 150 of 152 under 1.5 s | up to 9 | up to 1.3 degrees |
| P 0.09, D 0.002 (on the board) | all under 0.88 s | up to 5 | up to 0.5 degrees |

So the raised roll gains are expected to settle, not shake. Pitch was held at zero, so this says
nothing about the raised pitch gains. Neither has run. The script is
`roll-release-replay.py` in the test's archive.

**What each stick did.** At roll P 0.025 a 30 % sideways stick rolled it 10 to 14 degrees; at 0.05
a 43 % stick rolled it 6 to 8, and up to 14 late in the run when it had begun to lean, cause
unknown. A full-up stick took it from 0.58 to 0.26 m in 5 s.

**The four lift motors agree.** In that climb M1 and M4 ran positive, M6 and M7 negative. Those are
the signs with which each pair's correction turned the hull the right way in roll and pitch, so a pair
pushing down is unlikely. It is inferred from the closed loop, not seen one motor at a time.

**It did not surface, held by a rope, so this does not say whether it can.** 22:03:19 to 22:05:37: the low-battery failsafe ran all four near 100 %. The hull
rose from 0.47 to 0.29 m in the first two seconds, then moved between 0.15 and 0.56 m until it was
disarmed, while the pack fell from 12.0 to 10.0 V (9.78 V minimum). It started in the middle of a
hand-tilt test and the owner says the hull was held with a rope for all of it. The motors
were slow: commanded near 100 % they turned a median 2 550 rpm (25 readings), where the roll pair had made
2 916 at 50 % seconds earlier. At 0.76 of that thrust (thrust goes with speed squared), full command on
this pack was worth less than half command on a better one.
Still to show, on a charged pack with nothing holding it: that it rises by itself.

**Battery.** A hard yaw (M2 and M3 at 99 %) pulled the pack from 14.2 to 12.2 V, which is why the
13.2 V limit kept ending runs. Yaw was capped (`ATC_RAT_YAW_PDMX` 1.0 to 0.30).

**Radio.** Every message through at the surface, -93 to -106 dBm. From 0.2 to 0.3 m down it dropped for
up to 4 s at a time. Gaps under 5 s restart the link-loss timer, so a half-dead link can keep the
failsafe from firing.

**Hull.** Inside 56.4 kPa at 20:06, 69.9 at 21:40, 70.0 at 21:57: a leak that slowed. The leak sensor
stayed dry all evening.

**Left on the board, never run, and the reason for them is gone.** `ATC_RAT_RLL_P` and
`ATC_RAT_PIT_P` 0.09, `ATC_RAT_RLL_D` and `ATC_RAT_PIT_D` 0.002, `ATC_RAT_YAW_IMAX` 0.05 (from 0.222).
Roll and pitch were raised because the hull sat at 15 to 25 degrees, and a rope was holding it. What ran
in water, level within about 2 degrees hands off and on ropes, was roll P 0.025, then
0.05, with D 0.0008, and pitch P 0.030 with D 0.001. The simulation of the new gains covers roll only: pitch was held at zero, so
nothing supports tripling it. **Choose before the next dive;** starting from the set that ran is the
safer one (bead 1rv). **Bar:** a 30 degree roll released comes back within 5 degrees in under 1.5 s
with no shaking, and a 90 degree turn is within 3 degrees after 2 s.

## 123. TILE HEIGHT FROM A TILTED CAMERA: worst error 13.4 % to 0.5 % on rendered floors (2026-12-15)

`flow/tile_grating.py`, bead 4bq, BUGS B-167. The grating read one grout direction. A tilted camera
sees square tiles as oblong, so the height came out high, and on oblong tiles it took either side.
Both directions together give the stretch, and with it the height a level camera would read.

**Bar, written 2026-11-21, before the fix:** rendered tiles at 0 to 20 degrees of tilt, height within 3 %
of truth or refused; square tiles seen level unchanged.

| rendered, 40 floors a row (0.6 to 1.2 m, any tilt direction, any yaw) | before: median, worst | after: median, worst |
|---|---|---|
| square, level | 0.02 %, 0.06 % | 0.05 %, 0.37 % |
| square, 10 degrees | 1.98 %, 3.11 % | 0.03 %, 0.21 % |
| square, 15 degrees | 4.71 %, 7.39 % | 0.05 %, 0.16 % |
| square, 20 degrees | 8.70 %, 13.44 % | 0.09 %, 0.48 % |
| 5 x 5.5 cm, level | 0.04 %, 9.12 % | refused 40/40 |
| 5 x 6.65 cm, level | 24.80 %, 24.84 % | refused 40/40 |

Every square floor was answered. The read costs 6.4 ms at 720p on the dev box (6.8 before).

**Real footage does not prove it yet.** `final_run/octagon_Bottom.mkv`, two frames a second: 435 of 1 056
answered before, and 70 of 354 neighbouring answers differed by over 10 %; 17 answered after. A table
and baskets cover the middle of that view and the lens is a fisheye, so a refusal is the right
answer there, and it says nothing about a clean floor. The tape test of section 101 still decides.

**What it cannot see:** tiles oblong by less than 7 % pass as a tilt, and read up to about 13 % low.

## 124. ARATI'S OWN MISSIONS, UNTETHERED: AUTO HOLDS 0.2 M WITHIN A FEW CENTIMETRES (2026-12-15)

Water polo pool, Bangladesh, the second day. arati_ws `5ebcbc15` on Kutum; Hengla on branch
`pool-1215-flash` (main `fd4ce39` with srot #191, the depth filter and slew, and srot #192, the
`DEPTH_HOLD` to `AUTO` carry; both open pull requests on the day). `FRAME_CLASS` 4. Every run was
a mission file run by `ros2 run arati_planner mission`, so the manager, the mission runner, the
action server and the board's `SROT_MOVE` all ran; vision, flow and the position filter were off.
For the untethered runs the mission started on Kutum, then the cable came out during a 5 s countdown.
Source: the vehicle's MAVLink log and the board's PID trace (`CTRL_TRACE`, 20 Hz); one sample a
second of it is `docs/evidence/recordings/2026-12-15-untethered-auto.csv`. The full logs and bags are
in the session archive off the repository.

**Depth, one sample a second, armed and below 0.12 m** (the recording; the target was 0.2 m):

| run | tether | armed | mean | sd | deepest |
|---|---|---|---|---|---|
| mock video, 20:55 | on | 42 s | 0.207 m | 2.7 cm | 0.29 m |
| first untethered, 21:02 | off | 43 s | 0.207 m | 2.7 cm | 0.31 m |
| turn check, 21:11 | on | 41 s | 0.206 m | 1.5 cm | 0.24 m |
| video 1, 21:16 | off | 72 s | 0.202 m | 2.1 cm | 0.29 m |
| video 2, 21:23 | off | 60 s | 0.206 m | 2.6 cm | 0.32 m |
| video 3, 21:29 | off | 56 s | 0.211 m | 2.6 cm | 0.32 m |

The deepest point each time is the dive overshoot; after it, on the legs and turns of video 1 at
20 Hz, the mean was 0.194 to 0.220 m with an sd of 0.8 to 1.3 cm.

**Heading.** Video 1, 20 Hz: the 7, 7 and 5 s forward legs at 20 % moved the heading +0.0, -0.2 and
+0.4 degrees, yaw rate 1.4 to 1.6 degrees/s rms. Sideways drift was not measured: no flow ran.
Each 180, run as two relative 90s, came out +183.6 and +183.8 degrees in 12.2 and 12.4 s: the second
90 is measured from where the first stopped, so the overshoots add. Videos 2 and 3 turned to
absolute headings taken from leg 1 instead; each 90 ended 1.0 to 2.4 degrees from its target.

**Turn gain, refused.** `ATC_ANG_YAW_P` 6 to 3.5, against a bar written first (each 90 within 2
degrees, no swing back above 5 degrees/s): the right 90 overshot 9.2 degrees and stalled about 1 s at 57,
the left swung 8. Reverted to 6.

**Board settings the video runs flew**, tuned in water that day against the PID trace:
`DEPTH_P` 1.2, `DEPTH_I` 0.3, `DEPTH_D` 0.2, `DEPTH_FLTE` 2 Hz, `DEPTH_SLEW` 2 /s, `MOVE_DEPTH_RATE` 0.1 m/s,
`MOT_SPIN_MIN` 0.03 (0.15 had made the vertical pair bang-bang), `ATC_ANG_YAW_P` 6, `ATC_RAT_YAW_I` 0.05,
`ATC_RAT_YAW_IMAX` 0.222, `MOVE_YAW_RATE` 45; attitude `ATC_RAT_RLL_P` 0.035, `ATC_RAT_RLL_D` 0.0006,
`ATC_RAT_PIT_P` 0.045, `ATC_RAT_PIT_D` 0.0015; setpoint shaping `ATC_ACC_R_MAX` 70, `ATC_ACC_P_MAX` 70,
`ATC_ACC_Y_MAX` 90, `MOVE_ACCEL` 1.25. Read back off the board in the lab on 2026-12-16, identical.
`water_board_set.py` holds this set and `bringup_check` grades the live board against it. The jerks seen while holding were single 4 cm barometer samples feeding P, not
dropped messages: no heartbeat gap, and attitude gaps at chance level. `DEPTH_FLTE` removes them.
(Corrected in §125: the larger part was the D term on pressure noise.)

**Each of the five missions ended with the kill switch**, which cut thruster power; the buoyant hull
floated up and the mission disarmed. The turn check ended with its own surface and disarm. The surface command under power has not run free. The mission log prints
`err=+0.000` for every `set_depth`, whatever the error: a host defect, fixed in #751 (the error is now
measured from the target).

## 125. WHAT IS LEFT OF THE JERK IS THE DEPTH LOOP'S D TERM ON PRESSURE NOISE; FUSING THE ICM CUTS IT 2.6x ON THE SAME DATA (2026-12-16)

Read back from the 2026-12-15 vehicle log (5 h 45 min, 123 621 `CTRL_TRACE` samples at 20 Hz) on
the bench the next day. The review is now a tool: `tools/pool/srot_replay.py --review LOG` scores
every armed hold against the bars below, so the next water day is read the same way.

**Streams.** `ATTITUDE` and `SCALED_IMU2` at 50 Hz, pressure at 5 Hz on MAVLink, the trace at 20 Hz.
Armed, no stream had a hole. Disarmed, every stream stopped for about 1 s seven times, each 45 to
60 s after a run ended (cause open, bead arati-qvf). `ICM_MISS` 0 over 12 394 samples, `TX_DROP`
0, `LEAK` 0. The board's health counters (`BAR_TO`, `BNO_TO`, `CTL_OVR`) were sent twice in the
whole log, so they are not evidence of a clean flight; streaming them is an upstream ask.

**The jerk.** In the four untethered holds every output's 50 ms step had an sd of 0.036 to 0.050
of full in DShot duty, the vertical-thrust motors the largest. **Duty overstates it**: the mixer
inverts the thrust curve (`MOT_THST_EXPO` 0.65), so near zero thrust duty moves faster than
thrust. Through that curve the same holds step 0.021 to 0.024 of full thrust on the four
vertical-thrust motors (M1, M4, M6, M7, which share heave) and 0.008 on the sway pair; the
heave output itself steps 0.017 to 0.018 against 0.001 to 0.002 for roll and pitch and 0.005 for
yaw, so the chatter is the depth loop's. The depth reading carries
about 0.8 cm of white noise (1.1 hPa step sd), 73 % of its power above 2 Hz, the same armed or
disarmed: it is the sensor, at OSR 8192. Split by term, `DEPTH_D` 0.2 times the pressure rate makes
about 0.019 of the depth output's step sd of 0.018; P makes about 0.005. **This corrects §124 and
the lessons in `srot-integration.md`**, which put the remaining jerks on single samples feeding P:
`DEPTH_FLTE` filtered P, and the jerk stayed, because D was the larger part.

**The fix, scored before it was built.** Replaying the log through a third-order complementary
filter (Bar30 depth with the ICM's earth-down acceleration, crossover w, accelerometer bias
estimated) against a bar written first, D noise cut to a third or better with no added lag:

| w rad/s | D-term noise | rate tracking error | lag |
|---|---|---|---|
| off (pressure rate, RC 0.12 s) | 0.0111 | 0.056 m/s | - |
| 3 | 0.0042 (2.6x) | 0.034 m/s | none measured |

It misses the 3x bar narrowly and is better on both other counts, so it shipped as srot #193
(`DEPTH_EST_W` 3, default on in the ICM builds). Depth from the filter for P: noise 0.0051 against
`DEPTH_FLTE`'s 0.0044, error in motion 0.82 against 1.17 cm. The firmware's host test reproduces it
on a synthetic still hull: depth output 0.0159 to 0.0027. Not yet in water: the next pool day's
A/B is `DEPTH_EST_W` 0 against 3, scored by `--review`.

**Trim.** Held at 0.2 m the heave output averaged +0.044 to +0.066 of full upward. That reads as
heavy, but the same hull rose about 10 cm/s every time it was disarmed at 0.4 to 0.5 m: the two
disagree, and which describes the net buoyancy is open. A +0.06 command may sit near the
thrusters' deadband, or the vertical pair may push unequally up and down; a disarmed release held
still at depth settles it (the next test plan). Roll and pitch outputs about -0.012 each. Floating disarmed it sat within 1.4 degrees of level.
The roll axis has the largest angular acceleration, 1.1 to 1.6 rad/s^2 rms untethered (5.4 in the
hand-held hold before the 12-15 retune), and the fitted restoring term is negative: the hull is
top-heavy submerged. Where the foam and ballast go: `docs/imgs/readme/buoyancy.webp`
(`tools/site/fig_buoyancy.py`).

**After the kill switch** the hull sometimes sank 12 cm before rising: a swimmer's hand presses the
switch. Data after a kill is not the hull's own.

**The review's bars**, each from a line above or before it: depth sd 0.013 m (the 12-15 legs: 0.8
to 1.3 cm), roll and pitch rms 2.3 degrees (§122), thrust step sd 0.012 (the review's `thrust_step_sd`:
about half the 12-15 chatter of 0.021 to 0.024, which the estimator's 2.6x cut in D noise
predicts; a hold above it falsifies that), and no armed trace holes. On the 12-15 log the four untethered holds pass
the hole bar, two or three of the depth and tilt bars, and none of the step bar.

## 126. THE ESCS RUN HOT, THE TURNS LAG A FEEDFORWARD COULD SUPPLY, AND THE BOARD NOW SENDS ITS VIBRATION (2026-12-16)

**ESC temperature.** On the 2026-12-15 log (`flight.tlog`, `ESC_TEMP1` to `ESC_TEMP7`, per five
minutes armed) the port roll ESC (M7) climbed from 46 to 83 degrees C within ten armed minutes in
19.5 degree water; M4 reached 72, M6 65, M5 64, M1 61, the sway pair 43 to 48. The motors that
share heave run hottest, port above starboard and stern above bow: the trim the controller holds
against is aft and to port, which is where the foam goes. The ESC firmware's own thermal cut is
compiled off (`DEFAULT_PGM_ENABLE_TEMP_PROT EQU 0` in our Bluejay fork), so nothing stopped it.
Two firmware changes followed (srot #198): `FS_ESC_TEMP` (default 100, warns at 90, surfaces after
5 s past it), and the ESC telemetry rotation, which restarted at M1 every window, so M7's reading
went silent at 83. The review's `esc_temp_c` bar is the warning point, 90, and a hold where an
active ESC never reported fails it: no reading is not a cool ESC.

**Yaw feedforward.** In the same log's steady AUTO turns (gyro within 8 degrees/s of the target,
97 samples) yaw output was 0.109 per rad/s of yaw rate (linear fit, R2 0.87; the drag-squared form
fits worse, 0.85), and in all turns the rate trailed its target by 6.8 degrees/s on average (sd
18.8). On the turn fixture with that damping, at plus or minus 30 % of the fit, the turn law alone
overshoots up to 2.9 degrees; `ATC_RAT_YAW_FF` 0.08 keeps it to 1.0 and finishes a 90 in 3.1 to
3.5 s instead of 3.7 to 4.9; 0.11 is best on the nominal fit and reaches 2.5 at the low end
(srot #200). Yaw to roll and pitch coupling in the same turns: R2 0.00 and 0.04, so `XC_YAW2RLL`
and `XC_YAW2PIT` stay 0. A board keeps its stored value over a reflash: the bench board read 0
after flashing ae1ddaf and was set to 0.08 by hand. **Not yet flown.**

**Vibration.** The vehicle has no SD card holder, so the high-rate ICM log never existed. srot
#199 sends VIBRATION (241) at 2 Hz, measured as ArduPilot does (5 Hz floor, square root of a 2 Hz
low-pass of the squared deviation, clipping within 1 % of 8 g). Still on the bench: 0.006 to
0.009 m/s^2, no clipping; the ICM ran at 200.8 samples/s with none missed. The same build at a
500 Hz output rate read 490 samples/s with 2 % superseded before they were read: not adopted. The
ESC-RPM notch (built, off in the vehicle build) waits for VIBRATION under thrust in water.

**Later the same day.** The owner's call: a hot ESC must warn, not end a run. srot #201 adds
`FS_ESC_TEMP_ACT`, default 0: past the limit the board sends a CRITICAL STATUSTEXT naming the
ESC, again every 30 s, and keeps flying; 1 surfaces as #198 did. **Bondor's empty ESC
temperatures** were two things. Over USB or the tether the board sent them armed and disarmed
alike (5257 and 5247 readings in the 12-15 log), and replaying 100 s of an untethered run through
Bondor's own store shows them while they arrive. They vanish with the kill switch on, because the
ESCs are unpowered, and they **never crossed LoRa**: the telemetry frame is full (57 ms down, 60 ms
up and the 8 ms guard fill the 125 ms slot). #201 sends each ESC's temperature through the
reliable downlink at most every 5 s, inside Bondor's 7 s freshness. On the host,
`/arati/esc_temp` carries them per channel, NaN where an ESC has not reported, and `arati-up`
records it.

**The board's health in water.** With `CTRL_TRACE` 1, which every water test runs, the board
used to drop its 5 s timing window, so its 163 health counters (bus timeouts and NACKs, loop
overruns, link drops, tilt-reference rejections, Pico CRC errors) were sent twice on 12-15, once
per boot. srot #202 sends the window packed beside the trace, three DEBUG_FLOAT_ARRAY parts (id
21316) per window. Bench, trace on, Bar30 failing its PROM CRC: the trace held 20.0 Hz, every
window arrived whole, and the review decoded six from a recorded tlog. Per 5 s window, 2500
control cycles with 0 overruns, DShot 0 to 3 overruns, the sensor task about 490, Bar30 NACKs 2
to 3, tilt reference accepted about 495 times. `--review` reports these per hold; none is
barred until water says what normal is. The 32 tilt-reference pauses of 12-15 (the BNO's tilt
rejected for 1.5 s) all came during hand-held tuning at 42 to 108 degrees/s of roll or pitch, the
rate gate working as designed; the untethered runs had none. Saturation was not the jerk either:
one armed sample in 3512 had the vertical group scaled, to 0.917.

## 127. THE BNO DROPOUTS ARE NOT THE JERK, AND THE 500 HZ LOOP RUNS ON A 200 HZ GYRO (2026-12-18)

The question (the firmware lead's): do the BNO/ICM dropouts seen as "BNO tilt stale" during the
2026-12-15 holds make the sudden jerks? Read from the board's own clock in that day's logs with
`tools/studies/imu_reference_steps.py`, which also says what would falsify the answer.

**Nothing dropped while armed.** In the six manager runs `ICM_OK` read 1 and `ICM_MISS` 0 in every
sample, armed or not, and `ICM_IO` never moved. Armed, `ATTITUDE` on the board clock had a median
gap of 20 ms and a longest of 76 ms (two or three missed 50 Hz frames on the link, not the ICM). The
one hole, 17.1 s at 21:33:56, was disarmed: the estimator re-seeding after "IMU lost ... (disarmed)".

**The notices follow the motion.** The board refuses the BNO tilt reference while the gyro turns
the reference's down vector faster than 0.45 rad/s (26 deg/s), so a hull rocking at 30 to 50
deg/s reports "tilt stale" by design, and the ICM carries attitude through it. Of 389 roll and
pitch rate spikes above 35 deg/s armed (the hand-held hold at 19:55, before the retune: rate p95
36, max 110 deg/s), 5 were within 0.3 s of a stale notice. `ICM_CTL_LO` counts these reference
losses (1 to 36 in the long run): it is not a loss of control, which would disarm with
"ICM attitude unavailable" and never did.

**No step on the handover.** The change in roll and pitch the reported rates do not explain was
p99 0.14 degrees and at most 0.40 armed elsewhere; within 0.3 s of a stale or restored notice,
p99 0.26 to 0.30 and at most 0.65 (larger because the hull is moving faster there). A restore
nudges attitude by at most 1 % of its error per 20 ms, so no snap is possible, and none is seen.
After the retune, the untethered missions had armed rate p95 13 to 20 deg/s, three spikes of at most
38, none at a notice. What is left of the jerk is the depth loop's D term, §125.

**But the pause did reach the depth loop, and that was a defect.** The flight loop withdrew the
ICM's vertical acceleration whenever the tilt reference paused (`!imu.holdover`), so each pause put
the depth loop back on the differentiated pressure and switched it back on restore. In the 12-15
firmware this was the rate aid: at the same rotation rate, inside the same 20 s, depth-output
steps in a pause were 1.26 times those outside at 0 to 10 deg/s and equal above, a small effect.
On today's firmware it drops the whole fused estimator: on the real depth controller with a pause
0.6 s in every 2 s, rate error 0.215 m/s against 0.015 (estimator in use 71 % of the time). The
vertical channel leaks tilt only as g(1 - cos t), so srot #205 keeps the aid through a pause.

**`ICM_ARM_LK` was a priority inversion, not noise.** The ICM worker (priority 7) tried
`mtx_control` and `mtx_thrusters` with zero wait while outranking the control task (6) that holds
them. It missed 5.7 times a second on the bench and 179 to 353 times per water hold, each an
unknown arm state (pausing the gyro-bias seed) or a broken quiet period (armed gravity holdover
needs 500 ms unbroken, which a 3 % miss rate allows about 5 % of the time). srot #205 has the
control task publish both lock-free; on the bench board, 89 s each, +511 before and +0 after. It
also adds `ICM_LOST`, the attitude itself going unusable; `ICM_CTL_LO` still counts every pause.
`srot_replay.py --review` prints each hold's growth of both.

**The 500 Hz budget, measured on the board** (bench 2026-12-18, Bar30 and ESCs unplugged; the
same counters twice on 12-15). Control: `CTL_N` 2501 per 5 s window, `CTL_OVR` 0, input 53 us,
pre-mix 59, PID 1, output 84, about 200 us of the 2000 us tick. DShot `DSH_N` 2492, 12 skips.
Three findings:

| what | measured | why it matters |
|---|---|---|
| the ICM's output rate | 200 Hz (`SROT_ICM_ODR_CODE` 0x07; `ICM_TXN` 1004 per 5 s) | the 500 Hz loop sees each gyro sample about 2.5 times. 500 Hz was benched on srot #199: 490/s, 2 % superseded, longest gap 4.4 ms, no control loss |
| the sensor task (BNO, Bar30) | set to 500 Hz, runs 175 to 230 Hz, overrunning 43 to 58 % of its ticks (`SNS_OVR` 492 to 508) | on the ICM builds the BNO only supplies a 50 Hz tilt reference (`REF_GAPUS` 20 ms); its transactions take up to 3.3 ms on the I2C bus the ICM shares |
| the BNO reference | `REF_OK` 498 of 500, `REF_RATE`/`REF_GRAV`/`REF_ERR` 0 still | accepted whenever the hull is still; refused only by motion, as above |

A change to either rate is the owner's call and a water A/B (`control-tuning`): not made here.

**What changed on the board (srot #205, #206, #207; bench, 2026-12-18).** Both defects above are
fixed in #205. #206 runs the ICM at 500 Hz with its UI filter held near the 92 Hz it flew with,
reads the BNO in 32-byte pieces, puts the thruster output above the sensor task, and reads the
ICM through its FIFO. On the same disarmed bench board, 90 s each:

| | ICM samples/s | lost/s | longest gap | DShot frames late per 5 s | control overruns |
|---|---|---|---|---|---|
| main before (200 Hz) | 200.8 | 0 | 10 ms | 9.9 | 0 |
| 500 Hz, register reads | 491.0 | 9.9 | 6 ms | 32 | 0 |
| #206 (FIFO) | 502.0 | 0 | 2.10 ms | 10.4 | 0 |

The cost: the BNO tilt reference publishes about 70 times a second instead of 99, with its longest
gap 36 ms against a 500 ms limit. #207 (open) trains the ICM bias and heading on the BNO reference
(`ICM_BIAS_TAU`, 60 s, on by default): in a five-minute truth case with a warming gyro the worst
heading error falls from 42.2 deg to 0.88 deg (predicted 0.87). Not yet in water; the A/B is
`ICM_BIAS_TAU` 60 against 0 on a long hold.

## 128. THE DIVE PLUNGE WAS THE SURFACE PUSH CARRIED UNDER; A SPEED-CLAMPED CASCADE WITH A SEATED TRIM ENDS IT IN THE MODEL (2026-12-18)

**Method.** The board's `CTRL_TRACE` (20 Hz) for all nine AUTO dives to 0.2 m on 2026-12-15, read
from that day's flight log. Then a host case on the firmware's own depth code (srot
`test/host/fixtures/depth_dive.cpp`): a hull with the surface buoyancy the trace shows, Bar30
samples at 27 Hz with 0.8 cm noise, the gains flown that day.

**What the trace shows.** The dive ramp finished in 1 to 2 s with the hull still about 14 cm above
its target, and the heave output at -0.1 to -0.25: a hull that floats needs that much to break the
surface. Once under, the same push was a plunge, 4.7 to 14.5 cm past the goal (each dive cut at
the mission's next target; an earlier count of 16.9 cm ran into the next dive) at up to 0.29 m/s,
and the hull then sat deep with a small upward demand while the integral bled off. The single loop
asks 6 m/s of descent per metre of error, with no limit on speed, and its integrator holds position
error.

| depth law (host case) | overshoot | settled within 2 cm |
|---|---|---|
| single loop, the 12-15 gains, hull heavy at depth | 20.5 cm | never |
| single loop, hull light at depth | 17.2 cm | 11.6 s |
| cascade (`DEPTH_VEL_P` 1.2), trim right or 0.03 wrong, heavy or light | 0.6 to 1.4 cm | 6.1 to 9.5 s |
| cascade without the seat | 9.0 cm | |
| cascade without the speed clamp | 3.0 cm | |
| cascade, `DEPTH_VEL_P` 1.2, worst of 30 dives over five noise seeds | 1.4 cm, rising **6.5 cm** back | 10.5 s |
| cascade, `DEPTH_VEL_P` 2.0 (srot #212), the same 30 dives | 1.4 cm, rising 3.7 cm back | 8.3 s |

**The bar that could not see.** Drawn beside the water trace (`tools/site/fig_dive.py`), the
cascade at `DEPTH_VEL_P` 1.2 stopped near the goal and floated back up, which an overshoot bar
does not measure, and its 10 s settle bar passed on one noise draw only. The rise back is the
furthest the hull climbs from the deepest point it reached once the target arrived (measured
from the goal, a first version never counted a hull that stopped short). Swept over `POS_P` 0.6
to 1.5, `VEL_P` 1.2 to 3.0 and `VEL_I` 0.2 to 0.8 on five seeds, `VEL_P` 2.0 is the best, for 9 %
more heave output jitter in a hold. The case now bars the rise at 4 cm, a bar set from the sweep.

The cascade (srot #210, `DEPTH_VEL_MAX` 0.10 m/s) turns depth error into a vertical speed, clamped,
and holds that speed with the integrator on speed error. When a descent takes the whole hull under
(`DEPTH_SEAT_M` 0.10 m) the integral is reseated at the hold trim, which still holds learn
(`DEPTH_TRIM` 0.05 as the seed, `DTRIM_LRN` on the link): seeded at -0.05 on a hull that needs
+0.05, it learned 0.050 in 60 s. Bar: overshoot at most 3 cm and settled by 10 s. It was 8 s until
one case took 9.5 s and no gain setting cured it.

**Turns** (srot #211, `TURN_HOLD_I` 1). A board turn holds the yaw rate integrator while it is far
from its heading. Across 60 host turns (three hull dampings, five plants, four turns) the worst
overshoot fell from 1.01 to 0.74 degrees and the mean from 0.39 to 0.17, and 90s took about 0.1 s
longer. The bar is 0.8 degrees, which the law without the hold fails.

**Not changed: `ALLOC_PRIO`.** Attitude-first allocation would protect roll and pitch from a
saturated heave. But on 12-15 one armed sample in 3512 was scaled (§126), and the attitude-first
path gives up frame 4's null-space redistribution. It stays 0 until water shows saturation.

**Not yet in water.** The water A/B is `DEPTH_VEL_MAX` 0.10 against 0 over three dives each, and
`TURN_HOLD_I` 1 against 0 over two 90s each. `bringup_check` names both under trial settings, kept
apart from the set flown in water.

## 129. THE SET FLOWN FOR THE SAUVC VIDEO: A SOFTER DEPTH LOOP, FOUR TIMES THE ROLL AND PITCH GAIN, AND A ROLL INTEGRATOR THAT HOLDS THE LEGS LEVEL (2026-12-18)

**Method.** The board's `CTRL_TRACE` (20 Hz) during live holds at 0.3 m in the pool, each change
made disarmed between dives and read back off the board; then the five untethered video runs and
the tests after them (srot-integration.md, *Third water*). Band power is the share of each
signal's variance in a frequency band, from an FFT of the hold.

**What was found.** With `DEPTH_VEL_P` 2.0 the heave output carried 59 % of its power at 1 to
3 Hz (peak 1.7 Hz, sd 0.066), and the four off-centre thrusters it drives followed it with
correlation 0.75 to 0.97: the roll and pitch shake was the depth loop. Raising the roll and pitch
gains alone did not remove it.

**The set, as flown and judged by the owner.** `DEPTH_VEL_P` 1.0, `DEPTH_SLEW` 0.3,
`DEPTH_VEL_MAX` 0.1, `DEPTH_EST_W` 3, `MOVE_DEPTH_ACC` 0.1, `ATC_RAT_RLL_P` 0.13,
`ATC_RAT_RLL_I` 0.05, `ATC_RAT_PIT_P` 0.12, `ATC_RAT_YAW_FF` 0.08, `MOT_SPIN_MIN` 0,
`MOT_REV_HYST` 0.04, `KILL_ESC_WIT` 1. The other values of §124 are unchanged.

| measure | before | after |
|---|---|---|
| heave output, share at 1 to 3 Hz | 59 % | 6 % |
| depth sd in a 0.3 m hold | 1.4 to 1.5 cm | 1.1 cm |
| roll, pitch in that hold | ±2.2, ±1.9 deg | ±0.9, ±0.7 deg |
| thruster reversals per second | 3 to 4 | 0 |
| roll during a 7 s leg (`ATC_RAT_RLL_I` 0.015 to 0.05) | -2.1 to -4.1 deg | -0.7 to -1.5 deg |
| dive arrival (srot #215) | never arrived | within 1.5 cm, every dive |

**Retracted the same night.** `TRIM_EN` 1 steadied roll and pitch to ±0.6 deg but loosened depth to
1.4 cm sd and 7.6 cm peak to peak; it is off. `DEPTH_VEL_MAX` 0 (the single loop) read 2.1 cm sd;
the cascade stays. One run each: an indication, not a distribution.

**What would falsify it.** A hold at these values above 1.5 cm sd, or a leg rolling past 2 deg,
on the same hull and trim. The depth-dive host model rebounds these gains up to 8.6 cm; water did
not show it, and the model keeps testing the cascade at its own gains.

**In the review.** Two of these are `tools/pool/srot_replay.py --review` bars now, so the next water
day scores them in one command instead of the night's one-off scripts: `heave_buzz_1_3hz` 0.20
(the heave output's share at 1 to 3 Hz, between the 0.59 that shook the hull and the 0.06 that
did not) and `reversals_per_s` 0.5 (3 to 4 before, 0 after). Every dive is scored for arrival
within 5 cm; one held 10 s that never arrives fails.

## 130. THE DOWNWARD CAMERA HANGS 119 MM BELOW THE IMU: ITS LEVER ARM IS A PITCH TERM, NOT A YAW ONE (2026-12-20)

**Source.** The Onshape export "Assembly 1" of 2026-12-16 (the hull with the
electronics), read with the OCP STEP reader `tools/site/step_to_glb.py` uses.
Its coordinates are Arati.step's: the seven T200 bodies sit where
`hull_geometry.yaml` puts the thrusters, and the hull compound is 702.0 by
171.1 mm, the yaml's envelope. STEP +y is up, the bow is -z, starboard +x
(`hull_geometry.yaml` frame), so body FRD = (-dz, +dx, -dy).

**The ends.** The downward camera looks through a 70 by 70 mm opening in the
bottom hatch (Parts 25 to 27, a 100 by 100 mm stack from y -48.8 to -37.8),
centred at STEP x -19.7, z -35.5; the camera holder (Part 50) starts at y -43.8,
taken as the lens. The SROT board, named by the owner (2026-12-20), is Part 2
under the top acrylic window: x -55.3 to 13.3, y 66.9 to 84.4, z -79.8 to 29.2,
middle (-21.0, 75.65, -25.3). The Bar30 is in a vent plug in the camera's pane,
at the lens's height (owner).

**The offsets** (`frames.yaml`, body FRD, metres, IMU to sensor):

| sensor | value | uncertainty |
|---|---|---|
| downward_cam | 0.010, 0.001, 0.119 | the IMU chip's place on the board: up to 0.054 along, 0.034 across, 0.009 vertical |
| baro | 0.010, 0.001, 0.119 | its height is the lens's to a few millimetres; its place in the pane does not enter the flow scale |

**What it changes.** The earlier sizing (a 0.25 m arm, 0.125 m/s of false sway
at 0.5 rad/s of yaw) assumed a lens far down the hull. This lens is near the
board along the hull, so yaw in place moves it by 0.5 cm/s at 0.5 rad/s. The
arm that matters is vertical: the lens swings 0.119 m per radian of pitch or
roll, 3.6 cm/s of false surge at 0.3 rad/s of pitch, which the 1.7 Hz heave
buzz of section 129 drives. The baro-to-lens gap is zero, so the flow scale
needs no height correction. Both corrections were already in the code and ran
uncorrected while these were null.

**Falsified by** a tape from the IMU chip to the lens's front element that
differs by more than 1 cm vertically.

## 131. BOTTOM TRACKING IS SCORED LEG BY LEG AGAINST THE TAPE, WITH THE BARS SET BEFORE THE RUN (2026-12-20)

**Status: a bar, not a measurement.** Nothing here has run in water. It is written
before the run so the run can fail it (bead 4ch.7).

**The run.** `bottom_track` (arati_planner missions), at 0.4 m: a box on a held
heading (forward 1 m, right 0.5 m, back 1 m, left 0.5 m), a square of 1 m forward
legs with four 90 degree turns, then 2 m out and 2 m back. Every leg is a
`move_distance` at 0.2 m/s, with 3 s at rest after it for the tape.

**The truth.** Each leg's displacement read on the tape at rest, in the body frame at
the leg's start, signed, entered after the run.

**The scorer.** `tools/pool/bottom_track_score.py`. A leg is one Move goal from the
action status in the bag, typed by what `/arati/move_report` says the board flew,
and ends only on a SUCCEEDED result. Every series is read at an instant from samples
on both sides of it, bounded and interpolated, on the messages' own stamps; a missing
stream is an incomplete leg, never a zero. It rotates each leg's `/arati/flow_path`
displacement into the body frame by the heading at its start, so direction is scored
as well as length, and scores every point of a straight leg against its reference line.
Beside each leg it prints the board's own velocity (`/arati/board_velocity`),
integrated over the leg, and the flow path's median latency.

| bar | value | constant |
|---|---|---|
| each leg's displacement against the tape | within max(5 % of its length, 0.025 m) | `LEG_FRACTION` 0.05, `LEG_FLOOR_M` 0.025 |
| refused (blind) flow time per leg | under 10 % | `REFUSED_MAX` 0.10 |
| every point of a straight leg off its reference line | within max(5 % of its length, 0.05 m) | `LEG_FRACTION` 0.05, `DETOUR_FLOOR_M` 0.05 (the board's cross-track tolerance) |
| each named closure (box, square, out and back) on the flow path | within 10 % of its taped length | `CLOSURE_FRACTION` 0.10 |

**Falsified by** a leg outside its bar with the lever arm, the height source and the
exposure all logged. **Self-test:** `--self-test` passes four closed routes whose
answer was chosen (a box at 30 degrees and due north, a square, a square turning
through north), and fails fourteen wrong ones: flow 10 % long, a mirrored heading (on
the box and on the square), left and right swapped in the tape, flow refused from
2 s on, no blind stream, no heading at a leg's start, a flow path silent for a leg's
last second, an aborted goal, a goal with no result, no action status, a 30 cm detour
with the right endpoints, and two invalid closures. Each fails for its own reason.
It also failed when its body-frame rotation was removed.


## 132. THE GYRO MUST COVER A FLOW INTERVAL: GAPS AND CLOCK STEPS MEASURED ON THE WATER RUNS (2026-12-21)

**Question.** Flow is de-rotated with the gyro's mean rate over each interval.
The helper checked only the newest sample's age and clamped both ends, so one
sample, or two with a hole between, passed as a full history (#821). How large
a hole may an interval keep, and what reordering is jitter rather than a clock
step?

**Method.** `tools/studies/gyro_rate_gaps.py` over `/arati/imu_rates` header
stamps in every 2026-12-14 and 2026-12-15 run bag recorded on Kutum (15 runs,
219 035 gaps; the stamps the flow node itself integrates on). Angular
acceleration from consecutive samples one period apart, the largest axis.
Interpolation error across a gap of g at acceleration alpha is alpha g^3 / 12,
in pixels at the 741 px focal length.

**Result.** 50 Hz. Gaps p50 20 ms, p99 60 ms, p99.9 70 ms, p99.99 92 ms; 61
gaps exceed 80 ms, 19 exceed 100 ms, the largest outside an idle stretch 360
ms. Angular acceleration p99 4.9, p99.9 11.7 rad/s^2. At p99.9, a gap of 80 ms
costs 0.37 px (about 4 mm/s at 1 m height on a 120 ms baseline), 100 ms costs
0.72 px, 120 ms 1.25 px. 332 stamps stepped backwards: a continuous population
from 0.25 ms (median) to 7.8 ms, then 9 from 18 to 55 ms.

**Shipped.** `MAX_RATE_GAP_S = 0.08` (flow_math): refuses 0.03 % of gaps and
bounds the interpolation error to 0.37 px at p99.9. `MAX_RATE_REVERSAL_S =
0.01`: reversals up to it are clock-map jitter and are reordered; past it the
history spans a clock step and the interval is refused. `MAX_RATE_HOLD_S` (0.1,
the newest sample's age, which includes transport) is unchanged.

**Falsified by.** A Kutum bag under full vision load whose p99.9 gap exceeds
80 ms, or a measured rotation-only rig where de-rotation leaves more than 0.5
px of false translation: re-run the tool and move the bound with it.

## 133. THE CONTROL FLOW TRACKS THROUGH FRAMES: ONE 0.12 S JUMP ACCEPTED WRONG VELOCITIES (2026-12-21)

**Question.** The flow sent to the board tracked its anchor points to a frame
0.12 s later in one LK jump. At SAUVC speeds that is 33 px (0.3 m/s at 0.8 m)
to 55 px (0.5 m/s): does the path still measure, and when it fails does it
refuse or lie?

**Method.** `tools/studies/synthetic_floor.py`: a floor rendered under the
downward camera (f 740 px at 640 px, from the water HFOV) with exact velocity,
through the shipped functions and constants of the control path. Three floors
(fine grain, 0.25 m tiles over grain, a lane line), one change at a time:
direction, speed, height, exposure blur, turbidity, caustics, and a combined
worst case; 30-40 pairs each. The scorer was written first and its self-test
must catch a floor moving the wrong way and a 5 % height error (it does: 180
degrees, 4.7 %). A wrong value is one off by over 20 % of the speed; that
column was added after the first grid showed accepted wrong values in p95.

**Result.** One jump: on grain, 10 % of pairs wrong and accepted at 0.3 m/s,
95 % at 0.5 m/s, 62 % at 0.4 m height, 65 % in contrast 0.25 with noise 3;
tiles 23 % at 0.5 m/s and 35 % at 0.4 m. The wrong values point 105-180
degrees off and pass the forward-backward and dispersion gates. Chained
through 30 Hz frames (ChainedTracks), every condition: 0 wrong, 0 refused;
clean error 0.03 % either way; worst median error 1.2 % (murky + blur +
caustic on grain); at 60 Hz the same.

**Shipped.** `ChainedTracks` (flow_features) in `_process_control`: each step
forward-backward checked at `fb_reject_px`, a point lost once stays lost, the
measurement is still anchor to now over the baseline. `CONTROL_FLOW_STEP_HZ =
30`: one step (192 points, LK and forward-backward) costs 10.9 ms on Kutum beside
the live vision node (2026-12-21), and 30 Hz scored the same as 60 Hz above.

**Bench, real camera, still vehicle (2026-12-21, air, 0.178 m, Kutum and the
board, chained tracking).** 90 s: the uplink sent 645 samples at 7.4 Hz, bias
0.05 mm/s, sd 0.22 mm/s, integrated drift 4.2 mm (2.9 mm/min); the board's
fused velocity 9.4 Hz, sd 0.10 mm/s, drift 4.4 mm; the board accepted and
delivered all 1261 samples, none rejected, receive age 103 ms.

**Falsified by.** Real floor footage at known speed where the chained path is
wrong more often than one jump, or a Kutum load where the extra LK per frame
starves the frame rate below 30 Hz (not yet measured: the camera is not
attached). The renderer is synthetic: band-limited texture, no lens blur
model, no refraction; it is not the only judge.

## 134. THE CONTROL FLOW WINDOW SLIDES: 30 HZ AT THE NOISE OF THE FULL BASELINE (2026-12-21)

**Question.** The board heard the downward flow at 7.4 Hz: one sample per 0.12 s
window, then a fresh anchor. Can it hear it faster without a noisier sample?

**Bar, written before the run.** Over the synthetic floor grid (grain and
tiles, 20 conditions each), a faster path ships only with 0 wrong values
accepted (over 20 % of speed) and a median error within twice the fixed
window's in every condition.

**Rejected: a shorter window ending early.** Ending a window at the first
30 Hz step whose own relative standard error was under `FLOW_SCALE_SIGMA_FRAC`
fired after one step in every condition (33.3 Hz), with 0 wrong, but failed
the bar: a window's noise is fixed in pixels, so a quarter of the window is
four times the velocity noise. Turbid grain c=0.25: 0.95 % median against
0.31 %; murky combined 2.28 % against 1.06 %; 0.05 m/s 0.27 % against 0.04 %.

**Shipped: a sliding window.** One track set is stepped at
`CONTROL_FLOW_STEP_HZ` (30), and once it spans `CONTROL_FLOW_BASELINE_S` every
step sends the displacement over the last baseline (`ChainedTracks.window`).
The set re-anchors when fewer than twice `CONTROL_FLOW_MIN_TRACKS` points
live (a window can still lose points before it closes) or frames stop for
`CONTROL_FLOW_MAX_BASELINE_S`. Same LK cost per step as before.
`tools/studies/synthetic_floor.py --sliding --floors grain,tiles --pairs 24`:
0 wrong in all 40 conditions; median error equal to the fixed window's
(turbid grain c=0.12 2.10 % against 2.16 %; murky combined 0.97 % against
1.06 %); 19.5 to 28.0 Hz over 1.5 s passes, lowest at speed and in turbid
water where points leave or fail and the set re-anchors.

**What overlapping samples mean downstream.** Consecutive samples share most
of their window, so they are not independent: a filter must not treat 30 Hz
as four times the information of 7.5 Hz. Integrated for distance, each
sample stands for its own step, so the integral is that of a 0.12 s moving
average of the velocity, and the distance is unchanged.

**And what the board does with them, so the host corrects it.** The board's
velocity estimator (srot `velocity_estimator.h`, `correct()` and `update()`)
runs one Kalman update per camera sample, with the variance clamped below at
`sample_var_floor` 1e-4 (m/s)^2, and most bench samples sit at that floor. At
25 Hz with a 0.12 s window it would take about four times the evidence the
pixels hold. `srot_uplink.overlap_variance` floors the sample's variance at the
board's value (`VEL_SAMPLE_VAR_FLOOR`, held to the header by
`test_srot_protocol_drift`), then multiplies it by window over spacing (never
below 1), so the board receives per second what non-overlapping windows gave
it, at the lower latency. A zero, negative or non-finite variance is passed
through unchanged and still refused by the sender.

**Bench, real camera, still vehicle (2026-12-21, air, 0.178 m, Kutum and the
board).** 60 s: the uplink sent 1259 samples at 21.0 Hz (median gap 38 ms:
a step waits for the first frame after its 33 ms), sd 0.19 / 0.14 mm/s against
0.24 / 0.18 at 7.4 Hz, integrated drift 1.0 mm/min against 3.3; vision node
244 % CPU against 254 %, 63.7 C, not throttled. The board delivered 14083 of
14084 samples (one replaced), none newly rejected.

**Falsified by.** A tape slide where the sliding path's distance differs from
the fixed window's by more than the tape, or real floor footage where it is
wrong more often. The renderer is synthetic.

## 135. CONTROL FLOW THROUGH TURNS AND ARCS: THE NODE'S OWN ROTATION FIT, NOT A REFUSAL (2026-12-21)

**Question.** The control path refused every window turning more than
`CONTROL_FLOW_MAX_ROTATION_RAD` (0.03 rad, about 14 deg/s at the 0.12 s window),
so the board coasted on its velocity model through every turn and arc. Can the
camera measure through them?

**Study** (`tools/studies/synthetic_floor.py --mission`, 4.9 m: 1 m forward, a
90 deg turn at 30 deg/s, 0.5 m right, a 90 deg arc at 20 deg/s, 0.5 m back, 2 m
forward, grain and tiles, clear and turbid). The median path refused 33 % of the
mission. Endpoint error with a perfect model coasting through its refusals 1.4 to
1.5 cm; with a rotation fit and no model 1.7 to 1.9 cm. A first study run read 1 to
2 cm more for every method because it integrated each sample at its window's end:
the node stamps it at the middle (`flow_publish._stamp_for`); a straight leg then a
stop read 1.0 cm, 0.18 cm after the fix. Pure rotation through the fit: 0.03 to
0.08 mm/s of false motion at 10 and 30 deg/s.

**Shipped.** The control path already fits translation, yaw and scale about the
principal point in rectified coordinates (`solve_planar_motion` via
`_planar_refit`) and then refused the turn anyway. A window turning past the gate
is now kept when that fit succeeded (`_planar_ok`), never on its median fallback
and never with no gyro. `solve_planar_motion` turns its translation back by half
the fitted rotation: the motion is seen in the interval's end heading and stamped
at its middle. Switch: `control_flow_turns` (on). Node test, an arc at 0.5 rad/s
against the same motion straight: 1.15 % of speed (2.89 % through a separate raw
pixel fit, which skipped the port rectification; 3.5 % without the half-rotation
correction; the test frames turn then move, half a step off a continuous arc).

**Falsified by.** A pool arc or turn tracked against the lane lines or tape where
`control_flow_turns:=false` (the board's model) ends closer than true.

## 136. THE SHELL HULL IN THE CAD: CLEARANCES, FOAM AND WHAT IT DOES TO THE ALLOCATION (2026-12-22)

**Question.** Onshape Assembly 2 is the flown Assembly 1 with the foam-filled
shell added. Is it a hull that can be built and flown: every rotor clear, every
motor on a part that holds it, and how much buoyancy does the shell's foam give?

**Method.** Every edit went in through the Onshape REST API and every check was
read back from Onshape's own geometry. Clearance is a swept test, not a closest
distance: the radius envelope of propeller plus cup along its shaft against
every static vertex and triangle centroid. Propeller hand is checked by a
shape fit that can fail: the wrong hand misses by 1.75 mm at its best rotation.
Foam is a voxel flood fill of each sponson from outside, sealed by a half-space
cap at its open inboard face. Convergence: 1 mm and 0.75 mm voxels agree to
0.3 %. Sensitivity: 14.6 cm3 for each mm the cap moves. Volumes of solids are
Onshape's exact ones; the mesh agrees to 0.154 % on every part. Bore axes are
the exact cylinder surfaces (`tools/studies/final7_from_duct_axes.py`).

**Result.**

| | value |
|---|---|
| swept tip gap, all seven rotors, bore 78.8 mm | 1.21 to 1.26 mm |
| hub off its bore axis | 0.03 to 0.08 mm |
| lateral hubs (issue #507: 3.52 and 1.10 mm off the tunnels before) | on axis |
| roll pods, shell | x = +-120.1 mm, 6.4 mm higher than flown (231.5 mm apart flown, 240.26 mm here) |
| motor plates | the flown part, at the flown relation to motor and pod; 4.00 mm from the shell |
| foam, left / right sponson | 1787.1 / 1746.4 cm3, total 3533.5 cm3 |
| solids, all 95 instances | 2.8997 L, of which the shell skin 0.3194 L |
| CAD displacement | 6.433 L: 6.41 kg in fresh water, 6.59 kg in sea water |
| foam mass at 32 / 48 / 64 kg/m3 | 0.113 / 0.170 / 0.226 kg |

The pressure can is open at its ends in the CAD, so the flood counts its
inside as water. Built, it holds 113 x 113 x 248 mm dry, 3.17 L. Accounted for
so far: solids 2.90 L, foam 3.53 L and the can's air 3.17 L, total 9.60 L.
Neutral at 14.5 kg dry, plus 0.17 kg of foam, needs 14.71 L in fresh water
(14.31 L in sea water). The 5.1 L gap is either volume the CAD does not model
(cable glands, the electronics tray's air, end caps) or mass the vehicle will
not carry. A float test measures which; CAD cannot.

The shell hull's allocation from its bores: rank 6, scaled condition number
3.092, against 3.054 for the flown hull. The roll arm grows by 3.8 %, and
the lateral pair stops rolling the hull in sway.

**Not shipped.** `hull_geometry.yaml`, `geometric_allocation.py` and the
firmware's frame 4 stay the flown hull. Moving the host to the shell hull
alone broke `test_frame4_allocation.py`, which holds the host to the board's
allocator: the board would fly one hull and the host predict another. The
shell hull flies when it is built, and the board's frame is rebuilt from its
geometry in the same change.

**Flying the shell hull on frame 4.** The flown allocation, applied to the shell
hull's bore axes: every pure demand is delivered within 3.8 % (roll gets 103.8 %
on its longer arm, yaw 99.1 %), and no axis leaks more than 0.36 % into another
(roll into pitch). So the first water test of the shell hull needs no new frame.
Its frontal area is 501.2 cm2, against 297.8 cm2 for the hull that swam. If the
drag coefficient stayed the same, the same thrust would buy 77 % of the top speed.
That number, the buoyancy and the centre of mass are what the water measures,
before a frame is built from them.

**Data.** `~/arati_data/cad/2026-12-22-assembly2-final/` (dump, meshes,
volumes, bore axes, the shell allocation, `SHA256SUMS`). The dump comes from
`tools/site/onshape_dump.js`, and `tools/site/step_to_glb.py --dump` reads it.
That route exists because Onshape's REST STEP export names every product '0'.

**Falsified by.** A float test of the built shell hull. Its foam pieces,
weighed and measured, should give 3.5 L, and their buoyancy should close
the 5.1 L gap only if the CAD's other volumes are right. A dry fit where a rotor touches its
bore.

## 137. A SPEED MODEL THAT FORGETS IN EVERY DIRECTION IS LOST IN A LONG CRUISE (2026-12-23)

**Question.** The board's speed model and the host's fallback both learn by recursive
least squares with forgetting. What is left of them after a long run at one thrust?

**Method.** Simulated hulls with known thrust, drag and current. Board learner: 20 seeds,
five minutes both ways and then two hours at one thrust; separately, forward thrust
halved at 15 minutes. Host model: 4 seeds, an hour at one demand; separately, a gain
change at 10 minutes. The rule for the board, set before the sweep: known 99 % of the time,
relearns no slower than before, then the smallest error.

| board model, `velocity_model.h` | unknown in the cruise | relearns a halved thruster |
|---|---|---|
| as it was | 89 %, numbers to 4e12, first broken at about 25 min | 171 s |
| directional forgetting | 0 % | not within 15 min |
| pause at 0.08 | 38 % | 171 s |
| pause at 0.055 | 1.3 % | 191 s |
| **pause at 0.05 (`FORGET_SIGMA`)** | **0 %** | **228 s** |

Nothing met the whole rule. 0.05 keeps the model and costs 57 s of relearning.

Host fallback (`command_velocity.py`, `MAX_DOUBT` 0.3): the prediction for the other
direction after the hour was 1.28 m/s off, and 0.003 with the pause. Of 0.03, 0.1, 0.3
and 1.0, 0.3 had the smallest worst error after the gain change (0.76 m/s; as it was, 2.1).

**Not shown.** Water. No downward flow has reached either model in water.

**Falsified by.** A run with fresh flow where `VM_STAT` stops saying known during a
steady leg or hold.

## 138. POINTS THAT AGREE ON NO MOTION ARE NOT A SPEED, AND A SECOND ESTIMATOR THAT DID NOT EARN ITS PLACE (2026-12-23)

**Question.** Bead 4ch.5 asked for a second, whole-image flow estimator beside the
tracker (LK), for floors where the tracker goes blind. Is there such a floor, and
is the tracker ever wrong without knowing it?

**Method.** Rendered floors with exact velocity (`synthetic_floor.py`: tiles, plain grain,
a lane line), and four real underwater clips looking down (moving sunlight, a tiled pool floor, the
2026 bins, objects on a table), each also darkened and noised. On real footage the
reference is LK on the untouched frames, so it says nothing about light that fools both.
Wrong means off by over 20 % and, on real footage and in the gate test, over 3 px.

**The second estimator: not built.** Phase correlation at quarter size, turn removed by
the gyro, accepted only when the image's two halves agree. The rule set before: it must
answer where LK fails, and never be wrong over 5 % of the time.

| | rendered, 84 conditions | real, four clips |
|---|---|---|
| wrong | 0 of 1,680 | 0 to 4 % |
| answers | 100 % on noise 12, where LK gives 0 on plain grain | 1 to 77 %, where LK gives 100 % |

It met the rule on rendered floors and lost it on real ones: LK never went blind on real
footage, even at 6 % contrast, because real floors have grout and fittings. §28 stands.
Its half-agreement check did refuse every wrong or missing gyro turn on rendered floors.

**What it exposed.** On a dim floor the tracker gave wrong speeds, and all of them came from
one place: when no 8 tracks agreed on a motion, the node used their median instead.

| | fallback wrong | good windows lost without it |
|---|---|---|
| first run | 27 of 32 | 0 of 940 real, 0.5 % of 216 rendered at readable contrast |
| **fresh seeds, rule set before** | **89 of 91** | **0 of 266** |

So with `PLANAR_MIN_POINTS` (8) or more tracks and no common motion, there is no flow. The
board then carries its own speed model for up to 3 s. With fewer than 8 tracks the
median stays, on the filter's path only: the board's path needs 20.

**Not fixed here** (objects at different heights: §143). Real windows wrong with a good fit: 4.4 % on the table clip (objects at many
heights), about 1 % on the bins and the tiled floor. Requiring more agreeing tracks halved
that and threw away 1 to 8 % of good windows, so it was not taken.

**Falsified by.** A water run whose log counts `no_common_motion` while the floor is
plainly readable in the recorded stream.

## 139. THE DOWNWARD PICTURE IS NOT A MIRROR: STARBOARD READ AS PORT (2026-12-23)

**Question.** `flow_velocity` gave forward from `+dy` and starboard from `+dx`. A camera looking
down cannot give both signs equal. Which one is wrong on this mount, and does real footage agree?

**Geometry.** With the bow at the top of the picture, starboard is image +x and aft is +y, so the
floor moves aft when the hull goes forward and to port when it goes to starboard: `vx = +h dy/(f dt)`,
`vy = -h dx/(f dt)`. The same mount gives `dx = +f roll dt` and `dy = +f pitch dt`, which are the signs
section 107 measured on the rig (gains -1.102 and -1.024). So starboard was the mirrored one.

**Real water.** AQUALOC harbour sequences, a downward camera under water, against its COLMAP path, with
the raw picture shift given to `flow_velocity` and no sign put in by hand
(`tools/studies/aqualoc_replay.py --axes --seqs 1 3 7`). Rule set before: both correlations over 0.9.

| sequence | windows | forward | starboard, before | starboard, now |
|---|---|---|---|---|
| 1 | 471 | 0.970 | **-0.970** | 0.970 |
| 3 | 394 | 0.962 | **-0.982** | 0.982 |
| 7 | 519 | 0.990 | **-0.971** | 0.971 |

**Not covered.** Our own camera on the hull, in water. Which way up it sits is read off the sign of
the fitted de-rotation gains, and the hull's fit is still to be done (bead po7.13).

**Falsified by.** The slide test of the pool-day page: 30 cm to starboard that reads negative.

## 140. THE FLOOR'S DEPTH, MEASURED BY THE DIVE (2026-12-23)

**Replaced on 2026-12-24 by section 164:** the fit of tracked points and `flow/dive_floor.py`; a dive is read by `flow/dive_depth.py` now. Our barometer's 3 cm still stands.

**Question.** Can the picture and the barometer give the floor's depth during a descent, well
enough to replace a typed pool depth, and with a sigma that is true? `flow/dive_floor.py`.

**What each part is worth, measured one at a time.**

| | worst height error, rendered dives with 2 to 3 degrees of sway |
|---|---|
| ratio of growth rate to barometer speed (what this replaces) | 5 to 9 % |
| all samples fitted together, tracks not levelled | 11.5 % |
| tracks levelled by the board's attitude | 2.6 %, always low by 1 to 2 % |
| and the end frame warped back and tracked again | 0.3 % |

The remaining low bias was Lucas-Kanade reading a tilting patch short: exact points gave zero.

**Real water: is the picture right?** AQUALOC harbour, seven sequences, growth over 0.25 s
against the COLMAP path: error 0.05 to 0.12 % per interval, slope 0.99 to 1.07, 533 intervals.

**Real water: is the floor right?**

| depth taken from | descents | median error | largest descent |
|---|---|---|---|
| the COLMAP path | 42 | 5.0 % of height | 0.33 m: -0.2 % |
| the sequence's own barometer | 24 | 26.1 % | 0.35 m: +10.7 %, sigma 8.6 % |

The first rule asked for a median under 5 % over every descent with the path as depth, and 5.0 %
misses it. That median is mostly dips of 5 to 15 cm, which are never used, so the script now
judges only the floors the node would accept, and prints the median. Only one descent in each row
is large enough to be accepted: this is thin evidence, and the water run is what decides.

Most of those descents are 0.05 to 0.2 m, and that barometer leaves the path by 2 cm (up to 3.7).
At both ends of a dive that is 3 cm, `DEPTH_DRIFT_M` 0.030, and it is the whole limit: with it no
floor under the 10 % bar is off by over 3 sigma, and descents under 0.3 m are not used. Without it
a 0.20 m descent claimed 4.4 % and was 30 % off.

**The first fit was wrong, and rendering did not show it.** Depth regressed on the picture's
height reads low when the picture's height is the noisy one: up to 96 % low on small real
descents. The shipped fit carries both noises and scores every height.

**Our hull's own dives.** The depth and attitude of ten descents from the pool bags (0.19 to 0.31 m,
up to 48 degrees of tilt) moved the rendered camera, with 1 cm of barometer noise
(`DEPTH_SIGMA_M` 0.010, measured on those descents), 0.3 degrees of attitude error and floors
flat and 2 % sloped, 40 runs: error 2.4 % rms, worst 4.6 %. Their sigma is 11 to 14 %, so none of
them would have been used: they are too shallow to trust an unmeasured barometer on.

**Not covered.** Our own camera in water, and our barometer's slow error, which is borrowed here
from another sensor.

**Falsified by.** A dive of 0.5 m or more whose logged floor is more than 3 sigma from a taped pool.

## 141. THE HULL'S ACCELERATION WAS ON THE WRONG AXES (2026-12-23)

**Question.** Is `/arati/imu`'s acceleration right while the hull moves, and not only at rest?

**Vertical, against the barometer.** The acceleration turned to the world by the board's attitude,
less gravity, against the second derivative of depth. Both through one 2 s Savitzky-Golay window,
armed, wherever the depth's acceleration is over 0.03 m/s2. Right is +1.

| seven water runs, 2026-12-15 and 2026-12-18, 234 to 1183 samples each | slope | correlation |
|---|---|---|
| as published | -0.99 to -1.52 | -0.53 to -0.86 |
| the same bags through the host's repair | +1.01 to +1.71 | +0.56 to +0.86 |

The slope reads over 1 on some runs; the board filters the depth, which would do that, but this
was not separated. So the check is on the axis and not the scale.

The raw board log of the same runs, read without our host, agrees (`zacc` rises as the hull
accelerates down; corrected axes would make it fall).

**Horizontal, against the demand.** The median over the first half second after a surge step of
0.2 (30 steps in four runs): sway axis +0.05 to +0.08 m/s2, surge axis -0.09 to -0.01. The push
is on the wrong axis. It is a small push, and after a second the pitch dominates, so this only
says which axis; the vertical row is the measurement.

**Cause and fix.** BUGS B-172. The horizontal and vertical rows are the same change of axes, which
the code states and a test on each side now checks.

**A check that nearly failed.** The first version of the vertical script flipped the depth's sign
whenever its mean was above zero, and reported +1.09: everything fine. The barometer's own
pressure settled which way depth runs.

**Falsified by.** `tools/studies/accel_vs_depth.py` on a bag from a board at rev 25: a slope outside
0.7 to 2.


## 142. HOW FULL THE BOARD'S LINK IS (2026-12-23)

Every frame in Bondor's logs of the pool session of 2026-12-18, counted by message with its real
length on the wire, against the 11 520 bytes a second that 115200 baud can carry.

| | share of the link |
|---|---|
| mean, all messages | 79 % |
| the 99th percentile second | 95 to 96 % |
| with `CTRL_TRACE` on | 95 %, the trace alone 26 % |
| `NAMED_VALUE_FLOAT` alone | 43 %, about 5000 bytes a second |
| `ATTITUDE` | 16 % |
| `SCALED_IMU2` | 14 % |

**What was done.** A named value was 30 bytes for a 4-byte number. The board packs them now for a
listener that asks (`fc/packed_names.py`). The board's own packer, compiled, puts 103 values out
at under 6.5 bytes each, headers included. At the same rates that is about 1100 bytes a second in place
of 5000, and a link about 45 % full.

**Not measured.** The 45 % is arithmetic from the two rows above. The link has not been measured
with a board sending this form.

**Falsified by.** `bytes_per_s` of `/arati/board_link` on a board that has the packer: above 6900 (60 %)
with the trace off, or an `NV_DROP` that rises.


## 143. THE FLOOR UNDER AN OBJECT: TWO FLAT PLANES, AND THE FARTHER ONE IS MEASURED (2026-12-23)

**Question.** One height scales the picture, the floor's. A prop is nearer and moves faster in the
picture. When it holds most of the tracks the single fit follows it, with a clean residual. Can
the floor be told from the prop without knowing the prop?

**Rule.** Both planes are the same hull moving, so with the gyro's part out their shifts lie on one
line, and the floor's is the shorter (`flow/two_planes.py`). Taken if, set before the run, rendered
wrong windows fall at least 5 times, no bare floor changes, and a real rough seabed's wrong share
rises by under half a point. Wrong is over 10 % off rendered, over 20 % on the seabed, with 20 tracks
or more.

| | single fit | with the rule |
|---|---|---|
| rendered, seeds the numbers were chosen on (1, 2) | 141 of 1440 | 11 |
| rendered, held out (3, 4) | 156 of 1440 | 10 |
| rendered, fresh seeds through the study tool (11, 12) | 140 of 1440 | 14 |
| bare floors changed | | 0 |
| AQUALOC harbour, all seven sequences, COLMAP path | 993 of 4415 | 997 |

Rendered props are 15 to 50 cm tall under a hull at 1.2 m, covering 30 to 70 % of the view, at 0.1 to
0.45 m/s. The cost is 0.3 ms a window on the dev box, not measured on Kutum.

**The first version was worse on real water.** Taking the farther plane whenever a second one was
found gave 0 wrong windows rendered and raised the seabed's wrong share by 6 to 12 points: on rough
ground something is always a little farther. So the two planes must explain 70 % of the tracks, the
smaller must hold 40 % of the larger's, and at most 20 % of the tracks may lie between them. Those
were chosen on seeds 1 and 2 and sequences 1 to 3, and checked on the rest.

**Real props, looked at by eye.** On the 2026 bins it separates the lane tiles from the bin rims, and
on the table clip the floor tiles from the table top. Neither clip has a measured speed.

**Not covered.** A prop that hides the floor completely: there is no second plane to find, and the
speed is the prop's. A sloping floor.

**Falsified by.** `two_planes` counting up in the flow log over a floor with nothing on it.
Reproduce: `tools/studies/objects_on_floor.py`.


## 144. A CHANGED THRUSTER IS RELEARNT IN SECONDS, FROM THE SIGN OF THE MISS (2026-12-23)

**Question.** §137 kept the board's speed model through a long cruise and paid for it: a halved
thruster took minutes to relearn. Can it do both?

**Method.** Simulated hulls with known numbers, the pair of fits the board runs. A wrong model costs
the time it is *trusted* while a 3 s camera gap would end more than 4 cm/s wrong, so that is the
score, over ten minutes after the change. The rule, set before the final sweep: no case worse by more
than a second, no false alarm in the cruise, then the least time.

| mean seconds trusted while wrong, 20 seeds not used for tuning | as in §137 | with the change |
|---|---|---|
| forward thrust halved | 207 | 18 |
| forward thrust down a quarter | 76 | 37 |
| forward thrust nearly gone | 100 | 6 |
| drag up by half | 232 | 63 |
| a current of 0.1 m/s^2 begins | 1.7 | 1.6 |
| ten seconds of bad camera samples | 0.1 | 0.9 |
| 40 h of steady cruise, intervals unknown | 38 % | 0 |

**What does it.** Each miss is scored against each number with its sign (`Learner::changed`,
`velocity_model.h`): `CHANGED` 6, `AGREES` 4, over about 67 intervals. Both fits must lean the same
way. Trust needs the thrust number to 10 % (`REL_SIGMA_MAX`), and forgetting pauses on drag too
(`FORGET_DRAG` 0.12).

**§137 undercounted.** It scored one fit and called the cruise 0 % unknown. The board also needs the
second fit, and that one's drag went negative: the axis was unknown for about a third of a cruise.

**Rejected on the way.** Reopening on any large miss, whatever its sign: two false alarms in 300 h of
cruise, and a bad camera burst left up to 26 cm/s of trusted error. Either fit alone: one calls a weak
thruster a current, the other the reverse, and a new current then cost minutes of trust.

**Not shown.** Water, or a board. A thruster nearly gone is relearnt but usually not trusted again.

**Falsified by.** `VM_STAT` staying known in a run where a camera gap ends more than 4 cm/s off.
Reproduce: `test/native/test_velocity_model.cpp` in srot-control-board (#252).


## 145. A DIM FLOOR WAS LOST BECAUSE ITS NOISE READ AS SUN (2026-12-23)

**Question.** §138 found the tracker answers nothing on a dim, noisy floor. The first guess was that
the corner picker chooses noise and a little smoothing cures it. The rule, set before the runs:
readable floors lose nothing, wrong answers do not rise, dim floors answer clearly more often.

**Cause.** Not the corners. The sun check scores thin bright structure, and sensor noise is thin and
bright. Above its line the floor is eroded, and the erosion removes the floor. On rendered grain at
quarter contrast and noise 8, the same tracker answers 4 of 4 windows with the check off, to 1.2 %.

**The check now.** The picture is smoothed by 1.5 px (`CAUSTIC_SMOOTH_PX`), its noise is measured, and
the share pure noise leaves in the score is taken off (`CAUSTIC_NOISE_SHARE` 0.151). The line is
`CAUSTIC_TOPHAT_MAX` 0.018, fitted on four real clips. On five others it agreed with the first rule on
98 % of untouched frames, called none of the shaded noisy frames sun and missed 0.3 % of the sunny ones.

**Real footage, darkened and noised**, 0.12 s runs, the shipped functions (`sun_or_noise.py`). Wrong is
over 20 % and 3 px from the shift on the untouched frames.

| light, noise | shade: answered before, now | shade: wrong before, now | sun: answered before, now | sun: wrong before, now |
|---|---|---|---|---|
| as filmed | 100 %, 100 % | 0, 0 | 100 %, 100 % | 0, 0 |
| 0.7, 4 | 100 %, 100 % | 0.5 %, 0 | 98 %, 98 % | 12 %, 10 % |
| 0.5, 8 | 91 %, 100 % | 6.2 %, 0.5 % | 83 %, 92 % | 13 %, 13 % |
| 0.3, 6 | 84 %, 100 % | 5.7 %, 1.9 % | 69 %, 81 % | 15 %, 12 % |
| 0.3, 12 | **15 %, 100 %** | 1.9 %, 2.4 % | 7 %, 53 % | 0.8 %, **17 %** |

209 shaded runs from five clips, 121 from three sunny ones. Most of these clips also set the line.

**The rule is missed in one place.** In the darkest row the wrong share rises, because runs that got no
answer now get one: by 0.5 points in shade, by 16 in sun. Sun on a floor that dark is the worst case
left, and caustics stay open (4ch.6).

**Rejected.** Smoothing the tracked picture by 1 or 1.5 px: a clear gain on rendered floors, none on
real shaded ones, and 3 to 5 % wrong on untouched sunny ones. Stretching the contrast was tried only on
rendered floors, where it set the first sun check off; it was not judged on its own.

**Not shown.** The noise was added by computer, independent in every pixel; a real camera's is
compressed and partly smoothed. No dark pool, and not timed on Kutum (dev box: about 3.1 ms per anchor,
was 2.1).

**Falsified by.** The flow log naming sun in a pool with a roof.


## 146. MOTION BLUR DOES NOT COST THE FLOW TRACKER ANYTHING THAT MATTERS (2026-12-23)

**Question.** The plan (4ch.4) was to refuse frames past a blur budget: auto exposure has no cap, and
20 ms at 0.5 m/s and 1 m is 7.4 px. Does blur hurt? A refusal is worth building only if long blur
gives wrong answers, or errors well above the 5 % a leg is allowed.

**Method.** Two ways, both with the true motion known, through the functions the board's path uses.
Rendered floors: three kinds, 0.6 and 1.2 m, 0.25 to 0.8 m/s, 2 to 33 ms, 1728 windows. Real floor
pictures from five clips, slid by 30 and 60 px a window and averaged along the slide, 1000 windows.

| real floor pictures, blur | lit: answered, median error | dim (0.4 light, noise 6): answered, median, p95 |
|---|---|---|
| none | 100 %, 0.03 % | 100 %, 0.07 %, 0.5 % |
| 10 px | 100 %, 0.02 % | 100 %, 0.16 %, 1.1 % |
| 20 px | 100 %, 0.01 % | 100 %, 0.37 %, 1.9 % |
| 40 px | 100 %, 0.02 % | 92 %, 0.45 %, 2.4 % |

Wrong answers (over 20 % off): none in either set. The rendered floors say the same up to 50 px.

**Why.** Both ends of a window are smeared alike, so they still match each other; only contrast is lost.

**Decision.** No blur refusal and no exposure cap. In a dark pool a long exposure is light, and light
is what the tracker runs short of (§145).

**Not shown.** Speed or heading changing inside one exposure, where the two ends differ; and blur in
water. It says nothing about the detector, which blur does hurt.

**Falsified by.** Flow error growing with exposure on a taped leg.
Reproduce the rendered half: `tools/studies/synthetic_floor.py --blur`.


## 147. THE WHOLE MEASURED MISSION, REHEARSED OVER A DRAWN FLOOR AND SCORED (2026-12-23)

**Question.** Does the chain from the picture to the board's measured leg work as one: flow node,
manager, MAVLink, mission runner, recorder, scorer? Each had tests; nothing had run them together.

**Method.** `tools/bench/rehearse_run.sh bottom_track`. A stand-in board draws the floor from where its
hull truly is, through the vehicle's own lens calibration and flat port, and steers only on the
camera speed it receives over MAVLink. It writes the true places the way a tape is written down, and
`bottom_track_score.py` grades the bag against them on the bars of section 131, which were not touched.
Dev box, simulated board.

| `bottom_track`, 12 legs | still water | 5 cm/s current to starboard |
|---|---|---|
| flow against the true place, ten straight legs | 3 mm at worst | 2 mm at worst |
| the same, slow arc / 20 deg/s arc | 9 / 15 mm | 5 / 13 mm |
| farthest off a straight leg's line | 17 mm | 20 mm |
| closures: box, square, out and back | 4, 14, 2 mm | 1, 236, 1 mm (the turns let it drift: srot #254) |
| measurement, hold, route | PASS | PASS |
| arrival | PASS | FAIL: an arc is open loop, and the current took it 74 cm |

**What it found first**, each in no unit test: BUGS B-174 to B-179. Two have numbers behind them.

*The camera clock fit.* 201 interpolations of the whole history against one correlation, 60 random
cases: the same offset to 0.004 us, the same refusals, worst CPU 548 to 696 ms before and 20 to 24 ms
after (dev box).

*How old a sample is still worth sending.* The firmware's own hold (`pos_hold.h`), a camera every 34 ms, a
steady current, 30 s:

| sample age | worst distance from the point after 5 s |
|---|---|
| 80 to 150 ms | 0.3 cm |
| 200 ms | 0.6 cm |
| 250 ms | 10 cm |
| 350 ms | 13 cm |
| 380 ms | the point is lost |

So `FLOW_CONTROL_MAX_AGE_S` is 0.35, from 0.22: a wobble of 10 cm beats a leg that ends. It is a ceiling, not
a target. Under 200 ms is what holds a point.

**Not shown.** Both ends share the lens model, so a wrong calibration cannot show. The hull is a
first-order lag, level, with no thrusters: nothing here is about tuning. The floor is flat, evenly lit
and sharp. No sample rate or age on Kutum was measured. On a loaded PC legs were lost to samples
that came late, before the 0.35 s limit.

**Falsified by.** A leg in water whose tape and flow path disagree by more than its bar.


## 148. A TURN MEASURES WHERE THE CAMERA SITS (2026-12-23)

**Question.** The lens's offset is known from the CAD to about 5 cm along the hull (section 130). An offset
that is wrong reads a turn as travel. Can the hull's own turns measure it, with no tape?

**Bar, set first.** Within 1 cm, 19 times in 20, in a current of up to 10 cm/s, and silent otherwise.

**Method.** `camera_arm.py`: in a turn the lens moves at rate x offset, which turns with the hull, and a
current does not. Least squares over every turn, each with a current of its own. It speaks when its sigma is
at most 1 / 2.45 cm. Simulated turns at 45 deg/s, 30 samples/s, offsets up to 25 cm, 300 each:

| camera noise | turns | says something | error, 95 % |
|---|---|---|---|
| 1 cm/s | one of 90 degrees | never | -- |
| 1 cm/s | four of 90 | 288 of 300 | 0.8 cm |
| 1 cm/s | one of 180 / of 360 | always | 0.7 / 0.4 cm |
| 2 cm/s | eight of 90, or one of 180 | never | -- |
| 2 cm/s | one of 360 | always | 0.7 cm |
| 2 cm/s, floor height 5 % wrong | one of 360 | always | **1.7 cm: the sigma cannot see it** |

One long turn beats the same angle in quarters, because each turn also has to find its current. The error
over its sigma had a spread of 0.87 to 0.94, the height row apart: the sigma is honest about noise, a little wide.

Only the stretch above half the top rate is used. Of 0.1, 0.5, 0.8 and 0.9, with and without averaging the
rate over the camera's window, it had the smallest worst case over six kinds of turn (0.97 cm), and
needs no averaging.

**Through the whole chain** (`rehearse_run.sh ... --lens 0.08 -0.04`: the lens truly 8 cm ahead and 4 cm left,
`frames.yaml` saying 1.0 and 0.1), in currents of 5 to 6 cm/s:

| flown | the manager said | off by |
|---|---|---|
| `bottom_track`, its square's four quarter turns | +7.9, -3.7 cm | 0.3 cm |
| `yaw_right 360` | +7.5, -3.7 cm | 0.6 cm |
| then `yaw_left 360` | +7.9, -3.9 cm | 0.1 cm |

One direction is off by more than its sigma (0.1 cm): the stand-in starts and stops a turn at once, which pulls the
answer one way, and the other direction pulls it back. So turn both ways.

The `bottom_track` run also shows what the wrong offset costs: both arcs failed on measurement, 12 cm out, where
the right offset gave 5 and 13 mm (section 147).

**Not shown.** No real camera or water. It measures from the point the hull turns about, which is the
IMU only if the hull turns about the IMU.

**Falsified by.** A tape on the built vehicle that disagrees by more than 1 cm with a sure answer.


## 149. EVERY DISTANCE AND SPEED VERB, REHEARSED ONCE (2026-12-23)

**Question.** Section 147 flew one mission. Do the other verbs that move the hull say the truth about it?

**Method.** `rehearse_run.sh` with a mission per row, a 3 cm/s current to starboard unless noted, the stand-in's own
place as the truth. The camera's number is the one in each verb's own result.

| flown | the camera said | truly |
|---|---|---|
| `move_distance` 1 m, then 0.5 m to port | +1.01 / -0.51 m | +1.009 / -0.512 m |
| `move_distance` 3 m, still water | +3.01 m | +3.005 m |
| `move_forward` 3 s at 40 % | +0.50 m, +0.08 m right | +0.53 m, +0.08 m right |
| `move_left` 3 s at 40 % | -0.44 m right | -0.46 m right |
| `set_depth` with `MOVE_HOLD_XY` 1, as the board ships | 0.00 m | 0.00 m; 15 cm of drift without it |
| a full circle each way, `MOVE_HOLD_XY` 2, 6 cm/s | no camera offset said, rightly | within 2.3 cm in each 120 degree leg |
| kill switch pulled 5 s into a 3 m leg | leg FAILED, disarmed at once, arming refused | thrust cut |

A verb's own number misses the last few centimetres of coasting, because it is read as the verb ends. The pause after it has them.

**Not shown.** The same limits as section 147. `go_to` and the vision verbs were not flown.

**Falsified by.** A taped leg whose own result is wrong by more than 5 %.


## 150. LOCALIZATION ON THE BOARD'S OWN VELOCITY STREAM: 7 mm a leg to 1 mm, and `retrodict` buys nothing (2026-12-23)

**Question.** Section 90 left `retrodict` off until a run with moving truth. And why was localization 10 to
30 mm out on legs the camera's path had to 1 mm?

**Method.** One rehearsed `bottom_track` (section 147's stand-in, 3 cm/s current), three localization nodes on
the same topics at the same time: the old input (`velocity`), the new one (`control_velocity`), and the new
one with `retrodict:=true`. Nine legs, 0.5 to 1.3 m, each against the stand-in's own place. The bar, set
before the run: `retrodict` goes on if it halves the median leg error and on-arrival error is over 2 % of a leg.

| localization reads | median | worst complete leg |
|---|---|---|
| `velocity` | 7 mm | 15 mm |
| `control_velocity` | **1 mm** | 1 mm |
| `control_velocity`, `retrodict:=true` | 1 mm | 2 mm |

The ninth leg was cut short when this computer stalled (the board's newest picture reached 405 ms, its limit
is 400); all three end it 8 to 10 mm out and so does the camera's path.

**Decision.** Localization reads `control_velocity`. `retrodict` stays off.

`go_to` was flown for the first time: from `start_at 0 0 0` to (1.5, 0), (1.5, 1.5) and back, each inside its
0.35 m tolerance, the filter ending where the camera's path did to 1 cm.

**Not shown.** Drawn floor, stand-in board, a perfect heading. In water the heading and the height decide.
The cost of 20 to 30 updates a second on Kutum was not measured here; section 90 has 46 a second at 2.4 % of a core.

**Falsified by.** A taped leg in water where `/arati/odom` is further out than `/arati/flow_path`.

## 151. THE VISION VERBS IN A CURRENT, AND A GATE PASSED BY A MEASURED LEG (2026-12-23)

**Question.** Do `vision_align`, `vision_move` and the SAUVC gate missions work in a current of a few cm/s?

**Method.** `rehearse_run.sh` with `--prop` and `--gate`: the real manager, flow node and mission runner against
the stand-in board, and a stand-in detector that draws each box through the shipped lens and flat port, 40 ms
late. The truth is where the stand-in hull is. Currents of 4 cm/s, from the side and from ahead.

**Before.** In still water `vision_move(fwd=50)` timed out at 48 to 49 % of the frame. From the side, both
aligns ended 60 px off, timed out. From ahead, the move stopped at 20 % and the pass-through timed out.

**The approach.** Demand in proportion to the missing fill falls under what the current takes. An integral was
swept over 96 hulls, currents and targets: with none, 42 never arrived; with 0.5 to 8 s and no band, all did.
Rule, set first: arrives in every case, worst time within 5 % of the quickest, then the gentlest arrival.
`APPROACH_TI_S = 6.0`.

**The drift.** The three closed loops enter `POS_HOLD` where the board has it and takes our flow, else
`DEPTH_HOLD` as before. Then the bin was centred to 1 to 4 cm and the gate filled 50 % in about 11 s, in still
water and in both currents.

**The gate.** 1.5 m wide, 5 m ahead, 0.5 m to the right, a 4 cm/s cross current. Distance off centre at the crossing:

| how it is passed | out | back |
|---|---|---|
| `align`, then `move(fwd=None)` | 0.47 to 0.51 m | not read |
| the same with `maintain=0` | 0.08 to 0.09 m | 0.04 and 0.27 m |
| `vision.through` (centre at 75 % of the frame, then `move_distance`) | **0.06 to 0.08 m** | **0.04 to 0.10 m** |

The last row is read where the leg starts; the legs themselves went at most 0.02 m sideways. Most of what is left
is the lens: its axis is 18 px right of the picture's middle, which is what `align` centres on, 5.5 cm at 1.75 m.
0.59 m is a touched pole for a hull 0.32 m wide. A side integral on `maintain` was swept too (576 moving cases,
bar: the worst crossing smaller and still water no worse). None passed: each made still water worse, 0.11 m to
0.18 m or more. So the last two metres, where the gate has left the picture, are a measured leg instead.
The range to the gate read 1.76 to 1.78 m against 1.74 to 1.75 m true.

**With the computer overloaded** (load 13 to 33 on 12 cores) the board stopped the leg for stale flow up to nine
times in one pass. `through` asked for the rest each time and both passes still ended on their line, 2 of 2.
Giving up after the second stop, as it first did, finished on a clock and went 0.48 m sideways.

**Not shown.** No water, no real board, no real detector: a box is always found and its edges are exact. A gate
seen at an angle reads narrower, so further away, and the leg runs long by as much. POS_HOLD and `move_distance`
have never been verified in water, and both trust the sign of the flow: check it by hand with `arati travel`
first (`pool-day.md`). A POS_HOLD that keeps the learnt current under the sticks is srot #255.

**Falsified by.** A taped gate in water crossed more than 0.25 m off centre, or a leg that ends short of it.

## 152. THE WHOLE SAUVC RUN REHEARSED, AND A SEARCH THAT GOES SOMEWHERE (2026-12-23)

**Question.** Do the SAUVC missions work from where they start, and what do they do when they see nothing?

**Method.** Section 151's rehearsal, currents of 3 and 4 cm/s, on a computer loaded to 13 to 24 on 12 cores.

**The search.** Each time a vision verb lost its target it crept 0.6 s ahead, 6 cm, then looked for 2.3 s: 1.2 m
in the drum's whole 60 s. A drum 1.5 m ahead was never found. A sighting cancels the move under way, so the
step can be long: `swim.Ahead` goes a metre at a time with `move_distance`, 8.2 s a step, up to a limit. The same
drum was found on the first step.

**The blind leg.** It was a fixed time on top of whatever had been searched, so 40 s after a long search aimed at
the far wall. It is now what is left of one distance, counted by the camera from where the pass began.

**The budget.** `through` had the 60 s that used to be for centring alone. From 12 m it ran out 5.5 m short with
the gate 4 px off centre, and the pass counted as blind. `SAUVC_GATE_ALIGN_S = 100.0`, `SAUVC_QUAL_GATE_ALIGN_S = 80.0`,
at gain 40. When time still runs out with the gate centred, the measured leg starts from there.

| flown | result |
|---|---|
| navigation, gate 12 m out | crossed 0.08 m off centre |
| qualification, gate 10 m out | 2 of 2, 0.09 and 0.11 m off centre |
| qualification, no gate ever seen | 11.2 m out within 5 cm of the line, turned, 4.9 m back; reported 0 of 2 |
| drum 1.5 m ahead, 0.4 m right | released 0.10 m from the middle of a 0.60 m mouth |
| `sauvc_full`, gate at 8 m, drum at 12 m | crossed 0.07 m off centre, released 0.09 m from the middle |

**The drum is taller than the picture.** From 0.95 m above its mouth the frame shows about 0.5 m fore and aft, so
a clipped box reads centred anywhere within 0.12 to 0.15 m (computed with the shipped lens). The mouth's radius
is 0.30 m, so the ball goes in, with half the margin gone before the dropper's own offset is counted.

**Scored.** `bottom_track_score.py` counted the search leg a sighting cancels as a lost leg and failed every such
run. Cancelled goals are left out and counted aloud now; a taped leg that was cancelled still fails. The legs of
the `sauvc_full` run then read within 3 mm of where the hull went.

**Not shown.** As section 151: no water, no real detector, and the hull's speed is assumed. The search goes
straight ahead, so a drum off to the side of the picture (0.4 m at that height) is swum past.

**Falsified by.** A search leg in water that goes past a drum the recording shows.

## 153. A PROP FIX PLACES THE HULL, NOT THE LENS, AND A CUT-OFF PROP GIVES NO RANGE (2026-12-23)

**Question.** Are `fix_from_prop`, `fix_position`, `go_to_prop` and `place_prop` true? **Bar**, set before the run: a
fix within 5 % of the range plus 5 cm of where the hull is, and within twice the sigma it claims.

**The forward lens's place.** The Onshape dump of "Assembly 2" (2026-12-22), in section 130's axes. It repeats that
section's numbers for the downward lens (0.009, 0.001, 0.119) and the board (Part 2, middle x 10.4, y 21.1, z -8.4).
At the bow tip a square window stack, 65 mm across (Parts 40 to 43, the same build as the bottom one), is centred at
x 11.5, y -33.0. Its housing runs from z -316.7 to -286.7, and its front is taken as the lens: `forward_cam` =
**0.308, 0.001, 0.054**. No camera is modelled in it, so that it is the camera's window is read from its build.
Uncertainty along the hull: 0.030 for the lens's depth in the housing, 0.054 for the IMU chip's place on the board.

**What it was worth.** A fix put the hull where the lens is: 0.31 m off along the bow, with a claimed sigma of 1 to
4 cm. After `start_at` the filter would throw such a fix out as an outlier, and with no start it would believe it.

**Rehearsed** (section 151's method, 3 cm/s of current, lens in the nose, a gate at 6.0, 0.6 and one at 6.5, -1.2):

| what | said | true | off by |
|---|---|---|---|
| `fix_from_prop`, 5.7 m | 0.026, -0.004 | 0.000, 0.000 | 2.6 cm |
| `fix_position`, two gates | -0.001, -0.007 | 0.000, 0.000 | 0.7 cm |
| `fix_from_prop` after `go_to_prop`, 2.5 m | 3.198, 0.313 | 3.182, 0.314 | 1.6 cm |
| `place_prop`, one post out of the picture, before | 6.99, -1.32 | 6.50, -1.20 | 51 cm, sigma 2 cm |
| the same, after | refused: never seen whole | | |
| the same, turned 20 degrees toward it | 6.510, -1.201 | 6.50, -1.20 | 1.0 cm |

**The cut-off prop.** A box that ends at the side of the picture is narrower than its prop, so it reads as further
away, and its middle is not the prop's. `range_to` answers None for one, and `fix_position` leaves it out. The margin
is the control loop's own `EDGE_MARGIN`.

**The sigma** also carries the filter's heading sigma times the range now, and 0.35 m when a mount is not measured.

**Not shown.** The stand-in draws exact boxes: a real detector's are a few pixels off, which `range_to` prices at one
pixel. **Falsified by** a tape from the IMU to the forward lens that differs by more than 6 cm, or a fix at 180
degrees that disagrees with the one at 0 by more than their sigmas.

## 154. THE FLOOR READ THROUGH MOVING LIGHT, FROM THE WHOLE PICTURE (2026-12-23)

**Replaced on 2026-12-24 by section 164:** the second reading and who overruled whom.

**Question.** Sun through waves paints bright lines on the floor that move on their own. What does the board hear
then, and can it hear the floor? **Bar**, set before the runs: with sun, wrong by more than 2 cm/s in at most 5 % of
the windows answered, and answered in at least half; without sun, no case worse than the tracker alone; and
`bottom_track` rehearsed in sun passes the scorer it passes in shade.

**Why it can work.** The sun is a disc half a degree wide, so its light on a floor 1.4 m down has no detail finer
than about 5 mm. A floor has. Phase correlation gives every detail size one vote, and there the floor wins by number.
Sections 28 and 138 rejected it as the primary. It is not: it is the check on the tracker, and speaks when that lies.

**Drawn light** (`tools/studies/moving_light.py`: 40 waves, refraction at the surface, 1.4 m of water, a camera's
noise, blur and JPEG; the truth is the drawn motion; 2 seeds, both floors, at rest and at 0.3 m/s). Answered / median
cm/s / wrong by over 2 cm/s of those answered:

| case | floor | tracker | whole picture | together |
|---|---|---|---|---|
| sun | tiles | 50 % / 37.51 / 100 % | 96 % / 0.18 / 0 % | 96 % / 0.18 / 0 % |
| sun | grain | 31 % / 39.84 / 100 % | 73 % / 0.17 / 0 % | 73 % / 0.17 / 0 % |
| soft waves | tiles | 50 % / 39.62 / 100 % | 100 % / 0.15 / 0 % | 100 % / 0.15 / 0 % |
| soft waves | grain | 50 % / 42.04 / 100 % | 100 % / 0.14 / 0 % | 100 % / 0.14 / 0 % |
| steep waves | tiles | 44 % / 27.44 / 100 % | 79 % / 0.18 / 0 % | 81 % / 0.19 / 3 % |
| steep waves | grain | 23 % / 37.56 / 100 % | 50 % / 0.27 / 0 % | 54 % / 0.28 / 8 % |
| camera noise 10 grey levels | tiles | 50 % / 37.13 / 100 % | 58 % / 0.33 / 0 % | 69 % / 0.38 / 15 % |
| camera noise 10 grey levels | grain | 35 % / 39.28 / 100 % | 2 % / 0.36 / 0 % | 33 % / 38.67 / 94 % |
| mosaic floor | tiles | 40 % / 38.20 / 100 % | 98 % / 0.17 / 0 % | 98 % / 0.17 / 0 % |
| mosaic floor | grain | 46 % / 41.06 / 100 % | 73 % / 0.14 / 0 % | 75 % / 0.14 / 3 % |
| turning at 10 deg/s | tiles | 50 % / 36.42 / 100 % | 94 % / 0.17 / 0 % | 94 % / 0.17 / 0 % |
| turning at 10 deg/s | grain | 29 % / 39.38 / 100 % | 65 % / 0.24 / 0 % | 67 % / 0.24 / 3 % |
| turning at 30 deg/s | tiles | 46 % / 36.03 / 100 % | 100 % / 0.18 / 0 % | 100 % / 0.18 / 0 % |
| turning at 30 deg/s | grain | 29 % / 40.77 / 100 % | 92 % / 0.22 / 0 % | 92 % / 0.22 / 0 % |
| a camera's fixed pattern | tiles | 50 % / 36.60 / 100 % | 92 % / 0.26 / 0 % | 92 % / 0.26 / 0 % |
| a camera's fixed pattern | grain | 31 % / 39.31 / 100 % | 56 % / 0.32 / 0 % | 56 % / 0.32 / 0 % |
| grain below the noise | tiles | 38 % / 35.94 / 100 % | silent | 38 % / 35.94 / 100 % |
| grain below the noise | grain | 46 % / 40.20 / 100 % | silent | 46 % / 40.20 / 100 % |
| no sun | tiles | 100 % / 0.04 / 0 % | 100 % / 0.19 / 0 % | 100 % / 0.04 / 0 % |
| no sun | grain | 100 % / 0.04 / 0 % | 100 % / 0.26 / 0 % | 100 % / 0.04 / 0 % |
| no sun, 0.8 m/s | tiles | 100 % / 0.04 / 0 % | 50 % / 0.20 / 0 % | 100 % / 0.04 / 0 % |
| no sun, 0.8 m/s | grain | 100 % / 0.05 / 0 % | 50 % / 0.31 / 0 % | 100 % / 0.05 / 0 % |
| no sun, dim and noisy | tiles | 96 % / 0.25 / 0 % | 33 % / 0.56 / 0 % | 96 % / 0.25 / 0 % |
| no sun, dim and noisy | grain | 96 % / 0.36 / 0 % | 8 % / 0.93 / 0 % | 96 % / 0.36 / 0 % |
| no sun, turning at 10 deg/s | tiles | 88 % / 0.32 / 0 % | 100 % / 0.16 / 0 % | 100 % / 0.25 / 0 % |
| no sun, turning at 10 deg/s | grain | 92 % / 0.16 / 0 % | 100 % / 0.16 / 0 % | 100 % / 0.16 / 0 % |

**The 5 % bar is missed** in steep waves on grain (8 %), at camera noise 10 (15 and 94 %) and with grain below the noise
(100 %). Every one of those wrong speeds is the tracker's, from before a reading had caught it or where none was
possible. Without sun one case is worse than the tracker alone: a faint floor on tiles behind a fixed pattern, 4 % wrong
against 0 %, one window of 24.

**Tried and rejected:** asking the sun detector (`caustic_score`) to demand a witness for the tracker. It scores a shaded
mosaic floor over its line in every frame and drawn sun on grain in none, so it would silence good flow and miss bad.

**Rehearsed** (`rehearse_run.sh bottom_track --sun 0.05`, tiles, on the dev PC). With the reading off, a hull at rest read 0.3 to 0.4 m/s and the mission's
own check refused to start. With it on:

| flight | straight legs, worst | arcs, worst | closures | refused | scorer |
|---|---|---|---|---|---|
| sun | 0.9 cm on 1 m, 1.4 cm on 2 m | 0.8 cm | 0.3 to 0.5 cm | 0 % | PASS |
| sun, 4 cm/s of current across the pool | 1.2 cm on 1 m, 2.1 cm on 2 m | 2.6 cm | 0.6 to 16.5 cm | 0 % | measured PASS, arrived FAIL |
| no sun | 0.1 cm on 1 m, 0.2 cm on 2 m | 1.3 cm | 0.2 to 0.3 cm | 0 % | PASS |

In the current the slow arc rode the water by 0.59 m, because `move_arc` holds a rate and not a line, and the
pause after the last arc drifted 6.2 cm (bar 5); the flow measured both. In sun a reading is 0.4 % long and 0.6 %
to one side, more than the tracker in shade, and not explained.

What the flights found that the drawn cases had not, each with a test that fails without its fix:

- **A hull starts at rest.** Still was only believed after a motion, so the start was silent. Still is believed
  now until the gyro's own shift passes 3 px in a window, which only a camera's fixed pattern can sit through. In
  the water runs of 2026-12-15 the hull passed 3 px in 20 to 40 % of the windows it was under way.
- **A turn past 10 degrees a second gave no reading, and after 3 s the tracker was believed again**: the last arc
  was off by 1.03 m. The window's frames are turned to one heading by the gyro first, and a doubt lasts 30 s.
- **A median in a turn is not the tracker's word.** Comparing with it called the light moving in shade.
- **A few lost frames cost 0.27 s of silence**, for the reading began again. They make one longer window now.
- **The doubted tracker, tried again, never went back to rest when it found nothing**, and took the frames the reading
  needed. A try ends after 0.3 s.

Legs lost along the way were the PC's: rehearsal bags on a RAM disk had put 12 GB into swap. `rehearse_run.sh` runs ahead
of the machine's other work now, where that is allowed.

**Real light** (`--clips`, three archive clips looking down; truth from SIFT over 0.53 s, so only runs with a strong
floor have one: 6, 1 and 9 of 45). Pixels off over the run, median:

| clip | runs answered by both | tracker | whole picture | together |
|---|---|---|---|---|
| octagon_1 | 4 of 6 | 2.7 | 1.8 | 2.7 |
| bin+oct_1 | 2 of 6 | 1.6 | 0.7 | 1.6 |

**This does not show a gain on real light**: too few runs, and a floor strong enough for SIFT is one the tracker holds
too. It shows no harm. The evidence for the gain is the drawn light, whose physics is right and whose floors are ours.

**Cost** on the dev PC: 147 ms a second when read all the time against the tracker's 364, so 0.40 of it. While the
two agree it is read twice a second, and while the tracker is doubted that one runs 0.3 s in every 3. Kutum's
cost is **not measured**.

**Unsolved then, solved in section 158:** a floor whose grain is weaker than the camera's own noise was not read, and
with no reading to catch it the tracker was believed there, so the light's speed went out.
**Not shown:** any of it in water, or outdoors with the hull still (arati-4ch.6). **Falsified by** a sunlit pool where a hull held
still against the wall reads more than 1 cm/s with `light=` counting in the flow log.

## 155. THREE FLARES BUMPED, AND THE WHOLE SAUVC RUN IN ONE DIVE (2026-12-23)

**Question.** Does the flare task touch the flares? The bar, set first: each of three 16 mm poles is hit by the bow, in
order, and the hull comes clear of it.

**Method.** `REHEARSE_SHIELD=1.36 tools/bench/rehearse_run.sh` with a `--gate NAME AHEAD RIGHT 0.016 0.8 1.5` for each pole,
on the dev PC. The stand-in detector reports nothing narrower than 10 px, the floor measured in *The detector's floor*
above. The referee is the stand-in's own hull, 0.702 by 0.320 by 0.171 m: it prints `HIT` when that box is on a pole.

**Before:** no pole was touched, 0 of 3 (B-192).

| flight | poles, m to the side | hit, cm off the bow's middle | time |
|---|---|---|---|
| 3 cm/s across | 0.2, -0.2, 0.2 | 0.9, 0.0, 2.8 | 173 s |
| sun, 4 cm/s against | 0.35, -0.35, 0.35 | 0.7, 2.6, 1.7 | 204 s |
| the whole run: gate, drum, flares, 3 cm/s across | 0.9, 0.5, 0.9 of the start | 1.5, 0.2, 2.7 | 148 s for the three |

In the whole run the gate was crossed and the marker released 10 cm from the middle of the 60 cm drum, as without flares.

**The constants.** The last leg starts when one pixel of width is worth 5 cm: there a box 3 px too wide reads 0.19 m
short, under the 0.3 m push. At 15 cm, tried first, it stopped short. A glimpse lost again costs the next search 1.5 s,
because a fixed 1.5 s left the third pole at the edge for its whole 60 s; the time per pole is 90 s now.
The depth is 1.23 m: 1.35 m, the finals floor, less a dive's worst overshoot in water (section 124).

**Not shown.** No water, no board, no real detector, and no ball: a push is reported as an attempt. The order was never
received by radio here. A pole more than about 0.4 m to the side of the lane is not seen at all, so the
hull must be brought there. When poles stand in line the search for the next brushes the last one again (seen in two of
the three flights). The task stays off (`SAUVC_FLARES_ENABLED`). **Falsified by** a pole in water that the detector reports steadily
and the hull does not touch.

## 156. THE DRUM FOUND FROM THE GATE, AND THE FLARES BEFORE IT (2026-12-23)

**Question.** The rulebook's figure puts the drums' mat 8 to 10 m past the gate, its 8 m row across the way in. Does the
drum task find a blue drum off the gate's line? The bar, set first: the marker is released inside the 60 cm mouth.

**Method.** `tools/bench/rehearse_run.sh` on the dev PC, floor 1.9 m, 3 cm/s across, the drum 9.5 m ahead and 2.4 m to
the left, drawn for both cameras (`--prop` and `--gate drum_blue`). `--see 5`: the forward camera sees nothing past 5 m.

| flight | result | lens from the drum's middle at release | time |
|---|---|---|---|
| before: 6 m straight ahead, looking down | never seen, ball held | - | 85 s |
| `vision.over`, unlimited sight | released | 2.1 cm | 174 s |
| `vision.over`, `--see 5` | released | 2.2 cm | 173 s |
| the same, with the 8 s look | released | 2.4 cm | 160 s |
| the whole run: gate, three flares, drum (drum 9.5 m past the gate, 2.1 m left) | 3 of 3 flares, released | 2.0 cm | 388 s |

**The order.** The flares stand between the gate and the drums, and the far wall 1.6 m behind the drums, so the flares come
first and both tasks count their metres from the gate.

**The constants.** A drum leaves the forward picture about 3 m short, and the verb then waited out its budget for it (22 to
67 s). Fourteen looks that did find their target took 2.0 to 3.6 s, so `LOOK_S` is 8 s, about twice the slowest.
The whole run's 388 s include one such wait and ten legs interrupted for lack of flow: another program held three cores
then, and the eight flights before it had 0 or 1.

**Not shown.** No water, no board, no real detector: whether the model sees a drum at 5 m, obliquely, is unmeasured. Red
drums beside the blue one were not drawn. With flares on, the worst-case plan (`RunBudget.plan`) has no time left for the
drum; the flights used under half of it. **Falsified by** a blue drum in water that the forward camera reports and the hull
does not end above.

## 157. A CURVE A CURRENT DOES NOT BEND, AND TIMED LEGS THAT LEAN ON IT (2026-12-23)

**Question.** `move_arc` runs on a clock, and 3 to 4 cm/s of current moved its end by half a metre (section 154). Can the
board fly an arc that ends where it was asked? **Bar**, set first: every curve REACHED, within 5 cm or 5 % of its length and
1 degree, in 5 cm/s of current from any side.

**Method.** Firmware rev 26 (srot #256): the point the board holds on the camera runs along the arc from rest to rest.
`test/native/test_curve_leg.cpp` flies the firmware's own leg on a first-order hull with 2 cm/s of camera noise and a yaw
loop that gives 90 % of the rate asked. No water, no board.

| 5 cm/s of current | on a clock | measured |
|---|---|---|
| 40 curves, radii 0.4 to 4 m, ahead and astern, current from four sides | miss by 14 to 90 cm | worst miss 4.7 cm, 4.2 cm off the arc |
| through `movement.cpp`, 2 m and 90 degrees each way | - | 0.9 and 0.5 cm, 0.1 degree |
| a 6 s timed leg or arc | carried 30 cm | 3.4 cm once a hold has learnt the current |

**The constants.** The point's acceleration, `CURVE_ACCEL` 0.10 m/s2: 0.05 to 0.25 all pass, the worst miss 4.5 to 5.2 cm and
the longest curve 28.1 to 24.0 s; at 0.10 it is 4.7 cm and 25.4 s, and slower gains nothing. The yaw rate adds 1 rad/s for
each radian off the arc's heading; without it 5 of 40 curves were not reached. `CURVE_MIN_BEHAVIOUR_REV` 26: an
older board ignores the turn and flies straight.

**Tried and left out:** the point's speed fed forward, a lock on the end heading, a wider heading limit. None changed a result.

**Rehearsed** (`rehearse_run.sh bottom_track --drift 0.04 0.0`, the whole host against the stand-in board): 2 m through 90
degrees ended 3.7 cm from where it was asked, 1.7 cm off its arc at worst. The 15 s timed arc, carried 0.59 m before, missed by
6.1 cm (bar 8.1).

**Not shown:** water, or a board. A timed leg leans only on what a hold or measured leg learnt in the last 60 s; the first
leg of a dive rides the current. **Falsified by** a taped curve in a pool with a current that ends more than 10 cm off.

---

## 158. A FLOOR FAINTER THAN THE CAMERA'S NOISE, READ THROUGH MOVING LIGHT (2026-12-24)

**Replaced on 2026-12-24 by section 164:** the same.

**Question.** Section 154 left faint floors unread in sun, and the board was told the light's speed there. **Bar**, set
first: with sun, wrong by more than 2 cm/s in at most 5 % of the windows answered, in every drawn case; without sun, no
case answered 5 points less often than the tracker alone.

**What hid the floor was the vote.** Phase correlation counted every detail size once, and on a faint floor most sizes
hold only noise. A quarter of the picture finds the true shift as its strongest answer, in percent of windows (40 a case,
grain at 0.35):

| sizes that vote (cycles a pixel) | tiles | grain |
|---|---|---|
| all, as in section 154 | 8 | 0 |
| 0.03 to 0.12 | 100 | 98 |
| **0.05 to 0.15** | **100** | **98** |
| 0.05 to 0.20 | 95 | 85 |
| 0.12 to 0.30 | 0 | 0 |

Of the three bands run through the whole reader on 13 cases, 0.05 to 0.15 answered the faint floors most often. **It is not
right for every floor**: on a real clip (octagon_1, farther from its floor) it answered no run where the old vote answered
5 of 9. So the band votes first, and all sizes only when the band gives no answer (4 of 9 there, none over 3 px off).

**Drawn light** (`tools/studies/moving_light.py --first-seed 100`, seeds not used to choose anything, 48 windows a row;
answered / median cm/s / wrong of those answered), on the code as shipped:

| case | floor | tracker | what the board hears |
|---|---|---|---|
| sun | tiles | 50 % / 40.53 / 100 % | 100 % / 0.07 / 0 % |
| sun | grain | 42 % / 39.90 / 100 % | 100 % / 0.07 / 0 % |
| steep waves | grain | 44 % / 39.85 / 100 % | 100 % / 0.09 / 0 % |
| camera noise 10 grey levels | grain | 42 % / 39.85 / 100 % | 100 % / 0.15 / 0 % |
| turning at 30 deg/s | grain | 35 % / 42.07 / 100 % | 100 % / 0.07 / 0 % |
| grain below the noise | tiles | 33 % / 39.69 / 100 % | 94 % / 0.24 / 0 % |
| grain below the noise | grain | 42 % / 39.45 / 100 % | 71 % / 0.23 / 0 % |
| the same behind a fixed pattern | tiles | 33 % / 39.04 / 100 % | 83 % / 0.28 / 0 % |
| the same behind a fixed pattern | grain | 46 % / 39.50 / 100 % | 56 % / 0.32 / 0 % |
| no sun | both | 100 % / 0.03 / 0 % | 100 % / 0.03 / 0 % |
| no sun, dim and noisy | grain | 96 % / 0.36 / 0 % | 100 % / 0.38 / 0 % |
| no sun, faint behind a fixed pattern | grain | 92 % / 0.36 / 14 % | 100 % / 0.25 / 4 % |

All 22 rows with sun had no wrong answer, and none without sun was answered less often than by the tracker. **The bar is
met, except where there is no floor at all**, only a camera's fixed pattern: 8 to 67 % answered and nearly all of it wrong.

**Where even that cannot read** (`flow/light_witness.py`): an earlier picture is carried along by what the tracker says and
compared with the new one. In even light 1 to 2 % of the mean brightness is left over, in moving light 14 % and more; the
line is `LEFT_OVER` 0.10. Real clips leave 5 to 30 % while the tracker is right, so there six patches of 40 px must still match
and move as one body. Over less than `BENT_S` 0.35 s light has not bent, and 71 of 97 false answers passed; over 0.4 s,
6 of 98. With and without it, sun, 48 windows each, wrong answers sent:

| grain, of the usual | tiles, without | tiles, with | grain, without | grain, with |
|---|---|---|---|---|
| 0.35 behind a fixed pattern | 0 | 0 | 3 | 0 |
| 0.2 | 16 | 0 | 12 | 2 |
| 0.1 | 19 | 2 | 13 | 2 |
| 0.2, camera noise 8 | 16 | 0 | 8 | 1 |

**Real light** (`--clips`, 60 starts, whole runs of 0.53 s with a SIFT truth). octagon_1: the tracker is over 3 px off in 4 of
9; its samples the pictures bear out, in 1 of 5; the whole picture, in none of 4; together, in 2 of 8. bin+oct_1, with the
old vote: 4 of 12, 1 of 3, 1 of 6 and 3 of 9. Few runs, and a small gain.

**The other constants.** A fixed pattern's answer reaches `PATTERN_PX` 4 now that the peak is wider: at 2, two of 24 were wrong,
at 4 and 6 none. The band's quarters must fit within 0.5 px: true answers on the faintest floor fit within 0.24 nine times in
ten, and light it was fooled by in a test, 0.75.

**Tried and wrong:** that JPEG hides the faint floor. With no JPEG at all the old vote read none of it either.

**Rehearsed** (`rehearse_run.sh bottom_track --sun 0.05 --drift 0.04 0.0`, 13 legs, the whole host against the stand-in board):
every leg measured within 3.2 cm of the tape, all 13 holds and 3 closures within their bars, arrivals 12 of 13. The miss is the
last short arc on a clock: 3.5 cm off, bar 2.5.

**Cost** on the dev PC, with other work running: 0.5 ms a frame, and 2 ms a check in even light, 12 in sun. Kutum's is **not measured**.

**Not shown:** water, or a sunlit pool with a still hull (arati-4ch.6). **Falsified by** a hull held still in a sunlit pool that
reads more than 1 cm/s.

---

## 159. A FLARE FOUND FROM 4 M BY ITS LENGTH, WHERE A MODEL NEEDS 0.9 M (2026-12-24)

**Question.** A SAUVC flare is 16 mm wide, 3 px at 3 m, and a model's box needs about 10. Can it be found and named from 3 m?
**Bar**, set first: found and named right in 90 % of pictures at 3 m, its range within 10 % at the median, and a white pole
called a flare in at most 20 %.

**Method.** `detection/poles.py` adds up, along near-upright lines, how much darker each strip is in blue or in green than the
water on both its sides. `tools/studies/flare_reach.py` draws a flare (16 mm by 0.8 m) into 24 real pool pictures (RoboSub 2025
slalom footage) and scores what comes back. "Murky" is twice the fade.

| away | red, clear / murky | yellow | blue | range read over true, median |
|---|---|---|---|---|
| 1.0 m | 100 / 100 % | 100 / 100 % | 100 / 100 % | 1.01 |
| 2.0 m | 100 / 100 % | 100 / 100 % | 100 / 100 % | 1.00 |
| 3.0 m | 100 / 100 % | 100 / 100 % | 100 / 100 % | 1.00 |
| 4.0 m | 100 / 100 % | 100 / 87 % | 96 / 100 % | 1.00 |
| 5.0 m | 96 / 80 % | 92 / 8 % | 92 / 84 % | 1.01 |

(found and named right, of all pictures). One range in twenty reads 20 to 45 % short between 2.5 and 4 m, where another pole of the
footage stands in line. Other finds: 1 in 25 pictures. A white pole is called a flare in 8 %, red in 100 %.

**On real poles** (11 hand-marked frames, 24 red and 42 white, 25 mm pipe): all 24 red found and named. Of the white, 21
were found and one, in shade, was called yellow.

**The colours.** Named by the ratio of missing green to missing blue: drawn yellow 0.4, red 1.0 to 1.1, blue 1.9, and real red 0.62
to 1.30; drawn yellow reaches 0.54 and drawn blue comes down to 1.59, so the lines are 0.58 and 1.5. White never lacked over 0.11
of the water's blue or green, so 0.15 is plainly paint; under it, paint must lack 0.4 of the red it gains.

**Cost:** 84 ms a picture on one core of the busy dev PC, 277 before white was left out. Kutum's is **not measured**. It
runs only while a flare is among the classes asked for (`find_flares`).

**Looking to the sides.** The forward lens sees 29 degrees to a side, so once one pole is touched the next can stand outside the
picture, and swimming on makes that worse. `Ahead(look_deg=40)` looks both ways before every metre.

| rehearsed, 3 cm/s across, seen from 4 m, one look every 0.15 s | hit | cm off the bow's middle |
|---|---|---|
| poles 1.0 m to either side, straight ahead only | red, blue; yellow never seen | 4.4, 3.4 |
| the same, looking to the sides | 3 of 3 | 4.9, 2.2, 6.9 |
| the whole run: gate, flares up to 1.4 m to the side, drum | 3 of 3, released 2.0 cm from the drum's middle | 1.1, 3.3, 0.4 |

The whole run took 356 s. Its leg grader says FAIL: 12 measured legs were cut short by pictures arriving late on a busy PC, and
the mission flew on from each. Section 155 saw nothing past about 0.4 m to the side.

**Not shown.** Water, Kutum, or a real flare: the paints of yellow and blue, and how water fades them, are assumed, and the naming
lines were set on them. **Falsified by** a real flare in a pool, 3 m off in clear water, that is not named within a few pictures.

## 160. BIG PLAIN TILES, READ BY THEIR JOINTS, AND A TURN THAT BENDS THE PICTURE (2026-12-24)

**Replaced on 2026-12-24 by section 164:** the speed read from the joints. They still tell the tiles' spacing, and the bend of a turn stands.

**Question.** The simulator's arena, fitted to real frames of the SAUVC finals pool, has plain 27 cm tiles with dark joints. There
the board lost its speed for up to 0.7 s and dropped every measured leg. **Bar**, set first: a speed for at least 85 % of the time
at every height and light, at most 5 % of the readings wrong by more than 2 cm/s, on floors not used to choose anything.

**Two causes.** Low over big tiles there are few corners: the tracker had none at 0.62 m, and the whole picture reads its quarters
apart, and a quarter with one joint says nothing along it. And every answer carried a share of the hull's rocking.

**The bend.** Pitch and roll move the picture's edges further than its middle, by (1 + x^2) for a place x focal lengths out.
One shift fitted to all the points takes the extra for travel. `flow_math.unbend` takes it out of the points first. For a camera
that only tilts, with this lens and drawn points, the gain Arati's own fit needs:

| | roll | pitch |
|---|---|---|
| air, as it was | -1.047 | -1.030 |
| water, as it was | -1.039 | -1.018 |
| air or water, bend out | -0.999 | -0.999 |
| `flow_derot_calibrate.py` as it was (median of raw points, air), a perfect mount | -1.088 +- 0.015 | -1.023 +- 0.004 |
| the rig, section 107 | -1.102 | -1.024 |

So the rig's fit was not the mount's: the tool read its own bias. What ships is **gain -1.000 on both axes**. The tool now takes the
bend out too. The sign is still the mount's and still unconfirmed on the hull (po7.13).

**The joints** (`flow/joints.py`). Thin dark lines, all of them together, give one shift, turn and scale. Sunlight on a floor is
bright and broad and is not seen. It answers only when the lines run two ways square to each other, the places **both** pictures
share hold both directions, and the floor does not look the same a step away.

**Drawn floors** (`Compasless/arati_sim`, `tools/score_floor.py --first 100 --rock 3`; places never used to choose, the node's own
code from picture to shift, gyro noise 0.002 rad/s, 0 to 0.3 m/s, 12 s a row; time with a speed / median cm/s / wrong):

| light | above the floor | before | after |
|---|---|---|---|
| overcast, as filmed at the finals | 1.42 m | 81 % / 1.28 / 33 % | 88 % / 0.10 / 0 % |
| | 1.02 m | 44 % / 1.32 / 38 % | 100 % / 0.10 / 0 % |
| | 0.62 m | 7 % / 1.09 / 0 % | 92 % / 0.07 / 0 % |
| the same water in sun | 1.42 m | 47 % / 2.03 / 51 % | 88 % / 0.25 / 4 % |
| | 1.02 m | 45 % / 1.30 / 36 % | 100 % / 0.17 / 0 % |
| | 0.62 m | 6 % / 0.95 / 0 % | 92 % / 0.16 / 0 % |
| under a roof | 1.42 m | 94 % / 1.41 / 28 % | 96 % / 0.10 / 0 % |
| | 1.02 m | 51 % / 1.18 / 22 % | 99 % / 0.10 / 0 % |
| | 0.62 m | 8 % / 0.60 / 0 % | 92 % / 0.07 / 0 % |

**The bar is met.** Height, lens and gyro time are exact there; on the vehicle each adds its own error.

**The constants**, chosen on 54 other films. A joint wider than `JOINT_M` 1 cm is not seen, and one is allowed 5 px at least: at 11 px sunlight
was taken for lines at 1.02 m and it never answered, at 5 px 95 %. With `HELD` 0.02, judged on one picture, it read 10 cm/s
wrong at a lane line while matching at 0.96: the only joint across had left the view. Judged on what both share, at 0.1, none was.
`MATCH` 0.6 let nothing false through in the traps below.

**Traps** (the floors of section 154 and 158: sun, steep waves, noise, turning, a fixed pattern, on grain and on small tiles): silent on
all with moving light, and right (0.05 cm/s) on small tiles in shade. A 25 mm mosaic was read one repeat off in 17 %; `REPEAT` refuses it.

**Cost** on the dev PC: 6 ms a frame while it runs, and it rests while the tracker is borne out. Kutum's is **not measured**.

**Not shown:** water. **Falsified by** a taped 2 m slide over a tiled pool floor that reads more than 4 cm off, or a rocking hull, held in
place, that reads more than 1 cm/s.

## 161. THE HEIGHT FROM TWO OR THREE JOINTS, HELD THROUGH SUNLIGHT AND CHECKED AGAINST THE POOL (2026-12-24)

**Question.** Every speed and distance of the downward camera is multiplied by the height above the floor. The tile grating
(`flow/tile_grating.py`) needs many tiles in view and read 0 of 198 pictures of SAUVC-size tiles. The height then came from the
typed pool depth, and over a course 1.27 to 2.01 m deep its sigma was so wide that the board gave up all three measured legs
("distance unsure, known to 50 mm") while the speed itself was 0.4 to 1.1 cm/s off. **Bar:** nothing read more than 10 % off.

`flow/tile_pitch.py` reads the spacing of the joints themselves, from two in view. A place hidden by a lane line is "not seen", not
"no joint", so a joint under one does not double the height. Bricks are read by the joints that run unbroken, so **`tile_m` is the
distance between those**. On the films of section 160: 93 % of the pictures read, 0.4 % off at the middle, 1.2 % at 95 of 100, none over 10 %.
`TILE_SIGMA_FRAC` 0.02 is that with the tape's own error.

Between reads the depth sensor carries the height (`TILES_KEPT_S` 10 s, the floor allowed to fall away at 2 cm/s). A height
that puts the floor more than `POOL_ROOM_M` 0.2 m outside the course's own depths is refused and said once: creases and mosaics have a
spacing of their own. **Cost** 10 ms a read on the dev PC, twice a second; Kutum's is not measured.

**Not solved:** a floor with no tiles and no typed depth. A dive measures that one (section 140) where the tracker can hold on to it.
**Falsified by** a taped height in water more than 3 % from the one read.

## 162. A SPEED IS NEVER A TILE OFF: TWO PICTURES CLOSE TOGETHER SAY WHICH TILE IT WAS (2026-12-24)

**Replaced on 2026-12-24 by section 164:** the check on two close pictures.

**Question.** Over 25 mm mosaic the tracker locked on whole tiles off: errors of exactly 25, 50, 75 and 100 mm a window. A wrong
speed is worse than none. **Bar**, set first: 0 % wrong by more than 2 cm/s, and no floor of section 160 loses answers.

`flow/same_tile.py`: a speed is taken when it is within `CLOSE_MS` 0.10 m/s of the last sure one, under half of what a 25 mm tile makes
of it (0.21 m/s). Any other is checked on two pictures 6 to 36 ms apart, between which the hull cannot pass half a tile. With no such pair, the
floor must not repeat (`REPEATS` 0.55: mosaic 0.63 and up, sunlit grain 0.21). It needs the camera's own rate, not a floor's size.

Drawn floors at 120 pictures a second, 2 degrees of rocking, 0 to 0.3 m/s (time with a speed / median cm/s / wrong; main, then this):

| floor | light, height | before | after |
|---|---|---|---|
| 25 mm mosaic | overcast, 1.42 m | 71 % / 1.19 / 19 % | 79 % / 0.18 / 0 % |
| | overcast, 0.92 m | 67 % / 0.49 / 9 % | 63 % / 0.23 / 0 % |
| | sun, 1.42 m | 28 % / 0.67 / 17 % | 28 % / 0.79 / 0 % |
| | sun, 0.92 m | 35 % / 0.62 / 23 % | 26 % / 0.31 / 0 % |
| bricks | overcast, 1.42 m | 99 % / 1.12 / 18 % | 99 % / 0.73 / 0 % |
| | overcast, 0.92 m | 28 % / 0.80 / 25 % | 100 % / 0.11 / 0 % |
| | sun, 1.42 m | 52 % / 1.13 / 5 % | 52 % / 0.61 / 0 % |
| | sun, 0.92 m | 26 % / 1.19 / 27 % | 26 % / 0.66 / 25 % |

**The bar is met but for the last row**: three of twelve readings there, 2.2 to 3.2 cm/s off, not a tile. The floors of section 160 kept
their answers. At 30 pictures a second bricks go silent from 1.42 m, so the downward camera must run at its own rate.

## 163. A DARK SHEET ON THE FLOOR, READ BY ITS CREASES, AND A CROSSING THAT GREW (2026-12-24)

**Replaced on 2026-12-24 by section 164:** the speed read from creases.

**Question.** A SAUVC team reports that a black or coloured sheet is sometimes laid over the tiles. Over one the board had no speed at all.
**Bar:** a speed for half the time in shade, at most 5 % wrong.

**Creases** are thin lines *lighter* than the sheet, so a second `Joints` takes those, when the first has hold of none. `LIGHTER` 0.015: they stand
out by 0.05 to 0.1. Same gates: two ways square to each other, and like itself after the fit.

**The defect it uncovered was in section 160's reader.** Readings were up to 11 px wrong at a match of 0.95. One crossing of two lines looks the
same when it grows round itself, so the fit traded growth for a shift. The depth sensor knows the growth (0.003 a window, from 2 cm/s of
sinking) and the gyro the turn (0.001 rad), and the fit is now told both. A drawn crossing, 90 of 100 readings: 5.9 px off before, 0.7 after.
The claimed error counts what is left. `NOISE` 0.03 and not the 0.01 left after a fit, because neighbouring pixels are off together.

| floor | light, height | before | after |
|---|---|---|---|
| black sheet | overcast, 1.42 m | 6 % / 0.71 / 0 % | 100 % / 0.16 / 0 % |
| | overcast, 0.92 m | 0 % | 87 % / 0.28 / 2 % |
| blue sheet | overcast, 1.42 m | 0 % | 100 % / 0.21 / 0 % |
| | overcast, 0.92 m | 0 % | 100 % / 0.27 / 0 % |
| either | sun | 0 % | 0 % |

**The bar is met in shade and missed in sun**, where moving light on a dark sheet is far stronger than any crease. There the board carries the leg
on its own model for 3 s. The sheet and its creases are drawn from a description, **not from a picture of one**.

**Flown on the simulated board** (Hengla itself, off the tiles and over the sheet's edge): 2.00 m forward and 0.59 of 0.60 m left completed, the speed's
scale 1.002 and 0.986, its error 0.3 cm/s ahead and 1.0 to the side. The third leg ended when a reversing thruster was slow to start and the
hull turned more than 10 degrees; `swim` asks again for the rest.

---

## 164. Speed and height over any floor, in any light (2026-12-24)

**Why.** The bottom camera's path had grown a reader for tiles, one for joints, one for creases and a judge between them, and the SAUVC floor may be
covered, dark or in moving sun. One reader now does it from whatever the floor has on it (`flow/still_floor.py`), and one measures the height while
the hull dives (`flow/dive_depth.py`). Neither knows what a tile is.

**Speed.** Sunlight on a floor forgets itself in about 25 ms; the floor does not. So pictures are compared only in pairs at least 40 ms apart
(`APART_S`), up to 0.16 s, over every speed the hull could have. The young and the old pairs must both agree: a peak that keeps under 0.6 of itself
(`KEEPS`) is light and is refused.

**When a speed is told.** If the hull could have come to it from the last one told (1.2 m/s2, `REACH`, and 0.03 m/s, `SPARE`) a doubt under 0.92
(`HELD`) is enough. Otherwise it takes 0.85 (`SURE`) twice running (`AGREE`). It is never told when the best rival has no twin on the other side
(`ALONE`, 0.55): the rivals of a repeating floor come in pairs, light's do not.

| what it was run on | told | wrong by more than its claim allows | error |
|---|---|---|---|
| 128 drawn films of hard light: weak marks | 39 to 57 % | 0 | |
| the same: fine mosaic, no sun | 72 to 77 % (38 to 67 % before the rule) | 0 | |
| the same: sun on mosaic, sun on tiles | 83 to 85 % | 0 | |
| real sea floor (AQUALOC harbour, `tools/studies/still_floor_on_aqualoc.py`), 2522 readings | | | 0.84 cm/s median, 2.89 at the 95th, scale 0.982 |
| six recorded simulator flights | 95 to 99 % | | longest silence 0.28 to 0.42 s |
| tilted up to 30 degrees and swinging 10 more | | | 0.10 cm/s median, 0.56 worst |

`REACH` alone raised the wrong answers on faint grain from 7 to 19; `ALONE` and `AGREE` took them to 0. The constants were chosen on half the films
and the other half gave 0 too.

**On real pools** (`tools/studies/still_floor_on_pools.py`, the library's films from above, four cuts of 8 s each). No gyro was logged and nothing was
taped, so the judge is a second look: features matched between pictures 0.35 and 0.8 s apart, which must agree by way of a third. Errors are for a floor
1 m below.

| film | told | judged | error, median and 95th (cm/s) | scale |
|---|---|---|---|---|
| final run, bin | 85 % | 139 | 0.30, 0.82 | 0.957 |
| final run, octagon | 90 % | 135 | 0.50, 2.29 | 1.022 |
| July practice, soft white tiles | 97 % | 204 | 0.29, 0.96 | 0.999 |
| blue mosaic | 69 % | 98 | 0.77, 2.94 (13.3 at worst) | 0.967 |
| bin clip | 96 % | 261 | 0.14, 0.53 | 0.982 |
| RoboSub 2026 | 90 % | 177 | 0.32, 1.01 | 0.944 |
| RoboSub, evening sun | 93 % | 36 | 0.33, 0.64 | 1.030 |
| RoboSub, noon sun, four films | 8 to 78 % | 31 | 0.67 to 1.68, 2.2 at worst | |

The judge notices a reader made 10 % too fast (0.982 becomes 1.080). In noon sun the judge itself finds few pairs, so those four rows say little about
the error and only that the reader is silent more than it speaks on one of them. These cameras gave about 30 pictures a second, the vehicle's gives 210.

**Known wrong, at 30 pictures a second:** one-way waves over faint grain fooled it in 1 drawn film of 3 looked at closely (42 cm/s off, twice). At the vehicle's
rate none of the 128 did.

**Known wrong:** marks fixed to the camera (dirt on the lens, the housing's edge) with nothing else in the picture read as a hull at rest, about 20 cm/s
off and sure of it. A blank picture is refused (`BLANK`).

**Height.** Every picture of a dive is laid over those from other depths, for 16 heights at once; the height that fits is the floor's. The error is
how far the answer moves with a fifth of the dive left out, and a height with more than 10 % (`DIVE_SIGMA_FRAC`) is not used.

| what it was run on | height |
|---|---|
| ten recorded simulator dives | within 2 %, claimed 0.07 to 0.11 m |
| drawn floors, three draws each | never off by more than 3 of its own sigma |
| real sea floor, uneven by 4 to 19 % | -1.5 to +18.8 %, claimed 4 to 10 %, about 8 % high on average |

Detail up to 0.48 cycles a pixel is used (`BAND`). At 0.35 the finest mosaic lost its own detail and the answer was 2.5 m, and sure. About 100 ms a
picture on the laptop, off the reader's thread; **not timed on Kutum**.

**Flown on the simulated board** (Hengla itself, Arati's whole graph, the pool's own truth beside it; `arati_sim/tools/score_flight.py`):

| floor | 2 m ahead | 0.6 m left | 0.6 m right | speeds, scale at rest / moving |
|---|---|---|---|---|
| mosaic | 1.981 | 0.794 | 0.577 | 0.975 / 0.990 |
| black sheet | 1.964 | 0.519 | 0.565 | 0.970 / 1.002 |
| finals arena in hard sun, `POS_HOLD` first | 1.976 | 0.547 | 0.591 | 0.949 / 1.003 |

All nine legs completed. The 0.794 is not the camera's, which said 0.61: the hull drifted while the verb waited in `DEPTH_HOLD`, before the leg began. The
other eight are within 8.1 cm. **Realism:** the water, light and hull are fitted to footage and logs, and nothing here has been in water.

## 165. The floor's speed beside a working detector: late, so the hull drifted (2026-12-24)

`POS_HOLD` and measured legs run on the downward camera's speed, and the manager sends the board none older than 0.3 s. With the forward
detector at work the speeds were 0.42 s old, because pictures waited in a queue that stood full. Taking a picture in costs 2.5 ms and
computing a speed from the last few 21 ms, on Homie's core (`FlowStillMixin._still_work`), and the speed was computed on time while pictures
waited. **Now the pictures go first**: a speed is computed when no other picture waits, or after `LONGEST_S` = 0.24 s, and a picture more than
`LATE_S` = 0.12 s older than the newest is passed over.

Bar, written before the runs: with the detector working, the speeds are younger than 0.3 s at 95 of 100 and the hull keeps to what it keeps
to with the detector resting. The same hold in the simulator (1 m deep, the finals arena), its own truth for the hull:

| | detector | speeds sent | age, middle / 95 of 100 | detections | hull stayed within |
|---|---|---|---|---|---|
| before | resting | 13.8/s | 139 / 163 ms | | 5 x 6 cm |
| before | working | 0.1/s | | 15.3/s | 27 x 47 cm in 13 s, "POS_HOLD lost flow" |
| pictures first, one process | working | 5.8/s | 205 / 296 ms | 12.9/s | 4 x 8 cm in 13 s |
| pictures first, a process for each camera | working | 8.0/s | 184 / 231 ms | 22.1/s | 6 x 10 cm in 28 s |

**So `split:=auto`:** the bottom camera has a process of its own while it does not detect. It never opens the chip then, and the forward
process opens it directly, so section 86's 6 ms a picture is not paid. With both cameras detecting it is one process as before.

A split alone cured nothing (388 ms, 2.6/s). The same lateness is why the board refused measured legs after a dive ("last sample 341 ms old").
With this, all 6 legs of the next gate mission were flown as measured legs, the longest 3.72 m by the truth and 3.64 by the camera.

**Not measured on Kutum**, whose cores are slower: `passed=` in the `[FLOW ]` line counts the pictures passed over there.


## 166. Detectors judged in pools they never saw (2026-12-25)

**The exam** (`training/judge.py`): up to 250 pictures from each of six real sources, five with props and our own films of empty water. No set may be
trained on a picture that looks like one of them (`pack.py`, by fingerprint). A box counts when it overlaps the label by half; a miss of a class a set
never marked is not counted. AP is the mean over the pools; false boxes are counted a picture at a score of 0.25.

**Bar, fixed before any new training:** the best model any team has published, `best_conti` of
[NCTU-AUV](https://github.com/NCTU-AUV/SAUVC-Autonomy). Ours must beat its AP with under 0.30 false boxes a picture.

| model | trained on | AP | false a picture |
|---|---|---|---|
| NCTU `best_conti`, YOLOv8s | theirs | **0.611** | 0.81 |
| OpenMantaClaus generalist, 256 px | theirs | 0.432 | 0.27 |
| `three_sources`, YOLOv8n | three sets | 0.578 | 0.32 |
| `v8n_v1`, YOLOv8n | the first pack | 0.588 | 0.60 |

`v8n_v1` read mAP50 **0.896** on the pictures it was watched with while training, and 0.588 here. **A run's own curve is not evidence.** It also
called 1.47 flares a picture in empty water: a set of props and no empty water teaches that something is always there.

**A label drawn as an outline was read as a box somewhere else** (`BUGS.md` B-211), in 5 862 pictures of the split every earlier held-out number
came from. 0.764, 0.882, 0.872, 0.879 and the family comparison made on it are void.

**A wider input alone gives nothing.** `v8n_v1` on 200 pictures of a real pool at 1080p it never saw (`narwhal`), at 640 / 832 / 960 px: gate AP
0.61 / 0.55 / 0.53, flare 0.75 / 0.72 / 0.72, drum 0.83 / 0.79 / 0.77. It would have to be trained at that width.

**The colour reader** (`training/hue.py`, 370 kB), on 1 555 props of a pool it never saw, single looks, three trainings each:

| looks put in other water and light | right |
|---|---|
| none | 0.924, 0.906, 0.909 |
| half | 0.894, 0.907, 0.916 |
| all | 0.885, 0.882, 0.880 |

With crops of a few sets the same reader read 0.886. More real pools helped; recolouring every look hurt, and recolouring half
cannot be told from none. The setting was chosen on this same pool, so 0.913 is a little kind. The shipped reader is seed 0, the default, not the best of three. On the vehicle it answers from the mean of a prop's last
looks (`detection/named.py`), which these single looks do not show.

**The pole reader on real water** (`detection/flares.py`), 120 pictures each, flares only: alone it calls **1.61** false flares a picture in empty
water, 0.18 in `narwhal`, 1.12 in `orca`. Beside `v8n_v1` it raises found from 69 to 79 % in `narwhal` and lowers AP from 0.75 to 0.64.
Until then it had been judged on simulator pictures only (bead `arati-qzen`).

**Packing**: near-copies are found by 32-byte fingerprints compared in OpenCV's Hamming matcher, 1.2 ms against 60 000 kept pictures where numpy
took 51 ms. 72 699 pictures in 7.5 minutes.

**The chip without a chip** (`training/chip.py`): the exam run in the Hailo compiler's emulator. `three_v8n` in float reads AP 0.561 with 0.36 false at 60
pictures a source. **Its 8-bit model after fine-tuning found nothing at all**: every output zero. The compiler had said it was done. So fine-tuning is now
off unless asked for (`hailo_compile.py --finetune`).

Without it, on the same pictures: **AP 0.561 in float, 0.496 in 8 bits**, false boxes 0.36 and 0.29 a picture. The loss is where scores were already low
(`practice_2026`: gate 0.57 to 0.20); in the two pools it knows best nothing is lost.

## 167. Where the map of the run says a prop stands, against where it stood (2026-12-25)

Simulated board, water and pictures; the boxes are what the forward detector (`sauvc_pools`) really found in seven full runs on two arenas, replayed
through `arati_control/around.py` from where the hull truly was. Tool: `arati_sim/tools/score_map.py FLIGHT:DRAW ...`. 22 000 looks.

**What was wrong.** In some views a flare's box ends above the pole's foot, so its height reads the range 1.1 to 1.4 times too long, picture after
picture. Teams label flares with and without the foot, so a detector trained on their pictures will always do this now and then. The map took every
picture as a new proof: three seconds of standing still outvoted everything seen later. It said 5 cm and was right to twice that for 16 % of the
looks nearer than 1.6 m.

| median / nine in ten, metres | flare < 1.6 m | 1.6-3 m | 3-5 m | 5-9 m | gate < 3 m | 3-9 m | sum of the nine in ten |
|---|---|---|---|---|---|---|---|
| every picture a proof (before) | 0.46 / 0.84 | 0.08 / 1.69 | 0.51 / 1.85 | 0.43 / 1.61 | 0.12 / 0.14 | 0.28 / 0.47 | 6.60 |
| one share read long solved for, free to 15 %, every new 10 cm a proof | 0.15 / 0.86 | 0.70 / 1.43 | 1.30 / 2.11 | 0.90 / 2.17 | 0.04 / 0.10 | 0.17 / 0.47 | 7.14 |
| **the same, held to 5 %, a picture at most a tenth of a proof (shipped)** | 0.17 / 0.40 | 0.16 / 0.52 | 0.50 / 0.99 | 0.32 / 1.13 | 0.04 / 0.08 | 0.13 / 0.43 | **3.55** |

The rule was written before the sweep: the least sum of the nine-in-ten errors, with no more looks at another thing of that name than before (303; it is
308). The twelve settings of the last sweep all lie between 3.55 and 4.43, so it does not hang on one of them. `SCALE_SD` 0.05, `RANGE_SD` 0.05,
`LEARN_M` 12, `STEP_M` 0.1, `STILL` 0.03, `ONE` 0.1.

**A run it was not chosen on** (full run on draw 1, 3 706 looks, none at another thing of that name), median metres off at 1.6-3 m: gate 0.05, blue 0.15,
yellow 0.21, red 0.39. It said 0.07 to 0.11, so it is still too sure of flares: true to twice what it says for 52, 6 and 0 % of those looks. All three
were touched.

**What it does not do.** Nearer than 1.6 m the map still says 0.07 m of a red flare and is 0.2 off. The settings were chosen on the seven runs of the table. The
detector is the simulator's; a real one errs in its own way.


## 168. The floor read off the tiles is kept by the way covered (2026-12-25)

Full run on arena 2, simulated board. A lane line hid the second joint of the tiles for 25 s. The floor's depth, read off the tiles, was dropped after 10 s
by the clock and aged at 2 cm/s, so the doubt went back to the pool's whole 1.28 to 2.0 m: the speeds told to the board claimed 0.7 of themselves as error where 0.07
is usual, and the board ended nine legs "distance unsure, known to 50 mm". A floor does not change while the hull stands over it. Its doubt now grows by 2 cm for each metre
swum (`SLOPE_SIGMA` 0.02, the steepest pool of section 164), and it is dropped when that passes a third of the height (`TILES_WORTH_FRAC` 0.33). `test_tile_pitch.py`.

## 169. One thing on one line of sight is one place (2026-12-25)

17 full runs on three arenas, simulated board and pictures, 82 057 looks replayed through the map (`arati_sim/tools/score_map.py`).

**What was wrong.** On arena 3 the map held the blue flare as two places on one line of sight, and pictures matched the one and the other in turn. The range told to the board
jumped by 0.3 to 0.8 m, and the hull swam in to 3.0 m, out to 3.5, in to 2.95, out to 3.9. Its own way was right to 1 cm/s all the while: the to and fro was the map's.
Then the push used the wrong place (3.0 m read, 3.8 true) and ended 0.46 m short of the flare.

| | before | after |
|---|---|---|
| range told jumps by over 0.3 m: blue, red, yellow flare | 8.8, 3.0, 5.9 % | 4.7, 2.2, 3.0 % |
| one flare held as two places | 24.0, 22.9, 32.2 % | 6.1, 27.0, 21.0 % |
| the nine-in-ten errors of all kinds and distances, summed | 13.91 m | 13.81 m |

The places are no nearer the truth, to a hundredth; what went is the jumping. `SAME_LINE` 1.45: of 1.25, 1.45, 1.65 and 2.0 the least summed error (14.11, **13.79**, 15.02, 15.21 m, before `BESIDE`), and the flares'
jumps fall from 4.1 to 1.0 % along them. Two flares seen side by side in one picture
(`BESIDE` 0.05 rad) are never made one. **Tried and worse:** trusting far looks less (17.1 and 26.0 m), and widening the line by each place's own doubt (15.1 and 16.1 m).
Between 1.6 and 3 m the median miss of a blue flare grew from 0.14 to 0.25 m. Red is still held as two places, a little more than before.

**A push that ends in front of the flare** is seen now. Of 37 touches flown, 31 landed, and after none of those did a flare stand from top to bottom of the picture; after four of the six misses it did
(0.11, 0.23, 0.46 and 3.0 m short; the other two were swum past). `touch` looks, and goes straight on 0.5 m at a time, three times at most. The first rule wanted the pole within 15 degrees of the middle and
turned to it. It let the 0.11 m one go (arena 2, 55 points; 75 flown again with the wider look, which that time was not needed): so near, 6 cm to the left is 27 degrees aside, and a turn that wide takes the bow past the pole.

## 170. How a measured leg starts and ends (2026-12-25)

Legs of 2 and 5 m, ahead and back, three of each at each speed, simulated board (srot #270) in the arena's swell.

| m/s | | ended | 2 m, s | 5 m, s | off along, mean and worst, cm | aside, worst, cm |
|---|---|---|---|---|---|---|
| 0.2 | before | 12 of 12 | 15.0 | 31.2 | worst 7 | 35 |
| 0.4 | before | 12 of 12 | 13.3 | 20.9 | worst 13 | 22 |
| 0.5 | before | 10 of 12 | 12.6 | 18.8 | worst 34 | 29 |
| 0.4 | sets off gently | 11 of 12 | 13.7 | 20.6 | 2.3, 6 | 20 |
| 0.5 | sets off gently | 12 of 12 | 14.1 | 19.9 | 2.2, 4 | 20 |
| **0.4** | **and ends in a swell** | **12 of 12** | **11.1** | **19.1** | **3.7, 8** | **24** |

**The start.** The floor reader tells a speed from half a second of pictures of one steady glide. Pulling away at 0, 0.15 and 0.30 m/s2 it answered 99, 100 and 98 % of the time, at 0.45 half of it
(48 starts each); the board pulled at 0.74. Now 0.25 is asked for ahead.
**The end.** 1 cm and 3 cm/s held for 0.4 s is luck in a swell: a 2 m leg was 97 % done after 6 s and over after 9 to 23. What is asked eases by 2 cm and 3 cm/s a second once the hull has been there.
Seconds are of the whole command, about 2 of them spent beside the leg. The easing gives away 1 to 2 cm along the way. **What it does not touch: the miss aside**, up to a quarter of a metre
over 5 m at every speed, which comes with a turn of 1 to 3 degrees that the board's heading does not show.

**The leg's speed in a mission is 0.4 m/s** (`swim.SPEED_MPS`, was 0.2): the fastest that stops inside the 0.35 m `KeepClear` leaves beside a thing (0.32 m at 0.25 m/s2), and no worse aside than 0.2 was. The verb's own default stays 0.2.

## 171. Through a gate and into a pole in one move of the board's (2026-12-25)

Simulated: Hengla itself on a hull fitted to the pool logs, 3 and 6 cm/s of swell, made-up sightings with the errors of the real detector's (`arati_sim/tools/fly_fast.py`).
24 flights a row, at 0.4 m/s. `SROT_MOVE` type 11 with a stop below zero, firmware revision 29.

| | reached | off its middle, median and worst | seconds | sideways shake, cm/s |
|---|---|---|---|---|
| gate, 3 to 8 m off and up to 1.8 aside | 24 of 24 | 4, 20 cm (a post leaves 59) | 18.6 | 0.9 |
| the same with the orange flare on the way | 24 of 24, touched 0 | 5, 14 cm; 61 cm from the flare at the nearest, middle to middle | 24.5 | 1.1 |
| flare, 2 to 5 m off, near ahead | 24 of 24, felt 24 | 2, 7 cm | 9.4 | 1.2 |
| flare, seen and then turned away from by 50 to 170 degrees | 24 of 24, felt 24 | 2, 9 cm | 12.9 | 1.2 |

**One way, and not two.** Each axis of a leg had its own speed limit, along axes fixed where it began. To a thing far off that heading both ran at it: the hull left at 45 degrees and slid past.
As it was, the last row read 22 of 24, felt 14, 8 and 15 cm off, 2.5 cm/s of shake, and sideways at 0.50 m/s; now 0.13. The way is one vector now, and each gain acts along the hull's own axis.
**Bow first.** Flown off sideways while the bow still came round, no picture of the floor gave a speed for a second and the move was lost, in three of six full runs. It stands until the thing is within
57 degrees of the bow, and swims freely from 20. A turn twice as fast saved 1.0 s of 12.9 and shook the hull a third more: not taken.
**A gate too near to be seen whole** (2.7 m) is gone on to: given up at 25 cm of doubt, 22 of 24 passed; at `LOST_PAST` 0.4 m, 24.
**`touched`** is 0.1 m/s lost within 0.2 s at the thing. A stiff pole is felt 24 of 24 times, one that topples at 5 N never, and with no pole there 0 of 24. In the pool logs so sharp a loss comes 99 times in 878 s
by itself, so it is only listened for at the thing, and it never decides whether a flare was gone into.
**`MOT_KEEP_TURN`** 0.04: the lateral and vertical pairs keep turning through zero. Roll on the spot from 1.46 to 0.35 degrees, pitch to a third.

**Turns are slower than asked.** 45 degrees a second asked gave 28 to 36 in water (17 turns of 90, 2026-12-15 and 18) and 27.6 in the simulator; 20 gave 12.3. A search asks for 30 and so turns at about 18.

Full runs of `sauvc_full` with the simulator's pictures are in section 172.

## 172. The finals mission on three arenas (2026-12-25)

`sauvc_full` in the simulator: Hengla itself, the pictures drawn, the detector run on them, the floor's speed read off the bottom camera. A flare is 20 points, the gate 15, all three in the
order drawn 60 more. The mission swims a fixed order (red, yellow, blue), which is the drawn one on arena 1 only; the radio's order is not used yet.

| | arena 1 | arena 2 | arena 3 |
|---|---|---|---|
| measured legs steered from the Pi, that morning | 55 | 75 | 75 |
| one move of the board's | 55 | 55 | 55 |
| + the board set right from the map; asked again when the floor was hidden | 135 | 75 | 35 |
| + one straight way, bow first; last seen is swum to | **135** in 220 s | **75** in 229 s | **75** in 278 s |

In the last row every one of three gates and nine flares was met on the first try, all nine hits were felt by the board, and no move lost the floor. One run each: how often it holds is not known yet.
What each earlier row lost its points to: the floor's speed gone in a sideways start (5 times), a flare the board kept where another stood (2), a place gone to in vain and gone to again (3).

## 173. The ball over the drum (2026-12-25)

Simulated: finals runs with a ball on board and the bottom camera in colour, the detector run on its pictures; `fly_fast.py over` for the way there.

| | |
|---|---|
| ending above a drum 5 to 14 m off, by the camera ahead alone, 24 flights | all end there in 23.5 s; 51 cm off in the median, 1.6 m at worst, with a range that errs by 12 % (1 sigma) the same way all along |
| the same in three full runs | 13, 19 and 37 cm off: Arati's map takes that error out before it tells the board |
| how it slid there with the bow left where it was | 3.9 m short: the drum stood at the edge of the picture, its box cut |
| centred by chasing the box | 30 s, and from 19 to 40 cm off: away from it |
| centred by the middle of a box the picture cut | 28 and 33 cm off, twice: both balls beside a drum of 30 cm |
| the middle from the edge in sight (`round_below`), 12 drawn cases with the hull level and leaning | 4 cm at worst |

**Height.** The picture is 0.48 m high at the rim from 0.7 m down, and the drum is 0.60: right below, it filled the picture and the detector knew it no more. From 0.45 m down it fits.
**Over the mat there are no tiles**, so the height over the floor was unknown and nothing seen below was told to the board: "seen 21 s ago". The floor's depth is kept for 60 s now.
**A mat hides the floor's speed too.** On it the board holds by what it last knew; how long that is good enough is not measured.

## 174. The whole plan in one run, and what a detector is worth (2026-12-26)

Simulated, arena 1, the shore sending the drawn order once the gate was passed: gate, three flares in that order, the ball in the blue drum. **165 points in 322 s**, nothing touched.
Qualification: out and back through the hanging gate, 2 of 2 points in 95 and 99 s.

**The detector decides.** The same rendered pictures, 290 props (`arati_sim/tools/score_detector.py --keep`), old weights and new:

| prop | `sauvc_pools` names it | `sauvc_v8s` finds it |
|---|---|---|
| hanging gate of the qualification | 0 of 33 | 29 of 33 |
| bump flares | 16 of 59 | 56 of 59 |
| blue drum, red drums | 38 of 47, 92 of 130 | 46 of 47, 130 of 130 |
| finals gate | 17 of 17 | 17 of 17 |

With the old one the qualification scored 0: the gate was never named, from 10 m to its posts. `sauvc_v8s` is a quarter of the cleaned set for six passes; exam 0.895 on real pools.

**The colour reader had never seen a thin pole or this blue.** It called 36 of 46 simulated blue drums red and 31 of 39 red and blue flares yellow, and was right on 857 of 858 drums of the real arena. Taught
5 189 simulated crops beside its own: all 232 right in pictures it had not seen, 98.9 % of 2 600 more, and the unseen real pool as before (0.911 and 0.917 against 0.906 to 0.924 over five seeds).

### The same on arenas nobody had flown

One flight each on the plan of 2026-12-26 01:00, the props placed by the draw, the shore sending the order:

| arena | points | s | what was lost |
|---|---|---|---|
| 4 | 124 | 450 | the order: looking for the blue flare the hull ran the yellow one over |
| 5 | 105 | 340 | the order: the board gave the blue flare up 4.7 m short, as the camera found it |
| 6 | 165 | 493 | |
| 7 | 165 | 319 | |
| 8 | 165 | 257 | |

And arena 2, with the pool surveyed: 55, the hull swimming round the yellow flare it was sent into, which the board still kept under the number it had while it was to be left alone.
Each of the three has its cause fixed and a test that fails without the fix (srot #275 and #276; a search ahead goes round the flares, and what the board has from afar is remembered).

## 175. What a flare is called, and what the map makes of it (2026-12-26)

Simulated: eleven full flights, every box the forward camera's detector gave (`sauvc_v8s` and its colour reader) against where the props stood.

Named right, by the true distance:

| | under 5 m | 5 to 7 | 7 to 9 | 9 to 12 |
|---|---|---|---|---|
| red | 99.4 % | 98.6 | 98 | 10 of 10 |
| yellow | 99.6 | 98 | 98 | 99 |
| blue | 99.7 | 96 | 74 | 43 |
| **orange** | 99 | 79 | **0 of 85** | **0 of 82** |

Beyond 7 m the orange flare, whose touch ends the attempt, is read as red; from 8.6 m, seen back through the gate, as blue at 0.95. The gate's own green post, 2 m off, was read as a yellow flare.
On arena 4 the hull swam back to the gate for a blue flare that was not there, and touched it twice.

**A thing's place says what it is before its colour does** (`arati_control/around.py`): a pole read where another pole stands is that one; its name is a vote, each look by the inverse square of the range; what is well known
explains a picture before a young guess does; a pole where a known gate's post stands is the post; and what must not be touched loses its name only against three times its votes.

The same boxes replayed through the map as it was and as it is:

| | was | is |
|---|---|---|
| flare sightings told to the board at a wrong place (over 1.2 m off) | 2249 | 1289 |
| at the right one | 13 714 | 14 158 |
| false flares on the map | 178 | 120 |
| told at a gate's post | 90 | 2 |
| told by a wrong name | 500 | 198 |
| flares found, and the sum of the times they were first known | 33, 2926 s | 33, 2920 s |

What is left is mostly a first range 1 to 2 m out along the right direction, which the next looks from nearer put right.

**The arenas after the fixes of section 174**: 10, 11 and 12, never flown before: 188.6, 189.6 and 184.9 points in 305, 271 and 427 s; 5 again: 158.5 (the ball was held 4 cm off the drum's middle).
All but the 20 points for coming up inside the Surfacing Square.

**Harder water** (the same missions, 2026-12-26): arena 7 under a clear sky 188.7 points, as good as in the arena's own light. Arena 8 in a deeper blue: 62, for a fault of the mission and not of the
light: `KeepClear` stopped its own leg, asked again a moment later, got no, and took the stop for somebody's abort. Arena 2, surveyed: the drum stood on the edge of the picture for 12 s and the search stopped there, so
the board was never told of it; then the blind way to the mat was swum 38 degrees off the course, into the wall. All three are fixed, each with a test that fails without it.

**Water from other pools** (`arati_sim/looks.py`, fitted to clips of them; 2026-12-26): arena 9 in green water 10 points, arena 6 in a dim, murky roofed pool 47. Two causes, both of the names:

- A gate seen only from close by is known to half a metre, and its post stood just outside the fixed 1.25 m round its middle: the ring is now as wide as the gate is vague.
- A blue flare was put 30.7 m off, in a pool of 25, and the hull swam 20 m after it. Of 33 000 boxes that lay on their thing nothing stood further than 18.3 m. Flares read past 12 m stood 1.1 m off as a rule (median of 1676): the box was
  a stub at the bow. Past `FAR_M` 18 m a reading makes no place.

The third cause is the colour reader, which had learnt no such water: section 176.

## 176. A colour reader that can say none (2026-12-26)

The reader (`training/hue.py`, `detection/named.py`) knew three answers, so the orange flare from afar and the post of a gate always came out red, yellow or blue. It learns a fourth now, `none`: from 23 216 labelled
orange flares and from the two posts of every labelled gate (43 938), all of real sets, beside 30 017 flares and 39 266 drums; and from 7 450 crops drawn in nine waters. A flare gets no colour when the mean of its looks says `none`
at 0.8 or more; else it gets the likeliest of the three.

Single looks, on a real pool no reader has seen (417 flares, 623 orange ones and posts) and on six waters drawn from other pools' clips (145, 100), which were not learnt from. Two seeds each:

| | real pool, was | is | other waters, was | is |
|---|---|---|---|---|
| flares given a wrong colour | 19.4, 18.7 % | **6.7, 5.8** | 38.6, 37.9 | **6.9, 8.3** |
| flares named right | 80.6, 81.3 | 64.5, 62.8 | 61.4, 62.1 | **86.2, 83.4** |
| flares given none | 0 | 28.8, 31.4 | 0 | 6.9, 8.3 |
| an orange flare or a post given a colour | 100 | **2.1, 2.4** | 100 | **12.0, 9.0** |
| drums right | 94.9, 95.5 | 95.8, 92.4 | 94.7, 94.3 | 98.9, 99.3 |

**Of the real pool's flares that it gives none, many are orange.** Of 16 labelled yellow and drawn at random, about 11 are plainly orange poles to the eye, 2 a brownish yellow, 2 dark teal and 1 cannot be told: so some of what is
lost is a wrong label, and some is a yellow flare truly lost. The exam is left as it is. A pool whose yellow looks orange needs looks of its own (`hue.py add`).

A reader that also answered `orange` was tried and dropped: a yellow look in three came out orange, and what is called orange is never to be touched.

## 177. A lane line that is a flare (2026-12-26)

Arena 14: beside the blue flare the detector named a red one 0.5 m off for 130 pictures, at 0.92. It is the dark line on the pool's floor, which seen from its end runs up into its mark on the wall: one pole from the top to the bottom of the picture.
The hull then "went into" the red flare half a metre behind it, and the order was gone.

33 004 boxes of bump flares from 23 simulated flights, by their height in a picture of 720 px:

| | under 300 | 300 to 450 | 450 to 550 | 550 to 620 | 620 to 650 | over 650 |
|---|---|---|---|---|---|---|
| on the flare | 19 350 | 3961 | 2730 | 1588 | 651 | 1140, from 0.7 m |
| on something else | 2305 | 388 | 128 | 65 | 43 | **655** |

So a pole's box over 0.9 of the picture's height makes no place and is not told (`FILLS`): a true flare so near has been on the map for seconds. The same flights replayed: told at a wrong place 2932, now 2636; at a gate's post 36, now 2;
flares found 65, now 68.

**The drums lead to the blue one.** Asked for the blue drum alone, the hull swam blind to the mat when its colour could not be told from afar, with three red ones in the picture. They are asked for as well now, and gone to within 3.5 m, from where the
colour is read right. Never aligned on, and nothing is dropped into them.

**Beside the gate and not in front of it.** Arena 9 in green water: the gate came into sight at 98 s from 1.2 m before its line and 5.5 m to the side, edge on, 97 px wide and 396 tall. It was placed 3 m short and swum past in front of; the mission said passed, the referee did
not, and without the gate nothing else counts. Found more to the side than ahead, it is now got in front of first: to 3 m before its line, into line, and looked at again (`sauvc_navigation.in_front`).

**The hard waters again, after #902 to #905** (2026-12-26): arena 8 in deep blue 62, then 104.8, now 127.6 points, all three flares met but red before blue. Arena 6 in the dim murky pool met all three in order and scored nothing: the gate came
into sight too late. Arena 9 in green water swam past in front of its gate. A gate that was measured onto the map is swum to by it now; a flare glimpsed from 12 m and let go of is where "last seen" goes first, in place of "never seen on this run".
In the arena's own water, never flown before: 13, 14 and 15 at 187.1, 109.2 and 189.5 (14: the lane line). Arena 2 with the pool surveyed: **208.4, every line of the scoresheet**, in 309 s.

**With the pool surveyed as a team does it** (props measured onto the map, 2026-12-26), one flight each, 16, 17 and 18 never flown before:

| arena | points | s | what was lost |
|---|---|---|---|
| 2 | 208.4 | 309 | |
| 17 | 207.2 | 351 | |
| 18 | 207.0 | 359 | |
| 4 | 187.8 | 333 | the square: the newest heading was over 0.05 s old as the board was to be told of it, and it was left out unsaid. It waits half a second now |
| 16 | 175.6 | 402 | the ball, held 5 cm off the middle: centred means drop now |

208 is every line: gate 15, three flares 60, in the shore's order 60, the ball in the blue drum 30, up 5 and inside the square 20, and 0.03 a second.

**The hard waters with the gate and the square measured** (2026-12-26): arena 9 in green water 10, then 5, now **187.3** points; arena 6 in the dim murky pool 47, then 5, now **142.0** (the blue drum was not found there, and a wall was touched
looking for it). Arena 19, never flown before, under a clear sky and in 7 cm/s of current: 186.5; it came up 1.7 m from the middle of the square after 375 s. Arena 2 on the code of 05:33: 208.6.
In green water the board gave the square up 3.8 m short, its doubt past a metre and no camera to end it: the mission swims the rest as a measured leg now.

## 178. The detector of the finals: `sauvc_v8s` (2026-12-26)

YOLOv8s at 640 px, trained on pack v4 (72 146 pictures) for 16 passes, 10 h on an RTX 2060; the colours by a reader beside it (section 176). Files: `.pt`, `.hef` (Hailo-8, one context, 9.4 MB), `.yaml`, `_hue.onnx`.
`final_gate` and `qual_gate`, the three flares, `orange_flare`, both drums; bar 0.51, from the exam.

**Four times the pictures and ten passes more are not told apart by the exam.** Against the same network after 6 passes of a quarter of the pack: AP 0.880 (0.848 to 0.905) against 0.895 (0.875 to 0.910), -0.015 (-0.037 to +0.005) on the
same draws of scenes, one seed. In 485 pictures drawn in nine waters, bar 0.45, it finds more nearly everywhere:

| found | red flare, 9 to 14 m | yellow | blue | all flares, 2 to 4 m | hanging gate, 9 to 14 m | orange, under 2 m |
|---|---|---|---|---|---|---|
| a quarter, 6 passes | 74 % | 79 | 57 | 25 of 36 | 45 | 5 of 6 |
| all of it, 16 | 91 | 95 | 79 | 34 of 36 | 80 | 0 of 6 |

And in flight, one flight each, the vehicle's code the same but for the last few fixes:

| arena | the smaller | this one |
|---|---|---|
| 14 | 109.2 (the lane line, before its fix) | 189.0 |
| 8, deep blue | 127.6 | 189.9 |
| 9, green, no map | 103.3 | 103.0 |
| 16, surveyed | 175.6 (the ball held, before its fix) | 206.4 |
| 4, surveyed | 187.8 | 187.0 |
| 20, never flown before | | 188.9 |
| qualification, three draws | 2 of 2 on both flown | 2 of 2 on all three |

So it is taken for what it finds from afar and in blue water, not for the exam. On the exam's real arena, float, through the chip's own parser: gate AP 0.99, flares 0.96, drums 0.93. The orange flare under 2 m is not found, and by then the map
has held it for metres.

**In the chip's 8 bits it loses nothing the exam can see** (`training/chip.py`, Hailo's emulator, 653 pictures): AP 0.872 (0.843 to 0.902) against 0.870 (0.841 to 0.903) in float through the same parser, +0.003 (-0.007 to +0.015). The arena's three kinds each
lose a little (gate 0.99 to 0.96, flares 0.96 to 0.95, drums 0.93 to 0.89), a practice pool's flares gain (0.63 to 0.73). The run on the vehicle's chip has the last word. The pictures go to the emulator 64 at a time now: one at a time it built its graph anew
for each, and the exam took a morning; it takes under 9 minutes, with the same answers (64 pictures, worst difference 0.0005).

## 179. A range from two eyes, beside the range of a box's size (2026-12-26, simulated)

The forward pair, 100 mm apart, the right eye turned 0.4, 0.8 and -0.5 degrees, each picture through its own lens and port (`stereo_node`, `stereo_range`). Every box of a whole finals on arena 21 that both eyes could place, against where the
prop stood (arati_sim `tools/score_ranged.py`); a box with no such prop within 4 degrees of its line is left out (40 of 2116). The calibration given to Arati was wrong by 0.04 degrees of yaw, 0.8 px, the worst Durbin's prototype left:

| metres | boxes | by size: median off | wrong by over 1/4 | two eyes: median off | wrong by over 1/4 | within 2 sigma |
|---|---|---|---|---|---|---|
| 0 to 2 | 50 | 32.9 % | 56.0 % | 1.1 % | 6.0 % | 94 % |
| 2 to 4 | 563 | 6.9 | 28.2 | 2.6 | 0.5 | 96 |
| 4 to 8 | 637 | 4.4 | 4.1 | 4.0 | 1.1 | 96 |
| 8 to 20 | 826 | 8.2 | 0.0 | 6.9 | 0.2 | 98 |

What it repairs is the gross error of a thing cut short or grown: the orange flare from 2 to 4 m was over a quarter wrong in 46 % by its size and 0.8 % by two eyes. With the exact calibration the medians are 0.3 to 0.8 % past 2 m.
So where the two disagree by more than twice their sigmas the eyes are taken, else they are weighed. A gate keeps its size: in single drawn pictures the eyes took the wall for it in 2 of 14 (`tools/score_stereo.py`); in these two flights they did not past 2 m.
The points did not move (187.9 and 187.7 against 187.8 with one eye): on this arena the map's many looks already held.

Not measured: a real pair. Durbin has no calibration and its pictures are not proved to be of one instant at 120 Hz, so `stereo:=` is empty on the vehicle and the node refuses to start without the file. Its cost on Kutum is not measured either.

## 180. Two things that were not worth their cost: 960 pixels, and a model of the whole drum set (2026-12-26)

**960 px finds no more than 640.** `training/trial.py resolution`: YOLOv8s, a seventh of pack v4, 6 passes, two seeds each, each judged at its own size: AP -0.012 (-0.045 to +0.013; by seed -0.028, +0.005). Far props, the reason for asking: 23 and 31 % found against 29 and 34 %. It costs
the chip more than twice the work, so 640 stays. The first verdict printed was +0.005 for both seeds: the tool held seed 1 against itself twice and never counted seed 0. Fixed, with a check in its self-test that fails without it.

**The drums with their mat as one thing are seen less far than one drum of them.** YOLOv8n of one class, 30 passes on 2540 pictures of the set and 9646 without a drum; bar 0.45. On pictures never trained on: 98 % of 161 sets in two unseen pools, 97 % of 319 in another team's film of
the arena, a box made up in 0.8 % of 800. But in every one of those `sauvc_v8s` sees a drum too. Drawn pictures, 24 a cell, by distance to the mat's middle, the set / any drum:

| | 3 to 6 m | 6 to 9 | 9 to 12 | 12 to 16 |
|---|---|---|---|---|
| the arena's water | 96 / 100 % | 100 / 100 | 83 / 100 | 21 / 96 |
| deep blue | 88 / 96 | 79 / 100 | 29 / 100 | 4 / 100 |
| dim and murky (`roofed`) | 96 / 100 | 96 / 92 | 46 / 21 | 0 / 0 |

It is ahead in dim water at 9 to 12 m only, where four flights of four got to the blue drum without it. So it is not on main: branch `feat/the-drums-as-one` holds the step, the place of a thing by the floor it lies on (within 15 % from 7 to 14 m) and its tests; the model and its
scripts are in `~/arati_data/training/drum_set`. Take it up if a real pool is so murky that no drum is seen from the flares.

## 181. What the hull does while its bottom camera is blind (2026-12-26, simulated)

Eight swims and holds over the drums' plain mat in dim water (`roofed`, arena 6), every speed and the path of Arati against where the hull was (arati_sim `tools/score_path.py`). Of 592 gaps over 0.3 s, five were on the move:

| blind for | true way | counted before | the speeds beside the gap, meaned: off by |
|---|---|---|---|
| 0.4 s | 0.16 m | 0 | 0.01 m |
| 0.8 | 0.30 | 0 | 0.02 |
| 0.9 | 0.33 | 0 | 0.05 |
| 1.4 | 0.50 | 0 | 0.03 |
| 5.2 | 1.35 | 0 | 0.17 |

So a gap of up to 6 s is bridged (`flow_path.BRIDGE_S`), and still counted as blind, so the map's doubt grows as before. Standing still the bridge costs up to 0.06 m a gap in the mean. The same swim along the drums, blind for some seconds on the way: the path's end 1.09 m off
before, 0.35 and 0.38 after. What is left is the speed beside a drum, read 15 to 20 % fast because its rim is nearer than the floor. Held over the mat for two minutes the path ended 0.48 m off, 5 % of its speeds more than 3 cm/s wrong.
The 7 m once seen (svroofed_6, before #913) did not come back in any of them.

## 182. How near the hull keeps to a drawn line (2026-12-26, simulated)

`follow`: 24 lines of 3 to 6 points, bends up to 80 degrees, 7.8 m each, a current of 3 cm/s, the whole firmware on the simulated hull (arati_sim `tools/fly_path.py`). Asked before the first run, from the size of the props: 5 cm off the line in
95 of 100 with the camera, and no more than 10 added by ten seconds without it.

| | off the line: median, 95 %, worst | the end, 95 % |
|---|---|---|
| firmware 31's way of mixing the model in | 5.0, 20.1, 40.1 cm | 32.0 cm |
| firmware 32, the camera's metre 2 % out (1 sigma) | 2.8, 15.5, 31.8 | 23.2 |
| firmware 32, the camera's metre right | 1.9, 5.6, 9.9 | 6.5 |
| the same, bow along the line and in depth too | 2.5, 7.3, 13.1 | 6.1, depth 4 |
| the same, no camera for 5 s on the way | 3.9, 17.6, 24.8 | 19.9 |
| the same, for 10 s | 4.2, 37.1, 58.2 | 46.6 |

Every line was swum to its end. So the bar is all but met with a true metre, and not at all without the camera. **The camera's metre is worth 10 cm on an 8 m line:** tape a tile (`tile_m`) or the pool's depth.

Across the line alone the hull is within 3.5 cm on the straight and 4.7 in the sharpest bends (95 %). Looking 0.40 to 0.75 s ahead makes no difference; 0.55 is used.
The board's belief of its own place, against the truth, with a perfect camera: 6.3 cm in the median and 15.1 at 95 % before B-222, 0.3 and 0.6 after.

Tried and not taken, on the same day: the metre learnt from the accelerometer while the hull speeds up and slows down (Pan and Wu's idea for a DVL): 16 % off in the mean over 16 lines of 28 s, 14.5 % from run to run, against the 2 % it should
mend. A monotone Hermite curve in place of the centripetal Catmull-Rom, on 300 random lines: further from the straight pieces (19 cm against 15), bends half as wide, and another curve by 17 cm in a pool turned by 37 degrees.
