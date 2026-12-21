# Downward-looking velocity survey for the AUV (research date 2026-12-20)

## 0. How to read this report

- Vehicle context used for every verdict: monochrome global-shutter downward camera (about 64 deg FOV in air, 47 deg in water), barometer for height above floor, IMU, Raspberry Pi 5 with a Hailo-8 accelerator, ESP32 flight board. Current estimator: sparse feature-track optical flow, rotation-compensated with the gyro, scaled by height.
- Every latency figure names its hardware. Where no figure exists for the target hardware, the report says "not measured".
- Sources are marked as one of three kinds. "Read" means I fetched the page or PDF and checked the numbers. "Snippet" means I only saw search-result text and could not open the full source. "Not found" means I searched and got nothing usable.
- Gaps, stated up front: I could not extract text from the RoboSub technical report PDFs (IIT Bombay 2026, UC Davis Cyclone 2025), the Oceans 2025 Marburg PDF, or the Creuze 2017 HAL PDF (blocked by bot protection). Claims from those are marked snippet-level and are unverified.
- Arithmetic I did myself is labelled "my calculation". Engineering judgments that no source backs are labelled "judgment".

## 1. Vehicle geometry used in the arguments (my calculation)

- Ground footprint width is 2 h tan(FOV/2). At 47 deg in water this is about 0.87 h. At 64 deg in air it is about 1.25 h. At h = 1 m the in-water footprint is about 0.87 m wide.
- For a downward camera over a flat floor, translation flow scales as velocity times (1/h) times focal length in pixels. So the velocity error from a height error is a fraction-for-fraction copy of the height error. A 2 percent barometer-derived height error gives a 2 percent velocity error.
- Motion blur in pixels is v * t_exp * f / h. With an assumed 640 px image width, the in-water focal length is about 736 px. At v = 0.5 m/s, exposure 5 ms and h = 1 m, blur is about 1.8 px. The camera resolution is an assumption, so this number is only illustrative.

## 2. Learned optical flow and matching

### 2.1 SEA-RAFT (ECCV 2024)

- Title: SEA-RAFT: Simple, Efficient, Accurate RAFT for Optical Flow. Authors Wang, Lipson, Deng (Princeton).
- URL: https://arxiv.org/abs/2405.14793 (ECCV paper: https://www.ecva.net/papers/eccv_2024/papers_ECCV/html/1065_ECCV_2024_paper.php). Snippet-level for the abstract.
- Claims: a RAFT variant with a Laplace-mixture loss, direct initial flow regression, rigid-flow pre-training on TartanAir, and a simpler recurrent unit.
- Measured numbers: the arXiv abstract reports 3.69 endpoint error and 0.36 one-pixel outlier rate on Spring (snippet). In the NeuFlow-V2 comparison table, SEA-RAFT(M) with 4 iterations takes 0.524 s on a NVIDIA Orin Nano at Sintel resolution (1024x436), and 0.549 s at KITTI resolution. SEA-RAFT(L) with 12 iterations takes 0.910 s on the same NVIDIA Orin board at Sintel resolution (read in https://arxiv.org/html/2408.10161v3, Table I).
- Verdict versus classical flow for this vehicle: weaker at runtime. It takes about 0.5 s per frame on a NVIDIA Orin Nano at Sintel size, which is far beyond a 50 ms (20 Hz) budget, and there is no Pi or Hailo number. It may be useful offline as a dense reference on logged frames (see Section 8, item 3).

### 2.2 NeuFlow v2 (Zhang, Gupta, Jiang, Singh; Northeastern)

- Title: NeuFlow-V2: Push High-Efficiency Optical Flow To the Limit. URL: https://arxiv.org/html/2408.10161v3 (read). Code: github.com/neufieldrobotics/NeuFlow_v2 (from search results).
- Claims: a gate-free recurrent refinement and a light backbone. "Capable of running at over 20 FPS on 512x384 resolution images on a NVIDIA Orin Nano." Trained only on FlyingThings.
- Measured numbers (NVIDIA Orin Nano 8GB, half precision): NeuFlow-V2 with 9 iterations takes 0.106 s at Sintel resolution and 0.114 s at KITTI resolution. Sintel clean EPE 1.24, final EPE 2.67. KITTI-15 EPE 4.33 and F1 15.3 (read, Table I). The authors give 0.015 s for RTX 2080 (from my reading of the table, not independently checked). The 20 FPS claim is at a different resolution and is not in the table.
- Verdict: stronger than classical flow on accuracy benchmarks, as the authors claim. Weaker for this vehicle. No Pi 5 or Hailo number exists, all embedded timing is on a NVIDIA Orin board, there is no underwater training or evaluation, and the paper says nothing about gyro or height handling.

### 2.3 RAFT (Teed and Deng, ECCV 2020)

- Title: RAFT: Recurrent All-Pairs Field Transforms for Optical Flow. URL: https://arxiv.org/pdf/2003.12039 (snippet). Official code: https://github.com/princeton-vl/RAFT (snippet, from search results).
- Claims: all-pairs correlation volumes with iterative lookup refinement.
- Measured numbers on the target hardware: not found. I did not find a Raspberry Pi or ARM CPU timing for RAFT. The original paper timing is on a GTX 1080Ti (snippet). Its correlation volume is memory-heavy, which makes it a poor match for a Pi 5 CPU.
- Verdict: weaker. Reject for runtime use on this vehicle.

### 2.4 FlowFormer (Huang et al., ECCV 2022)

- Title: FlowFormer: A Transformer Architecture for Optical Flow. URL: https://arxiv.org/abs/2203.16194 (snippet). Extension: https://arxiv.org/abs/2306.05442 (snippet).
- Claims: transformer over cost-volume tokens. Reported Sintel clean AEPE around 1.0 to 1.2 depending on version (snippet, versions differ).
- Measured numbers on embedded hardware: NVIDIA Orin Nano at Sintel resolution 11.196 s and at KITTI resolution 11.172 s (read, Table I in the NeuFlow-V2 paper).
- Verdict: much weaker for this vehicle. Reject.

### 2.5 XFeat (Potje et al., CVPR 2024)

- Title: XFeat: Accelerated Features for Lightweight Image Matching. URL: https://arxiv.org/html/2404.19174v1 (read). Code: https://github.com/verlab/accelerated_features (snippet). A reproducibility study, "XFeat Revisited", is at https://arxiv.org/pdf/2608.09519 (snippet only; I did not read it).
- Claims: sparse and semi-dense matching with a small CNN; "up to 5x" faster than lightweight alternatives.
- Measured numbers (read, Table 1, Intel i5-1135G7 at 2.40 GHz, no GPU, VGA, averaged over 30 frames, Megadepth-1500): SuperPoint 3.0 FPS, DISK 1.2 FPS, ALIKE 5.3 FPS, XFeat sparse 27.1 FPS, XFeat semi-dense 19.2 FPS. The same paper's Appendix C (Orange Pi Zero 3, Cortex-A53, 480x360) gives XFeat 1.8 FPS, SuperPoint 0.16 FPS, ALIKE 0.58 FPS. Accuracy on Megadepth AUC@5: SuperPoint 37.3, DISK 53.8, ALIKE 49.4, XFeat 42.6.
- Verdict: the only learned matcher here with a plausible path to real time, but the evidence is weak for this vehicle. No Pi 5 number exists, the A53 number is a much slower core than the Pi 5 core (I did not verify the Pi 5 core speed in a source), and there is no underwater number. Conditional candidate, see Section 8, item 5.

### 2.6 LightGlue (Lindenberger, Sarlin, Pollefeys, ICCV 2023) and related matchers

- Title: LightGlue: Local Feature Matching at Light Speed. URL: https://github.com/cvg/LightGlue (read README). Paper: https://arxiv.org/pdf/2306.13643 (snippet).
- Measured numbers (README, from its benchmark caption): NVIDIA RTX 3080, 150 FPS at 1024 keypoints and 50 FPS at 4096 keypoints per image. Intel i7-10700K CPU, 20 FPS at 512 keypoints. Image size not stated. These are matcher-only times and exclude extraction.
- Licences (README): SuperPoint weights and inference code under a restrictive licence that is not Apache-2.0. DISK under Apache-2.0. ALIKED under BSD-3-Clause. This matters if SuperPoint weights are shipped on a product.
- Related matchers (snippets only, not read): LightGlueStick (https://arxiv.org/html/2510.16438v1), FastGlue for embedded CPUs (https://isprs-annals.copernicus.org/articles/XI-2-2026/45/2026/isprs-annals-XI-2-2026-45-2026.pdf). LighterGlue: not found.
- Verdict: weaker for runtime on this vehicle. The matcher is not the bottleneck on a Pi 5 unless extraction is also learned, and no Pi number exists.

### 2.7 SuperPoint, DISK, ALIKED on the Pi class and on Hailo

- Pi-class CPU: XFeat table above (A53 numbers). Kuhne et al. 2025 (read, https://arxiv.org/html/2509.10021v1) report quantized SuperPoint on a GAP9 SoC at a maximum of 11.9 FPS (cycle-count estimate at 370 MHz, not a wall-clock test on a Pi).
- Hailo-8: the Hailo Model Zoo public-model list seen in search results shows Hailo-8 entries for pose estimation, single-person pose, facial and hand landmarks (https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/PUBLIC_MODELS.rst, snippet). I did not find an optical flow entry, and I did not find any SuperPoint, DISK or ALIKED HEF with a timing. A Hailo community post about moving a SuperPoint VIO to Hailo gives no timing and no resolution (https://community.hailo.ai/t/superpoint-based-vio-moving-from-raspberry-pi-to-hailo-npu-c-integration/17841, read). The poster says the Pi is "too slow" and the module is undecided.
- Hailo Pi 5 benchmark: the only Pi 5 Hailo numbers I read are for Hailo-8L, batch 8, classification and detection models (for example yolov8s 127.85 FPS at 640x640, resnet_v1_50 257.56 FPS at 224x224). The post says the Pi 5 link is a single PCIe lane and gives "results may vary" warnings. The post is from an individual, not Hailo (https://community.hailo.ai/t/raspberry-pi-5-with-hailo-8l-benchmark/746, read). These numbers say nothing about flow or sparse keypoint extraction.
- Verdict: no evidence that Hailo-8 accelerates a flow or sparse-matching path with a measured gain. Reject for now (see Section 9).

### 2.8 Proprioceptive learned velocity (DeepVL), relevant as a non-camera estimate

- Title: DeepVL: Dynamics and Inertial Measurements-based Deep Velocity Learning for Underwater Odometry. URL: https://arxiv.org/html/2502.07726v1 (read). Also https://arxiv.org/pdf/2502.07726 (snippet).
- Claims: learns robot-centric velocity and uncertainty from IMU, thruster commands and battery voltage. Barometer enters as a relative-depth EKF update. Optional visual features can be added to a visual-inertial system.
- Measured numbers (read): relative position error "less than 4 %" during complete visual blackout and "approximately 2 %" with at most 22 monocular features (abstract). The introduction, as fetched, gives 3.9 % for extended blackout and 2.2 % with at most 22 features. A search snippet gives the feature count as 2. The feature count is inconsistent across the text, so I report the abstract values and flag the mismatch. Average RPE over 10 m deltas is 0.39 m for the proprioceptive-only setup. Training data: about 3 h 40 min in a pool and 20 min in a fjord. Evaluation: 22 pool and 66 fjord trajectories of 100 to 300 m. Inference under 5 ms on an Orin AGX (CPU or GPU), about 28k parameters.
- Downward-looking: no. The cameras are forward stereo, side monocular and an unused upward camera. The network takes no camera input.
- Verdict: stronger than classical flow in one role, as a second estimator that fails independently of the camera during visual blackout. Weaker as a drop-in replacement, because it needs thruster-command logs and training data from this vehicle.

## 3. Underwater visual odometry and camera-as-DVL work

### 3.1 Aqualoc dataset (Ferrera, Moras, Trouve-Peloux, Creuze, Degez)

- Title: The Aqualoc Dataset: Towards Real-Time Underwater Localization from a Visual-Inertial-Pressure Acquisition System. URL: https://arxiv.org/html/1809.07076 (read). Dataset page: http://www.lirmm.fr/aqualoc/ (from search results).
- Dataset facts (read): uEye UI-1240SE monochrome camera, Kowa 3.5 mm lens with a stated 131 deg FOV, 640x512 at 20 Hz. MPU-9250 IMU, gyro and accelerometer at 200 Hz. MS5837 pressure sensor at 5 to 10 Hz. Camera faces down on the vehicle. Data recorded through ROS on a NVIDIA Orin board TX2.
- Ground truth: Colmap structure-from-motion poses, scaled to metric units with the pressure depth measurements. This is not an external metric reference such as a tracker or DVL, so its error is set by the reconstruction.
- Benchmark claims (read): ORB-SLAM ran on 5 of 7 sequences, DSO and SVO-2 on 4 each. ORB-SLAM detected no loop closures. The per-sequence error numbers are in a figure I could not read in text form.
- Relevance: a real downward mono underwater dataset with IMU and pressure, usable offline to test flow scaling and rotation handling. Its 131 deg lens differs from the 47 deg water FOV here, so flow magnitudes would not transfer directly.
- Verdict for the vehicle: useful offline test data, not a runtime estimator. Weaker evidence than a dedicated ground-truth tracker.

### 3.2 Real-time monocular VO for turbid underwater environments (Ferrera et al., UW-VO)

- Title: Real-time Monocular Visual Odometry for Turbid and Dynamic Underwater Environments. URL: https://arxiv.org/abs/1806.05842 (read abstract page). Published in Sensors (MDPI), 2019.
- Claims (read abstract page): optical-flow tracking suits underwater images better than descriptor-based tracking. The method is keyframe-based with heavy nonlinear optimization.
- Claims from search snippet, not verified in the paper: on simulated turbidity, ORB-SLAM without loop closure drifted more than UW-VO, and ORB tracking failed outright at high turbidity.
- Measured numbers: not read. The abstract page gives no trajectory error, frame rate or hardware.
- Verdict: this supports the choice of optical-flow tracking over descriptors underwater, which is the strongest design evidence I found for the current approach. It is weaker evidence than a full read because I did not see the numbers.

### 3.3 Downward-camera scale estimation (Creuze, IFAC 2017)

- Title: IFAC 2017 monocular odometry with online scale estimation (Creuze, LIRMM). URL: https://hal-lirmm.ccsd.cnrs.fr/lirmm-01567463v1 (snippet, from search results). The full PDF at https://hal-lirmm.ccsd.cnrs.fr/lirmm-01567463/document was blocked by bot protection, so I could not read it.
- Claims (snippet): a downward monocular camera at 640x480, a depth sensor and a MEMS IMU are enough to estimate scene scale online. Runs at least 30 Hz. Tested on the Leonard vehicle.
- Measured numbers: not read.
- Verdict: directly relevant to the scale problem, and the sensor set matches this vehicle. Unverified until the full paper is read. Stronger in principle than a fixed-height scale, because it estimates scale online, which may help when the barometer is noisy.

### 3.4 Vision as DVL substitute (Oceans 2025, Marburg, BlueROV)

- Title: "Low Cost Visual Mapping and Navigation" (Oceans 2025). URL: https://depts.washington.edu/uwaplopal/research/papers/Oceans2025_Marburg_Low_Cost_Visual_Mapping_and_Navigation.pdf. The PDF did not parse, so this entry is snippet-level only.
- Claims (snippet): under constrained conditions where the system keeps visual tracking with the seafloor, vision-based altitude and velocity are "highly comparable" to acoustic values.
- Measured numbers: not read.
- Verdict: the claim is conditional on tracking, which is the same failure mode as the current system. Weaker than acoustic. It supports using vision only as a supplement with a tracking-quality gate.

### 3.5 DIVO (2026, DVL-inertial-visual odometry)

- Title: DIVO: Continuous-time DVL-Inertial-Visual Odometry for Unmanned Underwater Vehicles. URL: https://arxiv.org/abs/2607.04615 (abstract read; PDF too large to fetch).
- Claims (abstract): Gaussian-process continuous-time estimator fusing DVL, stereo camera and IMU. Claims better coverage than visual-inertial and acoustic-visual-inertial SLAM. No numbers in the abstract.
- Verdict: reject for this vehicle, because it needs a DVL.

### 3.6 Monocular VO and learned features in water tanks (snippets)

- ORB-SLAM3 in turbid water: AIE-ORB-SLAM (Essex repository, 2025) reports outperforming ORB-SLAM3 under turbidity. URL: https://repository.essex.ac.uk/40536/1/OE-V326-2025-120896.pdf (snippet).
- UFEN-SLAM (arXiv 2303.17981): replaces ORB with SuperPoint-distilled features inside ORB-SLAM3, tested on the EASI water-tank dataset with motion-capture ground truth (https://arxiv.org/abs/2303.17981, snippet). Numbers not read.
- wflow-TartanVO (arXiv 2407.13159): compares ORB-SLAM3, DSO and TartanVO on Aqualoc and SubPipe, and notes ORB-SLAM3 needs texture (https://arxiv.org/pdf/2407.13159, snippet).
- Verdict: the evidence consistently says indirect ORB-style tracking degrades in turbid water, and that learned descriptors help in some tank tests. It does not give a head-to-head for downward flow on a Pi.

### 3.7 Underwater image enhancement before matching (UKDM and related)

- Title: UKDM: Underwater keypoint detection and matching using underwater image enhancement techniques. URL: https://arxiv.org/html/2504.11063v1 (read).
- Measured numbers (read, video 1 of 5, AUC@3 / REP / matches): FSpiral-GAN 44.60 / 48.81 / 1033.9; SIFT 62.58 / 23.44 / 907.6; ORB 77.39 / 7.43 / 499.6. On video 3, ORB 55.39 / 6.23 / 385 versus SIFT 45.22 / 19.67 / 820. The pipeline is SuperPoint with SuperGlue, but the paper does not report SuperPoint+SuperGlue as a standalone baseline on the video tests. There is no blur or turbidity split.
- Problems in the paper (read): the Funie-GAN row in Table 12 duplicates the Table 8 row, and the text calls precision "accuracy" in one place.
- Verdict: classical ORB has the highest AUC in this test, which is a warning against assuming learned features win underwater. The enhancement-GAN front end is weaker for this vehicle because it adds compute with no measured runtime.
- Related metric: Summers, Jones, Seale, "Impact of Underwater Image Enhancement on Feature Matching", Sensors 25(22), 6966 (2025), https://www.mdpi.com/1424-8220/25/22/6966 (snippet), with arXiv preprint https://arxiv.org/abs/2507.21715 (snippet). It proposes local matching stability and furthest matchable frame as metrics. Numbers not read. Useful as an offline tuning metric.

### 3.8 Coral reef matcher comparison (snippet)

- Title: Cutting-edge 3D reconstruction solutions for underwater coral reef images: A review and comparison. URL: https://arxiv.org/pdf/2502.20154 (snippet).
- Claims (snippet): compares SIFT, KAZE, SuperPoint, R2D2, DISK, ALIKED and DeDoDe. AdaLAM reduces mismatches for SIFT, SuperPoint and ALIKED, but fails for KAZE.
- Verdict: no low-texture or caustic split, so weak evidence for this vehicle.

## 4. Open-source projects and ROS 2 packages

### 4.1 PX4 optical flow velocity message and pipeline

- Title: VehicleOpticalFlowVel (UORB message). URL: https://docs.px4.io/main/en/msg_docs/VehicleOpticalFlowVel (read). Also https://docs.px4.io/main/en/sensor/optical_flow (snippet).
- Facts (read): fields include vel_body, vel_ne, filtered versions, flow_rate_uncompensated, flow_rate_compensated (angular motion removed), gyro_rate and gyro_bias. Velocity is described as "gyro-compensated and distance-scaled optical flow raw measurements in body frame". The message has no quality or confidence field.
- Handling of scale, rotation and outliers in the message: rotation by gyro, scale by a distance sensor. Outlier and quality handling happen in EKF2 (configuration parameters per the docs), not in the message.
- Forum (snippet, not official): a PX4 developer says the pipeline removes angular-rate flow using gyro data before EKF fusion. URL: https://discuss.px4.io/t/is-px4flow-output-raw-data-accurate/28070.
- Verdict: same architecture as the current system, which validates it. The gap is the explicit quality output. Add a quality value, a sensor-age stamp and an inlier count.

### 4.2 ROS 2 PX4Flow node (masskro0/px4flow_node_ros2)

- URL: https://github.com/masskro0/px4flow_node_ros2 (read).
- Facts (read): ROS 2 Humble port of a PX4Flow serial driver; the README says the official repo "seems to be dead". The README does not list topics or say where gyro compensation happens. No licence statement appeared in the text I read.
- Verdict: a hardware driver for a PX4Flow board, not a camera-based estimator. Reject as a code base for this camera. Use it only as a reference for message wiring.

### 4.3 Duckietown velocity-from-optical-flow exercise

- URL: https://docs.duckietown.com/ente/course-intro-to-drones/sensors/project/velocity-estimation-optical-flow.html (read).
- Facts (read): flow comes from the H.264 encoder motion vectors on a Raspberry Pi. Velocity is scaled by height. The page mentions no gyro compensation and no outlier handling, and gives no accuracy numbers. The expected range is "roughly in the range of -1m/s to 1m/s".
- Verdict: weaker than the current design. Its lack of gyro compensation is the main weakness, and it is a useful example of what not to do.

### 4.4 Farneback dense flow on an ROV (MBARI)

- Title: Velocity of an ROV from Optical Flow and Stereo Cameras (Jill Alexander, MBARI). URL: https://www.mbari.org/wp-content/uploads/Alexander.pdf (snippet).
- Claims (snippet): OpenCV Farneback flow on a stereo pair, with correction factors. Validated against an acoustic Doppler velocimeter, with a clear correlation after correction. Noisier when the ROV moves faster. No numeric error read.
- Verdict: a reasonable dense baseline, but no gyro compensation is described and it uses stereo, so it is weaker for this single-camera vehicle.

### 4.5 OpenVINS and ORB-SLAM-based ROS 2 flow

- OpenVINS: not found in my searches for downward flow.
- Generic ROS 2 search: no package found that combines downward camera, gyro derotation and height scaling. The closest was the Clever optical_flow.cpp gist (ROS 1), which fills gyro-integrated fields from TF (https://gist.github.com/sfalexrog/2efa45cfaafe4dcb3467780d399aa124, snippet).

## 5. Robustness: low texture, blur, caustics, repeated tiles

### 5.1 Derotation and motion model

- Gyro-aided tracking (snippet, arXiv 1511.01508, "Enhancing Feature Tracking With Gyro Regularization", https://arxiv.org/pdf/1511.01508). A search snippet attributes to a related paper the result that gyro-warped KLT gave no gain over a careful optical-only initialization. I could not confirm which paper said this. Judgment: test whether gyro seeding helps on your own logs before assuming it does.
- Affine RANSAC for translation (snippet, arXiv 1603.02253, "Blur Robust Optical Flow using Motion Channel"): fits an affine model with RANSAC and reads translation from it.
- Pyramidal Lucas-Kanade (snippet, Bouguet notes, https://www.cs.ucf.edu/courses/cap4453/bouguetopticalflow.pdf): coarse-to-fine residual estimation allows large displacements. The local window resolves the aperture problem, but it does not address repeated texture.
- Judgment for this vehicle: after gyro derotation, a flat floor with a downward camera needs a two-parameter translation plus, optionally, a divergence term for height change. Use a one-point or two-point RANSAC on translation. Use divergence as a cross-check on the barometer, not as the primary height source.

### 5.2 Keyframes and drift

- UW-VO (read abstract page) uses keyframes and nonlinear optimization. Keyframes bound drift by re-anchoring the integrated position. For a velocity-only output, keyframes matter less, but they are the standard way to bound the position error on 1 m and 2 m legs.

### 5.3 Caustics and repeated patterns

- UKDM (read) describes caustics only qualitatively: video 1 has "challenging caustics", video 2 "lacked prominent caustics". No caustic-split numbers.
- Caustic-filtering paper (snippet, 2015): uses the past optical flow field to separate caustic motion from scene motion. Not read.
- Judgment: caustics move with a light pattern rather than with the vehicle, so they can produce consistent false flow. Mitigations: favor features with high temporal persistence, use RANSAC consensus against the IMU-predicted translation, and reject frames where the inlier set is dominated by one direction. Repeated pool tiles alias matches. Mitigation: gate matches on the gyro and the previous velocity so the search window is local.
- Not found: a published repeated-texture rejection method with numbers. I searched for caustic and repeated-pattern robust flow and got nothing usable.

### 5.4 Exposure and frame selection

- Not found with sources. Judgment: lock exposure and gain during a leg, so brightness constancy holds. Pick the shortest exposure that gives usable signal, because blur scales with v * t_exp / h (Section 1). Drop frames whose sharpness falls below a threshold, and use the Summers et al. matching-stability metric offline to set that threshold.

### 5.5 Uncertainty

- PX4 message has no quality field (Section 4.1). Judgment: publish a covariance built from RANSAC inlier ratio, residual RMS and the gyro-derotation residual. Validate it on the pool logs.

## 6. SAUVC and RoboSub team reports

- Important: none of the RoboSub PDFs I opened could be read as text. The claims below are from search snippets. Treat them as leads, not findings.
- HornetXI final report (Team Bumblebee, SAUVC-linked), https://patuan07.github.io/files/HornetXI_Final_Report.pdf. Section heading "II.B.c) State Estimation via Optical Flow Odometry" appears in the readable outline. A snippet says the report uses an optical-flow method on a downward camera and states that optical flow is effective in GPS-denied environments. No numbers. Whether a DVL was fitted is unknown.
- UC Davis Cyclone 2025 TDR, https://robonation.org/app/uploads/sites/4/2025/07/RS25_TDR_UCDavisCyclone-compressed.pdf. Snippet: most teams advised against relying on vision as the primary navigation sensor and recommended a DVL. Not verified.
- IIT Bombay 2026 TDR (Mini Matsya), https://robonation.org/app/uploads/sites/4/2026/07/RS26_TDR_IITBombay_AUV-IITB.pdf. Snippet: described as a DVL-free platform, with localization that holds up in aggressive roll. The method is not identified in the snippet.
- Texas A&M WIRED 2026 TDR, https://robonation.org/app/uploads/sites/4/2026/07/RS26_TDR_TexasAM_Wired.pdf. Snippet: integrated DVL with PID; 15 hours of pool testing with 90 percent gate success. Not a vision-velocity case.
- Stanford 2025 TDR: the downward camera is in a camera tube; no velocity method was visible in the snippet.
- Verdict: the one team that appears to use downward optical flow (HornetXI) gives no numbers, so I have no measured SAUVC benchmark for this approach. The general RoboSub consensus in the snippets favors a DVL. Action: obtain the full HornetXI text and the IIT Bombay report from another source if the team wants a competition comparison.

## 7. Comparison table (verdicts versus the current classical sparse flow with gyro compensation)

| Source or option | Measured numbers and hardware | Verdict for this vehicle |
|---|---|---|
| SEA-RAFT | NVIDIA Orin Nano: 0.524 s (4 iter, M) at Sintel size | Weaker at runtime. Keep offline. |
| NeuFlow-V2 | NVIDIA Orin Nano: 0.106 s at Sintel size; claims 20+ FPS at 512x384 | Weaker at runtime (no Pi or Hailo number). Candidate offline reference. |
| RAFT | No embedded number found | Weaker. Reject at runtime. |
| FlowFormer | NVIDIA Orin Nano: 11.196 s at Sintel size | Much weaker. Reject. |
| XFeat | i5-1135G7 VGA: 27.1 FPS sparse; A53 480x360: 1.8 FPS | Unknown for Pi 5 and water. Conditional. |
| LightGlue | RTX 3080: 150 FPS at 1024 kp; i7-10700K: 20 FPS at 512 kp | Weaker (GPU-class numbers, extraction also needed). |
| SuperPoint on Hailo | No timing found | Weaker, no evidence. Reject. |
| Hailo-8 flow | No flow model found in Model Zoo search | Reject. |
| DeepVL (proprioceptive) | Orin AGX: under 5 ms; 3.9 to 4 percent RPE in blackout | Stronger as a non-camera second estimate. Needs training. |
| Kuhne et al. 2025 (classical, gyro plus outlier rejection) | GAP9 at 370 MHz: ORB 2,899 kcycles multi-core; SuperPoint 30,975 kcycles | Supports the current design, see Section 7.1. |
| Kuhne et al. 2024 (on-sensor flow ASIC) | Pi CM4 (Cortex-A72): latency 148.11 ms to 74.86 ms | Hardware option, not a software option. |
| DIVO | No numbers; needs DVL | Reject for this vehicle. |
| Aqualoc | Dataset, 131 deg lens, SfM ground truth | Offline test data only. |
| PX4 velocity pipeline | Message description only | Same architecture. Add a quality field. |
| Duckietown flow exercise | No numbers; no gyro compensation | Weaker. |
| MBARI Farneback | Stereo, ADV comparison, no number read | Weaker (stereo, no derotation described). |

### 7.1 Why the classical flow is a defensible primary estimator (read evidence)

- Kuhne et al. 2025 (https://arxiv.org/html/2509.10021v1, read) tested an ORB tracker, a quantized 8-bit SuperPoint tracker, and a parallelized PX4FLOW-style tracker with a rigid-body fit, two-stage outlier rejection and an EKF with IMU. On outdoor Hardcourt 1, relative translation error over 25 m was 32.4 percent for ORB, 22.1 percent for SuperPoint and 9.6 percent for their PX4FLOW variant. On Sand, ORB was 10.6 percent, SuperPoint 38.0 percent and PX4FLOW 12.4 percent. ORB was best on Sand, so this is not a uniform win. The authors state that "the ORB and SuperPoint trackers struggle with the lack of textures on the hardcourt surface."
- Caveat: the original PX4FLOW (gyro-only compensation, no rigid-body fit) was much worse on indoor sequence 02, at 24.2 percent relative error versus 0.9 percent for their variant. So the gyro alone is not enough. The outlier rejection and the rigid-body fit carry much of the gain. This matters for how the current code should be judged.
- The paper is on a GAP9 air platform with a VGA-class camera. It does not test water, caustics or blur.

## 8. Ranked recommendation

1. KEEP, primary estimator: classical sparse flow with gyro derotation, scaled by barometer height. Evidence: Kuhne et al. 2025 (Section 7.1); the learned matchers measured in this report are too slow or unmeasured on Pi-class CPUs; UW-VO supports optical-flow tracking over descriptor tracking underwater (Section 3.2). Changes to make, all judgments unless noted:
   - Track with pyramidal Lucas-Kanade and check whether the current code uses descriptors. If it does, move to flow tracking (UW-VO evidence, read abstract page).
   - Fit translation with RANSAC after gyro derotation. Use the inlier ratio and residual as a per-frame quality value.
   - Gate on quality and on consistency with the previous velocity, to reject repeated-tile matches and caustic-driven consensus.
   - Measure whether gyro seeding of the tracker improves results on your logs. The snippet evidence is mixed.

2. ADD as a second independent estimate, fallback mode: a proprioceptive velocity from IMU, thruster commands and barometer, in the DeepVL style (Section 2.8). Evidence: 3.9 to 4 percent relative error over blackout segments on a BlueROV dataset. It fails independently of the camera, which is the point. Start with a model-based thrust-and-drag estimator if no training data exists, then consider a learned version after logging. Do not fuse it blindly with the optical flow. Gate it.

3. ADD for offline use only: dense learned flow (SEA-RAFT, NeuFlow-V2) on logged frames as a reference. Evidence: accuracy numbers in Section 2 (read from the NeuFlow-V2 paper). Use it to check whether the classical estimator is biased on pool and tile scenes. Not for runtime.

4. ADD as an offline tuning metric: the local matching stability and furthest matchable frame measures from Summers et al. (Section 3.7, snippet). Use it to pick frame-selection and exposure thresholds.

5. CONDITIONAL: a learned sparse matcher (XFeat is the best-documented option in this report) as a second flow path on low-texture frames only. Adopt only after two measurements: its latency on the Pi 5 CPU at your resolution, and its inlier rate on your pool logs versus the classical tracker. Current evidence is insufficient.

6. KEEP as the evaluation dataset: Aqualoc (offline, with the caveat that its ground truth is structure-from-motion scaled by depth, and its lens is 131 deg).

## 9. Rejected options and reasons

- RAFT, SEA-RAFT, FlowFormer at runtime: no Pi 5 number, and NVIDIA Orin board timings are 0.5 to 11 seconds per frame at benchmark resolution (Section 2). Reject at runtime; SEA-RAFT is allowed offline.
- NeuFlow-V2 at runtime on the vehicle: the only embedded timing is a NVIDIA Orin Nano, the claimed 20 FPS is at 512x384 and not in the table, and it has no underwater evaluation. Reject until measured on a Pi 5 or Hailo.
- Hailo-8 for flow or sparse extraction: no flow model in the Model Zoo search, no SuperPoint or DISK timing on Hailo, and the Pi 5 Hailo numbers I read are classification and detection only. Reject for now.
- SuperPoint as a runtime extractor: slow on CPUs in the XFeat tests (3.0 FPS on an i5-1135G7 at VGA; 0.16 FPS on a Cortex-A53 at 480x360), and the SuperPoint weight licence is restrictive (LightGlue README). Reject for this product unless the licence is cleared.
- ORB-SLAM3 or other full monocular SLAM as the velocity source: ORB degrades in turbid water (UW-VO, AIE-ORB-SLAM, snippets), it detected no loop closures on Aqualoc, and it is heavier than the current stack. Reject as a runtime velocity source.
- Image enhancement GANs before matching: no runtime number, and the UKDM table has duplicated rows and mislabelled metrics. Reject for runtime.
- DIVO and any DVL-fused method: the vehicle has no DVL. Reject.
- Stereo-based Farneback (MBARI): needs a stereo pair, which this vehicle does not have. Reject.
- Raw encoder motion vectors (Duckietown): no gyro compensation. Reject.
- PX4Flow hardware sensor path: a separate board, not this camera. Reject as a runtime path, but use the PX4 message fields as a design reference.
- On-sensor flow ASIC (Kuhne et al. 2024, VD56G3): reduces the Pi CM4 VINS-Mono image-to-odometry latency from 148.11 ms to 74.86 ms and saves 630 mW (read). It is a hardware change, not a software option. Reconsider only if the flow thread is CPU-limited on the Pi 5, which I could not test here.

## 10. Measurements needed before deciding (not done in this research)

1. Time the current classical flow on the Pi 5 at the real resolution, in ms, with the gyro sync included.
2. Time XFeat (and, if licensed, SuperPoint and ALIKED) on the Pi 5 CPU and, separately, on the Hailo-8, at the same resolution, in ms. Report the batch size.
3. Record pool logs with frames, gyro, barometer and a ground truth: tape or pool-line references for 1 m, 2 m and 0.5 m legs. Report error as a percent of leg length.
4. Run the offline dense reference (SEA-RAFT or NeuFlow-V2 on a GPU or NVIDIA Orin board) on the same logs and compare the per-frame velocity.
5. Measure failure modes separately for caustic-heavy frames, repeated-tile frames and blurred frames.

## 11. Sources (all URLs listed above; read status in brackets)

- SEA-RAFT: https://arxiv.org/abs/2405.14793 [snippet]
- NeuFlow-V2: https://arxiv.org/html/2408.10161v3 [read]
- RAFT: https://arxiv.org/pdf/2003.12039 [snippet]; https://github.com/princeton-vl/RAFT [snippet]
- FlowFormer: https://arxiv.org/abs/2203.16194 [snippet]; https://arxiv.org/abs/2306.05442 [snippet]
- XFeat: https://arxiv.org/html/2404.19174v1 [read]; https://arxiv.org/pdf/2608.09519 [snippet]
- LightGlue: https://github.com/cvg/LightGlue [read]; https://arxiv.org/pdf/2306.13643 [snippet]; https://arxiv.org/html/2510.16438v1 [snippet]; https://isprs-annals.copernicus.org/articles/XI-2-2026/45/2026/isprs-annals-XI-2-2026-45-2026.pdf [snippet]
- Hailo Pi 5 benchmark: https://community.hailo.ai/t/raspberry-pi-5-with-hailo-8l-benchmark/746 [read]
- Hailo SuperPoint thread: https://community.hailo.ai/t/superpoint-based-vio-moving-from-raspberry-pi-to-hailo-npu-c-integration/17841 [read]
- Hailo Model Zoo public models: https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/PUBLIC_MODELS.rst [snippet]
- Kuhne et al. 2025 (downward VIO): https://arxiv.org/html/2509.10021v1 [read]
- Kuhne et al. 2024 (on-sensor flow): https://arxiv.org/html/2406.13345 [read]
- DeepVL: https://arxiv.org/html/2502.07726v1 [read]
- Aqualoc: https://arxiv.org/html/1809.07076 [read]; http://www.lirmm.fr/aqualoc/ [snippet]
- UW-VO: https://arxiv.org/abs/1806.05842 [read abstract page]
- Creuze 2017: https://hal-lirmm.ccsd.cnrs.fr/lirmm-01567463v1 [snippet]; https://hal-lirmm.ccsd.cnrs.fr/lirmm-01567463/document [blocked]
- Oceans 2025 Marburg: https://depts.washington.edu/uwaplopal/research/papers/Oceans2025_Marburg_Low_Cost_Visual_Mapping_and_Navigation.pdf [not parsed]
- DIVO: https://arxiv.org/abs/2607.04615 [read abstract]
- AIE-ORB-SLAM: https://repository.essex.ac.uk/40536/1/OE-V326-2025-120896.pdf [snippet]
- UFEN-SLAM: https://arxiv.org/abs/2303.17981 [snippet]
- wflow-TartanVO: https://arxiv.org/pdf/2407.13159 [snippet]
- PX4 VehicleOpticalFlowVel: https://docs.px4.io/main/en/msg_docs/VehicleOpticalFlowVel [read]; https://docs.px4.io/main/en/sensor/optical_flow [snippet]; https://discuss.px4.io/t/is-px4flow-output-raw-data-accurate/28070 [snippet]
- px4flow_node_ros2: https://github.com/masskro0/px4flow_node_ros2 [read]
- Duckietown exercise: https://docs.duckietown.com/ente/course-intro-to-drones/sensors/project/velocity-estimation-optical-flow.html [read]
- Clever optical flow gist: https://gist.github.com/sfalexrog/2efa45cfaafe4dcb3467780d399aa124 [snippet]
- MBARI Farneback: https://www.mbari.org/wp-content/uploads/Alexander.pdf [snippet]
- UKDM: https://arxiv.org/html/2504.11063v1 [read]
- Summers et al. 2025: https://www.mdpi.com/1424-8220/25/22/6966 [snippet]; https://arxiv.org/abs/2507.21715 [snippet]
- Coral review: https://arxiv.org/pdf/2502.20154 [snippet]
- Gyro-aided tracking: https://arxiv.org/pdf/1511.01508 [snippet]
- Blur-robust flow with affine RANSAC: https://arxiv.org/pdf/1603.02253 [snippet]
- Pyramidal LK notes (Bouguet): https://www.cs.ucf.edu/courses/cap4453/bouguetopticalflow.pdf [snippet]
- HornetXI: https://patuan07.github.io/files/HornetXI_Final_Report.pdf [outline only]
- RoboSub TDRs: https://robonation.org/app/uploads/sites/4/2025/07/RS25_TDR_UCDavisCyclone-compressed.pdf; https://robonation.org/app/uploads/sites/4/2026/07/RS26_TDR_IITBombay_AUV-IITB.pdf; https://robonation.org/app/uploads/sites/4/2026/07/RS26_TDR_TexasAM_Wired.pdf [not parsed; snippet]

## 12. Not found

- Any Pi 5 CPU timing for a learned optical flow model (RAFT family, NeuFlow, XFeat, SuperPoint, ALIKED, DISK) at a stated resolution.
- Any Hailo-8 timing for a flow or sparse-keypoint model.
- LighterGlue as a named paper.
- OpenVINS downward-flow usage or a ROS 2 package with gyro derotation and height scaling.
- A published underwater downward-flow benchmark with ground truth and per-condition numbers for caustics, blur and repeated tiles.
- Readable SAUVC or RoboSub velocity-without-DVL numbers.
