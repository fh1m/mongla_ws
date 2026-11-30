# Installed identity and hardware decisions for the final Mongla

Submission date: **1 December 2026, Asia/Dhaka**. This is a proposed extension of existing release and commissioning work, not a record of measurements on Kutum. The actual vehicle was not connected to this audit. Source baselines: host `b112893ee5ae35587038a8e892e27bb26b6c735c`, recovered host PR508, board `db3004740a2a509f9cf39f7a74219f4a6fff8eae`, and the recovered board tree `de061a532ff6f81719537b8e92acb2fe0153ec9d`.

## 1. Extend the existing manifest and device owners

`kutum/release_manifest.py` already records the activated commit, required board behavior revision, model/calibration hashes, hull geometry and package/runtime versions. PR508 extends persistent deck provenance. `kutum/doctor.sh` already checks undervoltage/thermal indicators, CPU configuration, Hailo service and runtime/firmware agreement. These are useful existing implementations. Do not add a second release registry or claim those checks are absent.

What is still needed is an observed, boot-scoped identity for the **installed chain** and the configuration actually accepted at runtime. A required firmware floor is not the installed binary digest. A model selection name is not the effective loaded HEF hash. A calibration file's identity is not proof it belongs to the camera that was opened. A fresh telemetry envelope is not proof every contained sensor value was newly acquired.

Owners: [#96](https://github.com/fh1m/mongla_ws/issues/96), [#482](https://github.com/fh1m/mongla_ws/issues/482), [#501](https://github.com/fh1m/mongla_ws/issues/501), [#502](https://github.com/fh1m/mongla_ws/issues/502), [#504](https://github.com/fh1m/mongla_ws/issues/504), [#511](https://github.com/fh1m/mongla_ws/issues/511). Extend those records rather than creating six competing identities.

| Component | Required observed record | Owner and acceptance |
|---|---|---|
| Kutum | Host/board revision, OS/kernel, active commit/tree and dirty status, ROS/RMW, CPU governor, voltage/thermal history during run | Existing release/doctor tools; a full-load trace belongs to #522. A one-time preflight does not prove sustained behavior. |
| Hailo-8 | Actual device model/identity where available, driver/runtime/firmware, effective HEF and metadata hashes, input shape/quantization, scheduler mode and owner | Existing Hailo device manager and model loader; #504. Do not open a second direct device session beside active inference to collect identity. |
| Each front camera | Physical unit label, serial if exposed, stable USB topology, bridge/firmware, negotiated pixel format/resolution/rate, lens/focus, actual exposure/gain, crop, calibration digest | Camera owner, #515/#516/#523. Two identical modules cannot be distinguished by VID/PID alone. Re-enumeration must not exchange left and right. |
| Downward camera | Same identity and optics fields; explicitly free-running, with its own acquisition-time uncertainty and body extrinsics | #515/#519. Never assign a front-camera trigger counter to this stream. |
| Srot/Hengla ESP32, Pico and second board | Exact image/build manifest, backend, protocol/capabilities, required versus reported behavior revision, boot nonce/reset reason, accepted configuration generation | #96/#501/#503 and firmware handoff. The present constant custom-version string/zero UID does not prove an exact binary. |
| Seven ESC/thruster stations | Physical harness/channel/CAD map, ESC MCU/layout, installed image/readback digest, 3D mode and settings readback, pole count, physical direction, signed force curve and limits | #511, board#82, #509/#510. Four flasher channels are a temporary bank, not the final vehicle map. |
| Sensors and payload | Part identity, calibration/extrinsics, acquisition epoch and per-family age; payload role and uncertain operation outcomes | Existing manager and operation contract. A cached ACK or advertised capability cannot authorize a new payload action. |

Use a manifest with separate `configured`, `accepted`, `observed` and `qualified` fields. Unknown values remain null with a reason. A capability may be used only if the required fields for that capability are qualified; unrelated optional sensors need not block all operation. Compare immutable record IDs at mission admission, on device reopen and on generation/boot changes. Preserve the last record for diagnosis, but invalidate its authority when its source restarts.

Read identity through the existing serial/device owner. Passive sysfs and OS inventory can run independently; serial probing can reset a board and is not passive. [#20](https://github.com/fh1m/mongla_ws/issues/20) already owns ambiguous CH340 selection. No new collector should bypass that ownership.

## 2. Hardware changes with a concrete purpose

| Proposal | What it buys | Decision and measurable acceptance |
|---|---|---|
| Independent downward range/altitude sensor | Removes the hand-entered pool-depth assumption from optical-flow scale and provides a floor-clearance observation | Existing [#50](https://github.com/fh1m/mongla_ws/issues/50), board#79. Verify minimum range, beam footprint, tilt, sloped-floor behavior, interference and timestamping at actual mission heights. Pressure measures depth below the surface, not distance above the floor. |
| Qualified trigger driver and exposure feedback/test access | Measures stereo skew and trigger-to-exposure delay instead of inferring synchronization from USB arrival | Existing board#44/#80 and #515/#523. Confirm the exact DECXIN bridge input levels, pulse width, polarity, mode and output feedback before choosing pins or level translation. No electrical values are inferred from the AR0234 sensor name. |
| Power/USB/thermal instrumentation and suitable power distribution | Exposes throttling, camera resets and Hailo starvation under full load | #522/#96. Measure voltage at the Pi and camera rails during startup and thruster load/reversal; record USB topology and negotiated links, dropped frames, undervoltage flags and thermal state inside the closed housing. A powered hub is a candidate only after power and link budgets are measured. |
| Independent final output inhibit and accessible test points | Stops power/output despite a stalled upstream control producer | Existing board#41/#75 and kill work. Verify physical wiring, pull state, reset behavior and stop/rearm policy. Firmware receive watchdogs cannot prove producer progress if another task keeps retransmitting an old demand. |
| DVL, if budget and packaging permit | Adds an independent metric body-velocity observation when visual texture/visibility is poor | Optional comparison, not a prerequisite to buy. Verify bottom-lock range, beam clearance, acoustic coexistence, timing, power and body transform. A DVL does not itself provide global position or task identity. |

The current Blue Robotics Ping page specifies a 0.3 m minimum range and 25-degree beam, so it may be blind during a close floor approach. Its power supply must allow the specified 900 mA peak even though typical draw is much lower. A geometry-aware validity state must cover that blind zone; never carry the last range forward as a new observation. The manufacturer is the source for these values, not an old issue's price or range claim. [Primary specifications](https://bluerobotics.com/store/sonars/echosounders/ping-sonar-r2-rp/).

For an optional Water Linked A50 comparison, the manufacturer's current standard specifications include adaptive 4–15 Hz updates and a 35 W startup maximum despite a 4 W average. Budget the transient and verify the exact purchased variant; velocity resolution is not accuracy. [Primary documentation](https://docs.waterlinked.com/dvl/overview/), [manufacturer product specifications](https://www.waterlinked.com/shop/dvl-a50-1248).

Raspberry Pi's documentation distinguishes the Pi5 peripheral USB allowance with different detected supply capabilities: 600 mA with a 3 A supply versus 1.6 A with the recognized 5 A supply. This is not a measurement of the custom vehicle supply. Check the actual configuration and rail behavior, especially when cameras and a hub are added. [Primary documentation](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html).

## 3. Budget bytes and exposure before chasing advertised FPS

Raw payload rate is `width × height × bytes_per_pixel × fps`. For an explicitly hypothetical pair of 1280×720 YUYV streams at 60 fps, each is 110.592 MB/s and the pair 221.184 MB/s. A 640×480 mono8 stream at 60 fps adds 18.432 MB/s. At 120 fps for both front streams, their payload alone becomes 442.368 MB/s. These are arithmetic examples, not the DECXIN or GXVISION negotiated modes, and exclude USB framing, host copies and processing.

Measure the actual bridge formats and compression paths. MJPEG reduces wire traffic but adds variable decoding cost and may change image quality; raw mono/color planes may be preferable only if transport and CPU budgets fit. Sensor maximum FPS, USB FPS, decoded FPS, inference FPS and decision rate are different quantities. Start with a measured mode and raise rates only when deadline/coverage budgets survive the full mission load.

The provisional 160–200 mm stereo baseline from the prior CAD review remains a design range; 180 mm is not a certified optimum. The disparity-only relation `sigma_Z ≈ Z² sigma_d/(fB)` explains the tradeoff. Lens uncertainty, port refraction, left/right skew, extrinsics and target texture must be added to the error budget. A larger baseline improves far-range triangulation while increasing close-range disparity and potentially reducing useful overlap. Finalize baseline and port geometry against the actual target range envelope and wet calibration, using [#523](https://github.com/fh1m/mongla_ws/issues/523).

Near the principal point, for relative transverse speed `v_perp`, range `Z`, focal length `f` and angular speed magnitude `omega`, a local image-motion approximation is `pixel_rate ≈ f(v_perp/Z + |omega|)`. A tolerated skew contribution `epsilon_px` suggests `|delta_t| <= epsilon_px/pixel_rate`. Away from the image center, use the full calibrated projection Jacobian over the actual target region; the simple expression is not a conservative bound for every off-axis point. This is a design calculation to be checked against motion and scope measurements, not a guaranteed camera timing specification.

## 4. Physical evidence still unavailable

No actual installed binary, serial identity, negotiated camera mode, pin voltage, exposure skew, bus saturation, power transient, mechanical clearance under load, signed thrust, buoyancy, inertia, acoustic performance or water trajectory was measured in this continuation. Complete target builds and software reproductions narrow the work, but do not close these gates. Store the eventual measured records with the exact release and configuration generation so the same mission can be reproduced.
