# Final Mongla: firmware integration contract for SAUVC 2027

Status: implementation and verification plan, 2026-11-30. This document does not assert that a proposed interface is implemented or that the vehicle is qualified. The final build has seven thrusters, including the two added roll thrusters. Water testing is expected in approximately one week.

## 1. Evidence and current capabilities

The reviewed board baseline is [`Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae`](https://github.com/Compasless/srot-control-board/tree/db3004740a2a509f9cf39f7a74219f4a6fff8eae). SROT is the hardware; Hengla is the firmware in this repository. An open PR or recovered patch is not deployed behavior.

| Capability | Actual baseline evidence | Consequence |
|---|---|---|
| Eight output slots | `include/config.h:117`; `shared/thruster_link_proto.h:19` | Preserve wire compatibility while explicitly mapping seven installed motors and one disabled slot. |
| Fixed eight-thruster mixer | `src/control/mixer.cpp:23–37` | The current four-horizontal/four-vertical matrix does not represent the final seven-motor CAD. |
| Pico DShot outputs | `src/pico/main.cpp:31–42`: GP6–13, DShot300, 1 Mbaud interprocessor link, GP15 HIGH hard stop, 150 ms command timeout, seven pole pairs | These are source constants, not measurements of the installed motors or wiring. |
| Companion link | `include/config.h:53–58`: MAVLink over UART0 at 115200 | All new streams must fit a measured aggregate link budget. |
| Incoming messages | `src/comms/mav_commands.cpp:747–787`: heartbeat, parameters, commands, mode, manual control | No production `TIMESYNC`, `CAMERA_TRIGGER`, `LANDING_TARGET`, `VISION_SPEED_ESTIMATE`, `VISION_POSITION_ESTIMATE`, `ODOMETRY`, or optical-flow consumer was found. |
| Camera function metadata | `include/config.h:315`, `SROT_SERVO_FUNC_CAMERA = 5` | A stored identity is not a timed trigger implementation. |
| Standard telemetry | `src/comms/mav_stream.cpp:651–668`: attitude and IMU at 10 Hz by default; requested intervals floored at 20 ms | This is not an acquisition-stamped high-rate inertial stream for tightly coupled visual-inertial estimation. |
| TX admission | `src/comms/mavlink_bridge.cpp:76–86` drops a whole packet when the TX buffer cannot fit it | New traffic needs priority, accounting, loss counters, and reserved command/ACK capacity. |
| RPM information | `src/pico/main.cpp:128–141,241–250,300–318` | Magnitude is measured; sign is inferred. ESC presence and RPM sample freshness are currently conflated. |

The recovered 64-file board patch does not modify `src/pico/main.cpp`, `src/control/mixer.cpp`, or `src/control/arming.cpp`. It therefore does not resolve the final geometry, RPM sign, or EDT freshness findings below. It must be reviewed and built separately from this baseline.

## 2. Release blockers and existing work to reuse

Keep existing issues and PRs as the implementation owners. Update them with final-build evidence instead of creating competing fixes.

| Existing work | Required reconciliation |
|---|---|
| Issues [#46](https://github.com/Compasless/srot-control-board/issues/46), [#82](https://github.com/Compasless/srot-control-board/issues/82), PRs [#39](https://github.com/Compasless/srot-control-board/pull/39), [#84](https://github.com/Compasless/srot-control-board/pull/84) | Replace the old five-DOF premise with the final seven-thruster, ideal rank-six geometry. Validate bounded force authority and physical channel signs. |
| Issues [#44](https://github.com/Compasless/srot-control-board/issues/44), [#80](https://github.com/Compasless/srot-control-board/issues/80), [#76](https://github.com/Compasless/srot-control-board/issues/76) | Use the purchased DECXIN AR0234 pair, boot-scoped trigger association, acquisition timestamps, and measured clock uncertainty. The old OV9281 stereo description is superseded. |
| Issue [#62](https://github.com/Compasless/srot-control-board/issues/62), PR [#4](https://github.com/Compasless/srot-control-board/pull/4) | Separate ESC-presence age from RPM-sample age; preserve supported EDT data with individual validity. Add an EDT enable/ack/recovery lifecycle. |
| Issue [#6](https://github.com/Compasless/srot-control-board/issues/6) | Route joystick ARM and ARM_TOGGLE through the same admission gate as command ARM. Baseline `mav_commands.cpp:238–243` directly calls `setArmed`; recovered code retains the bypass. |
| Issues [#41](https://github.com/Compasless/srot-control-board/issues/41), [#56](https://github.com/Compasless/srot-control-board/issues/56), [#67](https://github.com/Compasless/srot-control-board/issues/67), PR [#75](https://github.com/Compasless/srot-control-board/pull/75) | Kill restoration, leak configuration, controller/output watchdogs, and ESC/Pico reset recovery remain distinct water-test gates. A heartbeat is not proof that the output task is healthy. |
| PRs [#5](https://github.com/Compasless/srot-control-board/pull/5), [#11](https://github.com/Compasless/srot-control-board/pull/11), [#17](https://github.com/Compasless/srot-control-board/pull/17), [#18](https://github.com/Compasless/srot-control-board/pull/18) | Coordinate time sync, optical flow, baud, and target ingestion with the host. Review together; their existence does not establish a working feedback loop. |
| Mongla issues [#501](https://github.com/fh1m/mongla_ws/issues/501), [#502](https://github.com/fh1m/mongla_ws/issues/502), [#503](https://github.com/fh1m/mongla_ws/issues/503), [#504](https://github.com/fh1m/mongla_ws/issues/504) | Reuse coherent configuration generations, measurement provenance, typed operation outcomes, and loaded-model/calibration identity across the new interfaces. |

### Newly reproduced RPM problems

The accompanying `reproduce_rpm_evidence.py` compiles exact source fragments from this board baseline with a fake packet producer; it opens no serial port. The result is in `rpm_evidence.json`.

1. `signedRpm()` adopts a new sign only when the received magnitude is below 60 mechanical RPM. A positive-sign state followed by 10,000 reverse-command samples at unsigned 800 RPM still reports **+800 RPM**. A later zero sample permits the sign to change. This demonstrates an unbounded stale-sign state, not the true rotation of a physical motor. Immediate sign changes based on the command would also fabricate a measurement.
2. After one RPM sample, 100 temperature-only EDT packets over ten seconds keep the old filtered RPM eligible for PI integration. The same `s_last_tlm_ms` is updated by both ERPM and all recognized EDT types. An EDT packet proves link activity; it does not refresh rotor speed. This extends existing #62 beyond a simple 500 ms hold.

Required representation: raw unsigned eRPM, configured pole pairs, RPM acquisition time/sequence, ESC-presence time, direction estimate with provenance and validity, reversal phase, and per-value health. Controller feedback, thruster-curve learning, and fault detection must reject speed or sign that is stale/unknown. An optional ESC commutation-direction status is useful but must not be advertised as independent physical rotor-direction measurement. Define behavior for missing low-speed samples and for a restart in either direction.

## 3. Seven physical thrusters, eight transport slots

Use the CAD analysis's machine-readable geometry and hash. The CAD gives an ideal six-by-seven allocation matrix of rank six. Its coordinates use a construction datum and arbitrary CAD-axis signs; they do not identify the vehicle's forward/down axes, center of mass, output numbers, or propeller force polarity.

Each installed unit needs a record containing physical label, CAD occurrence, controller output slot, Pico GPIO, ESC hardware identity, propeller handedness, motor pole count, verified positive-force direction, force limits in both directions, and calibration artifact hash. The unused eighth slot is explicitly disabled in normal control, testing, detection, tuning, telemetry expectations, and failsafe allocation. Do not require a nonexistent eighth ESC to pass arming, and do not report it as a failed installed motor.

For a verified body frame and center-of-mass origin, construct each column as

\[
B_i = \begin{bmatrix} d_i \\ (r_i-r_G)\times d_i \end{bmatrix},\qquad
\tau=Bf.
\]

Use force in newtons, moment in newton-metres, and a documented ordering. A matrix with metre and dimensionless rows needs a physically chosen task-weight/length scale before reporting condition number. A raw condition number alone is not a controllability certificate. Solve the bounded allocation problem with measured asymmetric limits and slew/reversal constraints, return the achieved wrench and residual, and feed saturation back to controllers. PRs #39/#84 should share the same seven-motor profile and tests with Mongla.

Removing the sole longitudinal-axis motor or either of the two lateral-axis motors reduces ideal rank to five in the reviewed CAD. Removing any one of the four remaining-axis motors retains algebraic rank six; this says nothing about useful bounded authority. Do not promise arbitrary single-thruster-failure operation. A failed unit must trigger the validated degraded mission or abort policy and a fresh feasibility calculation.

## 4. Camera trigger and clock contract

### Physical scope

The front pair is two DECXIN AR0234 USB global-shutter modules in a separate watertight aluminium housing. The downward GXVISION S1MO3 is a free-running monochrome USB camera inside the AUV. Both advertised frame rates are mode-dependent claims until the actual devices, formats, exposure limits, USB topology, and external-trigger mode are enumerated and measured. A sensor data sheet cannot establish the USB camera board's connector voltage or trigger semantics.

Obtain the exact module revision and connector pinout. Record trigger input thresholds, permitted voltage, ground reference, polarity, minimum/maximum pulse width, minimum period, trigger-while-busy behavior, exposure/readout overlap, and any exposure/FLASH output. Use a properly specified fanout/level translator if required. Do not connect an assumed 3.3 V GPIO to an unknown camera input. The design must also document shielding, return paths, penetrators, reset/power sequencing, and camera power/USB isolation behavior.

### Scheduling and hardware resources

Use a hardware timer or PIO to generate one deterministic trigger edge fanned to both front cameras. Capture an actual output edge or documented hardware timestamp; a timestamp when a task *asked* to toggle a pin is not sufficient. Record exposure feedback from each camera when available. Trigger control must work while propulsion is disarmed so calibration and diagnostic logging remain possible.

The current PCA9685 runs at 50 Hz (`config.h:261`) on a display/payload I2C bus and is serviced by a UI task. It is unsuitable as the precision 120 Hz stereo trigger source in this architecture.

The ESP32 default Pico backend frees old DShot pins, but GPIO0/12/15 are boot straps; GPIO34/35/36/39 are input-only. Current allocations include UART0 1/3, Pico UART 17/16, hard stop 27, sensor I2C 21/22 and INT4, UI I2C25/26, SPI18/19/23, LoRa CS5/DIO34, SD CS33, LED2, buzzer32, leak35 and ADC39/36. Treat this as a source-level conflict map, not a schematic sign-off.

Pico GP0/1 carry the link, GP6–13 carry DShot, and GP15 carries hard stop. The bidirectional DShot driver consumes four state machines on each of PIO0 and PIO1. RP2350 has a third PIO block, so PIO2 is a candidate only after confirming the actual Pico variant, SDK/driver configuration, remaining instruction memory/DMA/timer resources, and routed pins. Do not take a DShot state machine or estop pin for the camera.

### Identity and lifecycle

The following are logical interface names, **not allocated MAVLink command numbers**:

| Operation/stream | Required meaning |
|---|---|
| `trigger.configure` | Validate camera group, period, pulse width, polarity, delay and exposure mode against known capabilities; accept only with trigger stopped and vehicle in the permitted configuration state. Return effective values and a configuration generation. |
| `trigger.start` / `trigger.stop` | Idempotent operations with requester identity and a queryable outcome. Stop cancels scheduled edges and reports the last emitted sequence. Define lease expiry separately from propulsion disarm. |
| `trigger.status` | Boot/session ID, active generation, actual state, requested and effective rate, pulse count, last event, overflow/drop counts, clock health and stop reason. |
| `trigger.event` | Boot/session + generation + sequence, hardware edge time, group/camera identity, exposure feedback if observed, clock domain, validity/uncertainty. |
| `clock.status` | Offset, drift, fit age, round-trip quality, uncertainty, restart/reset counters. |
| `nav.observation` / `nav.status` | Explicit measurement frame, acquisition time, covariance/quality, age, reset generation, validity and rejection reasons; initially shadow-only. |
| `operation.query` / `operation.cancel` | Query/cancel the accepted operation belonging to an explicit owner/session; never cancel a newer unrelated movement. |

Keep existing `MAV_CMD_SROT_MOVE=31000`, movement enum ordering, flight modes, relay base, and link defaults stable until coordinated changes are reviewed across board, Mongla and Bondor. PR #2 already flags overlapping proposed use of 31001. The registry must check all open proposals before allocating any ID. Use standard camera/MAVLink operations when their documented semantics fit; place missing metadata in a versioned dialect. Do not encode large sequence/session IDs in float32 `COMMAND_LONG` parameters. Capability negotiation must identify dialect revision, supported operations, limits and exact firmware build before the host enables an advanced path.

Standard `CAMERA_TRIGGER` has `time_usec` and `seq`; it does not by itself identify camera, boot, configuration generation, exposure midpoint, or successful image acquisition. Add explicit metadata rather than claiming standard packets solve those problems. Never pair a later image to an earlier missing trigger merely because USB arrivals are close. Camera restart, board reboot, counter wrap, rate/exposure changes, dropped frames, ring overflow, and host reconnect must invalidate or flush the affected association state.

### Clock model and uncertainty

Use a monotonic clock relationship

\[
t_{host}=a\,t_{board}+b,
\]

estimated from repeated timestamp exchanges with bounded round-trip delay and drift. MAVLink `TIMESYNC` supplies an exchange protocol; filtering, timestamp placement and uncertainty remain implementation responsibilities. Distinguish Unix epoch from boot time and publish which domain a value uses. A Pico trigger plus ESP32 IMU adds a third clock domain: either map both into one domain or provide a measured hardware cross-timestamp. Synchronizing only Kutum↔ESP32 leaves Pico exposure timing unresolved.

Define image acquisition at exposure midpoint when exposure is known; otherwise retain a documented interval and its uncertainty. USB receipt time is a transport observation. For image motion speed `q` pixels/second, timing uncertainty contributes approximately `q σ_t` pixels. For lateral scene motion `v` and a rectified stereo baseline `B`, a first-order relative range error from left/right skew is approximately `|v Δt|/B` under the corresponding lateral-motion model. Set timing acceptance from the permitted range/reprojection error and measured dynamics; do not pick a microsecond target as proof of useful depth. Include rotational motion and underwater optics in the actual calibration/evaluation model.

## 5. Link budget and data quality

At 115200 baud with 8N1 framing, maximum serial byte throughput is 11,520 B/s before application reserve. A full unsigned MAVLink 2 `CAMERA_TRIGGER` packet is 12 payload + 12 framing bytes: 120 events/s consume 2,880 B/s. Signing adds 13 bytes per packet, raising that example to 4,440 B/s. Truncation, dialect changes and routing affect actual packet lengths; measure them.

Budget all directions separately: trigger events, acquisition-stamped IMU, pressure, ESC health, parameters, status, time exchanges, retransmission and command/ACK bursts. Current independent 50 Hz caps do not enforce an aggregate budget. Reserve control-plane capacity; expose queue residence and drops; downsample diagnostic streams first. PR #17 proposes a faster link, but both endpoints, USB adapters, wiring and error handling must be qualified together. Do not route image timing or vision observations through the four-Hz LoRa slot.

Every measurement family needs its own acquisition stamp, sequence and validity. A new heartbeat, EDT temperature sample, current-time telemetry wrapper, or host receipt must not rejuvenate an old IMU/RPM/depth observation. Publish sensor health and age separately from transport health. BNO game-rotation attitude has relative yaw; magnetometer boot alignment and later heading updates require frame/reset semantics. Downward flow without altitude/plane scale is angular motion, not metric travelled distance. Thruster RPM is not water-relative or ground-relative vehicle speed.

## 6. Vision-to-control integration

Mongla currently has gated legacy vision senders but no corresponding production board consumer. The host audit also found nonstandard semantics: `LANDING_TARGET` fields encode coast/age/clock metadata, and a `VISION_SPEED_ESTIMATE` path uses body FRD although the standard message describes local coordinates. Do not turn these paths on by treating them as standard input.

Choose a documented migration: standard `ODOMETRY` with correct parent/child frames, time domain and covariance where suitable, or a new versioned observation type. Preserve old disabled behavior until both ends negotiate the new capability. Validate finite values, frame compatibility, covariance, age, future time, monotonic sequence, source identity, reset generation, and estimator confidence before any observation can affect thrust.

Keep fast attitude stabilization on the board. Let Kutum estimate target/range and local navigation with covariance and request bounded motion/setpoints. Introduce the path in three stages: record and compare observations; shadow the derived control error with actuation disabled; enable bounded control in a separately approved vehicle profile. Losing vision must invoke the declared hold/stop/abort policy without freezing the last nonzero demand. Mission success requires measured task tolerances sustained for a dwell interval, not merely a command ACK.

## 7. Acceptance plan and implementation slices

1. **Freeze the vehicle profile:** seven physical labels, body frame, channel map, disabled eighth slot, pole pairs, direction and signed force calibration. Unit-test allocation against the CAD artifact; bench each channel individually before combined allocation.
2. **Unify safety admission:** command ARM, joystick ARM/toggle, motor test, detection and tuning share gates. Exercise kill, leak, dead companion, frozen control/output task, Pico reset, bad frames and restored power. Capture real last-valid-command→zero-output latency with a logic analyser. Existing issue/PR owners should retain these fixes.
3. **Repair RPM provenance:** introduce per-family ages and explicit direction validity, then replay missing low-speed and EDT-only packet traces using the attached reproducer as a regression seed. Test both reverse/forward transitions and all output slots.
4. **Implement trigger/clock contract:** deterministic scheduler plus status/events and host association. Scope at both camera connectors and exposure outputs under simultaneous DShot, SD, LoRa, parameter and USB traffic. Test dropped images/events, reboot and rate/exposure changes.
5. **Introduce observation transport:** shared dialect/schema tests and capability gating; record-only first. Verify frame, units, timestamp, covariance and reset identity in captured wire traces, ROS messages and logs.
6. **Pool acceptance:** calibrated stereo at several surveyed ranges and viewpoints; independent measured downward displacement at several heights; bounded approach/stop with measured residual, stopping distance and loss-of-target response. Preserve raw images, triggers, IMU, pressure, commands, allocation residual and per-ESC data for replay.

For the coming water test, release only the subset that passes its gates. A trigger design document, software test, or ideal matrix rank is not evidence of a watertight camera housing, adequate thrust, thermal margin, stable closed-loop control, or successful autonomy.

## Primary references

- [MAVLink time synchronization](https://mavlink.io/en/services/timesync.html), [common messages](https://mavlink.io/en/messages/common.html), [camera protocol](https://mavlink.io/en/services/camera.html): wire semantics, not guarantees about this implementation.
- [RP2350 documentation](https://www.raspberrypi.com/documentation/microcontrollers/microcontroller-chips.html): candidate hardware resources; routed-board availability is unverified.
- [Bidirectional DShot dependency](https://github.com/bastian2001/pico-bidir-dshot/tree/b46f54333abc30712d3ed6d0fd29ed1e686d7165): `platformio.ini:99` currently uses an unversioned Git dependency. Lock a reviewed revision and retain resource/decoder conformance tests.
- [Fossen marine-craft model](https://www.fossen.biz/html/marineCraftModel.html) and [Fossen Handbook material](https://github.com/cybergalactic/FossenHandbook): useful model structure; added mass, damping, center of mass/buoyancy and actuator data must be identified on this vehicle.
