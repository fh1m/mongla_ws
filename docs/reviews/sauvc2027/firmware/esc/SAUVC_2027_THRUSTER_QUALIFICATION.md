# SROT ESC and custom-thruster qualification for the final Mongla build

Reviewed source: [`Compasless/srot-esc-firmware@35ba14dc82552187a7e480828ea9adf29e3837b0`](https://github.com/Compasless/srot-esc-firmware/tree/35ba14dc82552187a7e480828ea9adf29e3837b0), 2026-11-30. This is a test and implementation plan; no ESC was flashed or energized during this review.

## Release identity and what the source establishes

The repository identifies v0.4.0 as a development prerelease. The fixed-3D changes do not establish improved thrust, reversal, efficiency, or thermal performance. `docs/COMPATIBILITY.md` explicitly retains the upstream Bluejay v0.21.0 3D performance concern and states that hardware qualification is pending. Treat the exact target image and the measured ESC/motor/propeller assembly as the qualification unit.

The configurator's `upstream.lock.json` pins firmware archive SHA-256 `8f833c0ee72594d5aca2d0d8c714133ce6c6150f1d408e1b766bdd135d517452`, source commit `b0de285effa00e2010c9559fe23ba9d9d3d453be`, release v0.4.0. That artifact source is distinct from the current reviewed main SHA. A successful current-source test does not identify the flashed binary. Save both source and binary provenance, target layout, MCU, deadtime, PWM frequency, settings bytes and readback digest.

| Source evidence | Actual behavior and qualification consequence |
|---|---|
| `src/protocol/dshot.asm:60–109` | Direction/mode commands 7/8/9/10/20/21 have no handler; fixed 3D is intentional. Commands 13/14 enable/disable EDT after six consecutive repeats. |
| `src/interrupts/vectors.asm`, DShot decoding | Value 0 stops; 48 and 1048 map to zero in their respective 3D halves; active ranges are 49–1047 and 1049–2047. Verify the exact target's captured waveform and physical polarity. |
| `src/control/arming.asm:26–35,106–114` | Initial neutral qualification is approximately 300 ms in source comments; startup includes a 100 ms glitch check. Do not equate a 2 kHz DShot frame rate with 0.5 ms motor response. |
| `src/control/run.asm:160–193` | Reversal explicitly brakes and changes commutation direction at a period threshold, then runs an initial phase. No guarantee of a transmitted <60 mechanical RPM sample is provided to the Pico sign estimator. |
| `src/control/stop.asm:49–87` | Repeated startup stalls return to arming; normal stops and the repeated-stall path clear EDT enable state. Recovery requires an explicit lifecycle. |
| `src/config/defaults.inc:23,30–36` | Temperature protection defaults to disabled; startup-power defaults and EDT safety-arm defaults remain inherited policy. These values are not a custom-thruster calibration. |
| `src/core/scheduler.asm:26–36,162–189` | Default scheduler step is nominally 128 ms; temperature limit changes one PWM count per odd step, nominally 256 ms. A 55-count reduction takes about 14.08 s under that timing model once protection is active. Measure actual target timing and thermal response. |

The retained gate-driving, deadtime, commutation and bootloader logic has not been independently electrically verified. Software integrity checks are valuable, but do not certify MOSFET gate timing or thermal margin in a sealed AUV housing.

## Boundary with Hengla/Pico

Board baseline `db3004740a2a509f9cf39f7a74219f4a6fff8eae` hardcodes seven pole pairs and a 4,000 RPM scale in `src/pico/main.cpp:38–49`. Custom motors must have their poles counted or otherwise verified. A wrong pole count scales all mechanical RPM values and targets incorrectly. CAD labels such as A2212 or T200 do not establish the actual motor model, winding, pole count, propeller curve or operating voltage.

The Pico driver receives unsigned eRPM. Its current sign latch can remain in the prior direction indefinitely when no valid magnitude below 60 RPM is received. Command direction and the ESC's internal commutation-direction state are not independent observations of physical rotor direction. Do not fix this by automatically stamping desired sign onto all telemetry. Export raw magnitude, measurement age, reversal state, estimated sign and confidence/provenance; disable sign-sensitive feedback/learning when the estimate is invalid.

The board also uses one telemetry-presence timestamp for both RPM and EDT. EDT-only traffic can keep an old speed eligible for the PI loop indefinitely. Separate speed sample age from link activity before relying on closed-loop RPM. Preserve unsupported data as unavailable, not zero.

There is no production command-13 EDT enable sequence in the current Pico path: the only `sendRaw11Bit` use sends beacon command 2. Adding EDT decode fields alone therefore does not make temperature/status telemetry reliable. Implement a capability-aware enable, acknowledgement, timeout and re-enable state machine while stopped/disarmed, respecting six repeats and the ESC's reset/stop behavior. If EDT safety arm is enabled in settings, verify the corresponding startup handshake before selecting that profile.

The custom firmware scheduler supports temperature/demagnetization/status/debug information. Do not infer that every target measures voltage or current just because the Pico decoder recognizes those EDT type IDs. Map each supported field's scale, sensor location, update rate, saturation, sentinel values and reset behavior from the exact firmware. MCU temperature requires correlation with the relevant MOSFET/board hot spot using independent instrumentation.

## Qualification dataset and model

For each of the seven physical thrusters, create an immutable run manifest containing:

- Vehicle ID, physical thruster label, CAD geometry hash, controller output and direction convention, propeller variant/handedness, motor identity and pole pairs.
- ESC hardware layout/MCU/deadtime, firmware commit and HEX SHA-256, EEPROM bytes/settings hash, configurator and flasher commit, board/Pico commits and parameter snapshot.
- Water conditions, supply voltage, cable length, current measurement calibration, load-cell calibration and uncertainty, temperature sensor positions, sample clocks and synchronization uncertainty.
- Raw DShot commands, unsigned eRPM and packet type/age, inferred direction validity, thrust in newtons, bus voltage/current, measured temperature, failures and operator annotations.

Fit forward and reverse separately. A starting static model is `f_i = g_i(u_i, V, T, inflow)` with measured confidence bands and a deadzone/hysteresis description. A rotor-based approximation such as `f = k_f n|n|` is only useful after fitting its coefficient and validity domain. Static thrust, open-water thrust, and thrust in the installed hull are different experiments. Vehicle translation speed cannot be obtained from RPM alone: inflow, slip, currents, proximity and other thrusters alter the relationship.

Use a dynamic actuator model with measured delay and acceleration/reversal bounds, for example `tau_i * df_i/dt + f_i = g_i(u_i, ...)` within a qualified regime. Do not force a first-order fit through stalled startup or reversal discontinuities. Publish those phases separately with the allocation/control limits they impose.

The final geometry is ideally rank six with seven motors, but has axis-dependent single-failure losses. Use the measured directional force bounds and reversal delay in allocation feasibility and stopping-distance analysis. A theoretical full-rank matrix does not establish the ability to hold depth or brake from the planned task speed.

## Required experiments and acceptance evidence

| Experiment | Record and judge |
|---|---|
| Target and boot identity | Read each channel independently; match exact layout, MCU and deadtime; record binary/settings readback. Reject unknown or incompatible identities without force options. |
| Zero/start/polarity | Confirm both neutral representations and stop, startup threshold and delay, signed force direction, repeated starts from rest, no motion during programming/reconnect. |
| Forward/reverse sweep | Several voltages and representative load/temperature points; force, current, RPM, deadzone, hysteresis, fit error and confidence intervals. |
| Reversal | Both directions at multiple speeds; measure braking and restart latency, current spikes, desync/stall rate, sign-estimate validity and telemetry gaps. |
| Command loss and reset | Silence, corrupted frames, controller task stall, ESP32/Pico/ESC reset, kill assertion/restoration. Scope last valid command to physical electrical stop and observe restart policy. |
| Blocked/partially loaded rotor | Bounded bench procedure with independent current/temperature monitoring; stall counter/retry behavior and final state. Do not infer this from software tests. |
| Thermal behavior | Exact enclosed/cooling arrangement, realistic duty cycles, sensor-to-hotspot relationship, protection enabled/disabled identity, derating dynamics and post-stop temperature. |
| Simultaneous operation | Seven motors plus cameras/compute under supply transients; DShot error/CRC rates, camera resets, IMU corruption, power margin and ground bounce. |
| Reinstallation | Verify physical label→output→positive force after wiring/ESC/motor swaps. Reuse neither calibration nor polarity solely by channel number. |

Acceptance limits must be selected from the motor/ESC electrical limits and mission stopping/holding requirements before running the experiment. Never declare a pass simply because every row produced data. Preserve failed runs. Thermal, electrical and reversal acceptance remain pending until measured.

## Scoped implementation work

1. Add a qualification manifest/data schema and offline plots for thrust/RPM/current/temperature, dynamic delay and uncertainty. Bind results to exact artifacts and physical units.
2. Coordinate per-thruster pole pairs, speed/sign validity and independent EDT ages with the board protocol. Keep compatibility explicit; do not reinterpret old fields silently.
3. Add EDT capability and lifecycle diagnostics with controlled command sequencing; expose real supported values only.
4. Add reproducible exact-target release/build records and verify the programmed target matches the accepted profile.
5. Evaluate a thermal/reversal policy change only after data reveals the needed bound; preserve gate timing and bootloader checks. A higher PWM frequency or arbitrary temperature threshold is not a performance fix.

## Verification performed in this review

`python3 -m unittest discover -s tests -v`: **34 tests passed**. These exercise compiler/HEX/source-policy fixtures and checks; they do not simulate the complete 8051 motor-control system or verify physical hardware. No new full target build, flash, oscilloscope capture, load-cell measurement, thermal run or water test was performed.

Primary references: [source tree](https://github.com/Compasless/srot-esc-firmware/tree/35ba14dc82552187a7e480828ea9adf29e3837b0), [upstream Bluejay v0.21.0 release](https://github.com/bird-sanctuary/bluejay/releases/tag/v0.21.0), [Fossen model structure](https://www.fossen.biz/html/marineCraftModel.html). Firmware source and measurements on this assembly take precedence over analogous commercial thruster curves.
