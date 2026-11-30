# Existing owner updates and new issue drafts

## 1. Calibration mutex miss reverses calibrated motor direction while armed

Target: Compasless/srot-control-board (new issue)

## Reproduced on current main and recovered proposal

Main: `db3004740a2a509f9cf39f7a74219f4a6fff8eae`. Recovered 64-file proposal: exact tree `de061a532ff6f81719537b8e92acb2fe0153ec9d`, handed off in [fh1m/mongla_ws#512](https://github.com/fh1m/mongla_ws/pull/512). Both are full target-build verified in the 1 December 2026 audit; neither was operated on hardware.

`src/tasks/task_control_loop.cpp:136–145` uses `detected = have_cal ? g_state.cal.motor_dir[i] : 1`. A temporary calibration mutex miss substitutes +1 for a previously validated −1 motor direction while leaving the arm state true.

The supplied `probes/run_calibration_lock.py` compiles the exact `LoopIn`/`readInputs()` excerpt with the real mixer and thrust-trim modules. It initializes calibration direction −1 and parameter direction +1, samples successfully, then holds the calibration mutex and samples again. Under unchanged +0.2 demand, the actual mixer changes DShot247 (reverse band) to1248 (forward band), still armed, in both main and the recovered proposal. JSON evidence pins the source and excerpt SHA256. This is a software fault injection; no physical thrust or timing was measured.

## Required behavior

- Publish and consume a coherent versioned calibration/direction snapshot.
- A mutex miss cannot invent a default direction or silently switch polarity.
- If no validated calibration snapshot has ever been acquired, output stays inhibited and reports why.
- If an established snapshot expires or configuration changes, follow an explicit fault/reauthorization policy.
- Do not use a zero direction as the sole safety fix: `mixer::oneToDshot()` can still emit armed idle when `MOT_SPIN_ARM>0`.

## Acceptance

Exercise first-snapshot failure, a single miss, repeated contention, all negative calibration signs, both `MOT_n_DIRECTION` polarities, concurrent parameter changes, and recovery. Verify unchanged DShot direction or an explicitly commanded disarmed stop, plus no test/maneuver bypass.

Related: [#48](https://github.com/Compasless/srot-control-board/issues/48) owns defaults/NVS reset polarity; [#75](https://github.com/Compasless/srot-control-board/pull/75) owns producer freshness/output watchdog. This is a distinct transient contention path, not a duplicate defaults-reset issue.

Artifacts: `SCHEDULING_AND_OUTPUT_FAULTS.md`, `probes/calibration_lock.cpp`, `probes/run_calibration_lock.py`, `probes/calibration_lock_results.json`.


## 2. Build manifest falsely attributes externally supplied assembler to the Windows archive

Target: Compasless/srot-esc-firmware (new issue)

`tools/build.py:77–90` in `35ba14dc82552187a7e480828ea9adf29e3837b0` always writes the fixed Windows ASEM archive SHA256, even when `--assembler` supplies another executable or wrapper. This was observed during a complete unchanged-source build of all 1,008 targets using the official Linux ASEM-51 distribution under private qemu-i386. Every expected image fingerprint and fixed 3D policy check passed, but the manifest's assembler provenance was wrong.

A bounded two-file proposal is supplied in `patches/esc_assembler_provenance.patch`: record the executable entrypoint basename and SHA256, distinguish verified bootstrap from caller-supplied entrypoints, and leave archive provenance unset for the external path. A wrapper hash must not claim identity of every downstream executable it launches.

Validation: all 37 unit tests passed (34 existing plus 3 new provenance/package tests), followed by a complete A_H_5_48 rebuild using the patched builder with unchanged expected image fingerprint/policy. Firmware sources, protected-source checks, fixed 3D behavior, layout selection and flashing are unchanged. The main tree separately built and checked all 1,008 targets.

The audit's actual Linux ASEM/qemu/archive/wrapper hashes are retained in `evidence/esc_actual_toolchain_provenance.json`; do not relabel the unmodified original manifest as correct. Native Windows default build was separately attempted and blocked on Linux; this is not evidence that native Windows CI ran. No hardware qualification is claimed.

Related vehicle qualification: [fh1m/mongla_ws#510](https://github.com/fh1m/mongla_ws/issues/510); prior doc handoff [fh1m/mongla_ws#513](https://github.com/fh1m/mongla_ws/pull/513).


## 3. Complete target-build evidence for main and recovered proposal

Target: Compasless/srot-control-board#42

The 1 December 2026 deep audit successfully compiled/linked all 3 declared board targets on current main `db3004740a2a509f9cf39f7a74219f4a6fff8eae` and independently on recovered proposal tree `de061a532ff6f81719537b8e92acb2fe0153ec9d` ([Mongla#512](https://github.com/fh1m/mongla_ws/pull/512)). Both flasher targets also passed. This is actual compiler/linker/image-generation evidence, not Copilot review status or host syntax checks.

| Tree/target | Static RAM bytes | Reported program bytes |
|---|---:|---:|
| main ESP32 | 80012 | 936081 |
| recovered ESP32 | 81252 | 939733 |
| main/recovered Pico2 | 9308 | 44108 |
| main second-board | 44080 | 758601 |
| recovered second-board | 44080 | 758765 |
| flasher normal | 21792 | 273821 |
| flasher diagnostic | 21800 | 276605 |

PlatformIO6.2.0 resolved espressif32 6.13.0 from ^6.9.0, ArduinoESP32 2.0.17/package3.20017.241212+sha.dcc1105b, XtensaGCC8.4.0; Pico resolved platform-raspberrypi caa384a…, arduino-pico50815827…, pico-bidir-dshotb46f543…, ArmGCC16.1.0. Full hashes/versions, logs, commands, dependencies, warnings and firmware artifact digests accompany `verification.json`. ESP32 emits an unsupported GCC diagnostic-option warning in `mavlink_bridge.h`; builds still pass. Declared target success does not cover the non-default RMT fallback configuration.

Pin resolved dependencies and reproduce this matrix in target-build CI. The original broad review did not establish actual installed images; these builds still do not prove scheduling deadlines, kill timing, camera skew or water stability. Source gate findings and physical acceptance matrix are in `SCHEDULING_AND_OUTPUT_FAULTS.md`.


## 4. Actual output-task reproduction on current main and recovered tree

Target: Compasless/srot-control-board#75

The new offline probe executes the complete unchanged `Task_DShot_RMT` translation unit with explicit clock/RTOS/I/O mocks. Both current main db3004740a2a509f9cf39f7a74219f4a6fff8eae and recovered tree de061a532ff6f81719537b8e92acb2fe0153ec9d continue sending stale armed demand when the control producer stops or the thruster mutex becomes unavailable.

Each of 4 runs captured 2,501 armed nonzero send() calls over 0–5000 simulated ms; 2,376 frames followed setting authoritative `g_state.control.armed=false` at 250 simulated ms. The last command remained raw 600, armed. The recovered snapshot-disarm gate does not fix this because it reads the cached thruster snapshot. The Pico command-reception timeout is continually refreshed by these new frames.

Keep this PR as owner. Artifacts: `probes/frozen_output.cpp`, `run_frozen_output.py`, `frozen_output_results.json` with full source hashes. The nominal2 ms spacing is test clock progression, not measured MCU timing. All three current-main and recovered target builds pass, but this does not mean the separate [#75](https://github.com/Compasless/srot-control-board/pull/75) patch itself has been built or bench-qualified.

Preserve a demand-publication generation/sequence updated atomically with the demand. Qualify a wall-time maximum in addition to iteration counts; control and output tasks can stall together during NVS/cache pauses. Define latched kill/reset recovery and reject prior-epoch commands. Also review control/calibration mutex failures that default maintenance/pre-arm decisions to false rather than refusing unknown state. No automatic armed-resume policy is assumed.


## 5. Resolved BNO library confirms blocking recovery and UART error output

Target: Compasless/srot-control-board#51

The full ESP32 build resolved Adafruit BNO08x 1.2.7. Its actual source now resolves the prior uncertainty:

- `src/Adafruit_BNO08x.cpp:286–300`: up to 5 reset-write attempts with 30 ms waits; after a successful reset write, `delay(300)`.
- `src/sh2.c:1744–1753`: reset-notification service loop with ADVERT_TIMEOUT_US=200000.
- Address detection can fail at Adafruit_BNO08x.cpp:113–115 before the reset path; not every failed begin call necessarily takes300 ms. Actual I2C/WCET still needs tracing.
- That early failure also calls `Serial.println("I2C address not found")`. In this application Serial is the MAVLink UART and the call is made from the sensor task. CORE_DEBUG_LEVEL=0 does not suppress this explicit call; it violates the single-UART-owner rule and can mix unframed text with MAVLink during sensor faults.

Keep [#51](https://github.com/Compasless/srot-control-board/issues/51)/#60 as the scheduling owners: independent time-based leak/depth sampling, bounded nonblocking recovery with backoff, no synchronous diagnostics on the flight UART, and acquisition/progress timestamps. `Task_SensorRead` initializes its periodic wake anchor before startup and can run catch-up iterations after startup/recovery; explicitly reset/skip missed releases. The audit's actual resolved dependency hashes and scheduler/interrupt acceptance tests are packaged; physical latency is unmeasured.


## 6. Installed identity and PIO initialization remain separate from successful builds

Target: Compasless/srot-control-board#67

All declared board targets now compile on both main and recovered proposal. This does not close [#67](https://github.com/Compasless/srot-control-board/issues/67). ESP32 AUTOPILOT_VERSION identifies Hengla v0.2.0/behavior revision, with constant HENGLA custom version and UID0; it cannot identify the installed binary or accepted hull/configuration. Pico packets carry no boot nonce, protocol version or binary identity. Core1 emits telemetry independently of Core0 output progress and echoes last accepted command, not last PIO-applied command.

The resolved pico-bidir-dshotb46f543 library exposes initError() and can return after PIO resource allocation failure. `initDrivers()` never checks it. Current eight bidirectional channels consume four state machines on PIO0 and four on PIO1; the proposed camera-trigger subsystem must reserve resources and fail initialization/arming explicitly on conflict. Camera timing must not rely on source comments or successful compilation.

Current custom ESC source still waits for a neutral arming counter and returns to arming after repeated stalls. It also disables its independent hardware watchdog in core/startup.asm:15–16; RC loss is handled by interrupt/software paths. Verify real reset/kill behavior and stop/rearm timing, including watchdog reset and ESC power restoration, before accepting a mission. Do not add an automatic thrust retry without owner-reviewed reauthorization.

Acceptance: observed image/settings/configuration digests and boot epochs; seven-slot physical map; applied-output generation/progress; bounded stop; explicit refusal on required component reset, loss or mismatch; no silent armed recovery. Existing [Mongla#509](https://github.com/fh1m/mongla_ws/issues/509)/#510/#511 retain RPM/thruster/commissioning ownership.


## 7. Complete1008-target source build and remaining physical qualification

Target: fh1m/mongla_ws#510

New deep-build evidence: every one of 1,008 targets from Compasless/srot-esc-firmware@35ba14dc82552187a7e480828ea9adf29e3837b0 assembled and passed full-image fingerprint plus machine-code fixed 3D policy checks. Runtime105.65 s at 2 jobs. The author’s complete Linux ASEM-51 distribution was SHA256/author-MD5 verified and executed via privately extracted Debian qemu-i386; native Windows default build was separately attempted and reports its Linux platform blocker.

Preserved: full1008-target build manifest, per-image SHA256 list,6,504,713-byte generated package, exact commands/logs, actual toolchain/archive/wrapper hashes. The unchanged build manifest falsely records the Windows archive hash for external assemblers; a sidecar explicitly corrects provenance and a bounded tested two-file patch is supplied. Do not claim the wrong original archive digest as the assembler used.

The built code still has neutral/rearm and interrupt-driven loss paths, and explicitly disables the ESC hardware WDT. All-image assembly/fingerprint checks establish software integrity, not loaded thrust, direction/pole count, commutation robustness, brownout/reversal/current/thermal limits, or water qualification. Keep those physical tests open.


## 8. Configurator and flasher build/UI blockers resolved in isolated software audit

Target: fh1m/mongla_ws#511

The1 December deep audit now completed the previously blocked software checks:

- srot-esc-configurator@3c3f7bb84d706e8bf0c0262f920a25f94c00e15f: `npm ci --ignore-scripts`, production build, all 7 protocol tests and the complete simulated Chromium browser QA pass. Browser QA covers connect,4 slots, local flash/verification, fixed 3D settings save, checksum rejection, download, responsive layout and disconnect. Playwright1.56.1/Chromium141.0.7390.37 was provisioned privately; no real serial devices were requested.
- srot-esc-flasher@c30b843be4f7ffdf4eddaf360af30e1237712d01: both esp32_4way and esp32_4way_diag fully compile/link, RAM21792/21800 bytes and flash273821/276605 bytes.

Exact logs, dependencies, commands and firmware hashes are retained. The first browser attempt's missing-runtime failure is also retained and clearly superseded by the successful provisioned run. This resolves software build/UI evidence only. The configurator's four local slots still need mapping into the final seven-slot vehicle commissioning record; physical layout identity, serials, readback/power-cycle persistence and installed-image manifest remain unmeasured. Related handoffs: [#513](https://github.com/fh1m/mongla_ws/pull/513) and [#514](https://github.com/fh1m/mongla_ws/pull/514).
