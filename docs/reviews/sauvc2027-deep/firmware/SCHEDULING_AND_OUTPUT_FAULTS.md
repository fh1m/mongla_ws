# Firmware scheduling, output faults, and installed identity

Review date: 1 December 2026, Asia/Dhaka. Scope: SAUVC **2027**, final CAD with seven motor/propeller assemblies. The physical build, installed firmware and actual wiring were not inspected. All execution in this audit used isolated software worktrees or simulated I/O. No board, ESC, camera or thruster was flashed or operated.

## Evidence anchors and what the build proves

The authoritative board main is `Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae`. The recovered 64-file proposal has exact Git tree `de061a532ff6f81719537b8e92acb2fe0153ec9d` on that base and is handed off through [Mongla PR512](https://github.com/fh1m/mongla_ws/pull/512). It is a proposal, not the installed firmware. ESC source is `Compasless/srot-esc-firmware@35ba14dc82552187a7e480828ea9adf29e3837b0`; configurator is `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f`; flasher is `c30b843be4f7ffdf4eddaf360af30e1237712d01`.

See `BUILD_RESULTS.md` and `verification.json` for actual completed target builds, exact commands, memory reports and blockers. A compiler/linker pass proves the declared build resolves and produces an image with that dependency set. Host probes prove the exercised software behavior under stated mocks. Neither establishes installed identity, wiring correctness, physical stop time, sensor latency, schedulability, thrust or closed-loop stability.

## Two reproduced output defects

### Existing owner: board PR75 — live output task refreshes a frozen demand

`src/tasks/task_dshot_rmt.cpp:29–111` caches the demand and its `armed` flag. A failed thruster-state lock leaves the cache unchanged. A stopped control producer also leaves the shared demand unchanged. The output task keeps calling `thruster_link::send()` with that cached demand; `src/drivers/thruster_link.cpp:31–48` creates a new sequence and CRC each time. Therefore the Pico's **command-reception** timeout cannot detect a stopped **control producer**.

`probes/frozen_output.cpp` compiles the whole real output-task translation unit. It replaces only clock/RTOS and external I/O boundaries. For both main and the recovered proposal, two separate scenarios produced the same result:

| Scenario | Recorded send calls over 0–5000 simulated ms | Armed nonzero frames | Frames after authoritative control was disarmed at 250 ms | Last raw command |
|---|---:|---:|---:|---:|
| Control producer stopped; snapshot remains readable | 2501 | 2501 | 2376 | 600, armed |
| Thruster mutex unavailable after the first snapshot | 2501 | 2501 | 2376 | 600, armed |

The observed 2 ms spacing is the fixture's synthetic time advancement, **not measured hardware timing**. The recovered disarm gate examines the cached thruster snapshot's arm state; it does not repair this producer-freshness defect. Keep ownership with [board PR75](https://github.com/Compasless/srot-control-board/pull/75), with the new probe as evidence. Do not merge another independent watchdog without reconciling that proposal.

PR75's proposed sequence counter is correctly associated with the demand publication. Its cycle-count deadline still needs a qualified wall-time bound: ten iterations mean 20 ms only while the output task actually executes at 500 Hz. Both tasks can stall together during flash operations. The hardware-side link timeout and final power/kill path must remain independent, and the eventual restart policy must be explicit. A returning stale producer must not silently undo a latched kill or accept commands from a previous boot epoch.

### New distinct defect: calibration lock failure changes the motor direction

`src/tasks/task_control_loop.cpp:136–145` uses `detected = have_cal ? motor_dir[i] : 1`. This changes the physical polarity when a previously calibrated `-1` direction encounters a mutex miss. Unlike the other snapshots, this path does not retain its previous value.

`probes/calibration_lock.cpp` executes the exact production `LoopIn`/`readInputs()` excerpt and links the real mixer and thrust-trim modules. With `motor_dir[0]=-1`, `MOT_1_DIRECTION=+1` and a constant demand of `+0.2`, both main and recovered code returned:

| Condition | Effective direction | Actual `mixer::oneToDshot()` result | Armed state |
|---|---:|---:|---|
| Calibration lock acquired | −1 | 247, reverse band | true |
| Next calibration lock misses | +1 | 1248, forward band | true |

This is a new contention path, distinct from [issue48](https://github.com/Compasless/srot-control-board/issues/48)'s defaults/reset paths. A focused issue draft is supplied. Acceptance must cover all negative calibration signs, both parameter polarities, first-snapshot failure, repeated misses, and recovery. Use a coherent, versioned last-known calibration snapshot with explicit validity; inhibit output if no validated snapshot exists. Simply changing the default to zero is insufficient because `MOT_SPIN_ARM` can request armed idle even for a zero normalized demand.

## What actually runs, and where it can block

The following values come from `include/config.h:329–387` and task creation in `src/main.cpp:152–169`. They are requested schedules, not measurements.

| Task | Core | Priority | Requested rate / period | Configured stack argument | Material work or blocking |
|---|---:|---:|---|---:|---|
| MAVLink | 0 | 2 | 100 Hz / 10 ms | 8192 | RX/command dispatch, telemetry, parameter persistence and ACK transmission |
| LoRa/SD | 0 | 1 | 20 Hz / 50 ms | 6144 | LoRa exchange and log/SD initialization; recovered proposal queues commands to one owner |
| UI | 0 | 1 | 30 Hz; integer tick conversion gives 33 ms | 6144 | OLED/PCA9685 on I2C1; cycle-timed LED transmission |
| Buzzer | 0 | 1 | 200 Hz / 5 ms | 2560 | Tone/event work; no high-water telemetry slot in the six-element array |
| Sensor | 1 | 6 | 500 Hz / 2 ms | 8192 | BNO085 and Bar30 on shared I2C0, calibration transactions, analog sampling |
| Control | 1 | 5 | 500 Hz / 2 ms | 6144 | Multiple timed state locks, fixed-step controllers, calibration/maneuver logic, output publication |
| Output | 1 | 5 | 500 Hz / 2 ms | 4096 | Multiple state locks, UART command/config writes, telemetry drain, slow trim update |

ESP-IDF's task-stack API uses bytes on this platform; the firmware's high-water comments call the values words. Preserve the raw numbers and resolve display units against the exact SDK before turning them into reserve percentages. `main.cpp` does not check the seven task-creation return values. `SystemState::initMutexes()` also does not validate allocation. An allocation failure needs a startup refusal and a persistent reason, not an apparently healthy board missing a safety-critical task.

The resolved ESP32 SDK configuration has a 1 kHz FreeRTOS tick, interrupt WDT enabled with a 300 ms setting, and task WDT enabled with 5 s and CPU0-idle monitoring. CPU1-idle monitoring is absent in that resolved configuration, and the application does not explicitly subscribe its control/output tasks. These SDK defaults do not prove forward progress of either task. Even a monitored idle task cannot detect a blocked control producer while other tasks and idle continue to run. See the recorded resolved dependency hashes and [Espressif's watchdog semantics](https://docs.espressif.com/projects/esp-idf/en/release-v4.4/esp32/api-reference/system/wdts.html).

### Sensor work is not a 2 ms bounded operation

The sensor task initializes `last` **before** BNO085 and Bar30 startup (`task_sensor_read.cpp:23–33`). `vTaskDelayUntil()` advances an absolute previous wake time; when already late it does not block. This can produce catch-up iterations after startup and recovery. The count depends on actual execution and blocking, which were not measured. Reset the periodic anchor after initialization and define a missed-deadline policy rather than integrating repeated old measurements at a nominal `dt`. [FreeRTOS documents this behavior](https://en.freertos.org/Documentation/02-Kernel/04-API-references/02-Task-control/03-xTaskDelayUntil).

The resolved **Adafruit BNO08x 1.2.7** now removes an earlier source uncertainty in [issue51](https://github.com/Compasless/srot-control-board/issues/51): its `src/Adafruit_BNO08x.cpp:286–300` retries a reset write up to five times with 30 ms delays, and delays 300 ms after a successful reset write. Address detection can fail before that path, so not every failed `begin_I2C()` takes 300 ms. `src/sh2.c:1744–1753` also services reset notification for up to a configured 200,000 µs. Actual I2C transaction latency remains unmeasured. Leak, analog and depth sampling must have independent time-based schedules; a slow IMU recovery must not stretch every 25th/50th-loop sample into seconds. [Issue60](https://github.com/Compasless/srot-control-board/issues/60) owns the blocking Bar30 conversion work.

The same resolved library prints `I2C address not found` through `Serial` in `begin_I2C()` on address failure (`:113–115`). Here `Serial` is the MAVLink UART, and the call originates in the sensor task. The error path therefore breaks the stated single-UART-owner rule and can interleave unframed text with MAVLink. Route library diagnostics to the bounded status queue or use a locally audited library adjustment; do not assume `CORE_DEBUG_LEVEL=0` disables an explicit `Serial.println()`.

Additional reviewed failures need resolution in the existing arming/maintenance owner work: `MAG_ALIGN` defaults `armed_now=false` if the control lock misses (`task_sensor_read.cpp:135–145`); DCD saving reuses an old disarmed cache (`:171–185`); `arming::canArm()` defaults calibration-active to false on a calibration-lock miss (`arming.cpp:54–59`). They must require a current disarmed/maintenance authorization, including the possible arm-transition race after a successful check.

### Flash, locks, interrupts and queues

`StateLock` defaults to 20 ms; real-time call sites commonly request 2 ms. Four sequential lock attempts can exceed one nominal 2 ms period even before sensor/controller work. Mutex bounds are per attempt, not a proof of total response time. `LoopIn` persists across iterations, so missed control/sensor locks can preserve old armed, pilot, validity and kill values. `loop_stamp_ms` is published separately from the thruster snapshot and is not consumed by the output task; it is unsuitable as proof of a fresh applied command.

Moving NVS calls to Core0 does not isolate Core1. The ESP-IDF4.4 flash implementation can block the other CPU and disable non-IRAM-safe interrupts while caches are unavailable. This is the existing [issue47](https://github.com/Compasless/srot-control-board/issues/47), now tied to the actual resolved SDK. Do not label Core0 persistence nonblocking without a bound. [Primary documentation](https://docs.espressif.com/projects/esp-idf/en/v4.4.4/esp32/api-reference/storage/spi_flash_concurrency.html).

The LED uses a critical section around 24 cycle-timed bits (`drivers/neopixel_rgb.cpp:40–66`), nominally about 30 µs plus instruction overhead. This is a source-derived estimate, not an observed interrupt blackout. The recovered LoRa inbox has four fixed entries and a short spinlock copying a message (`comms/command_inbox.*`); the MAVLink task handles at most four complete USB messages per pass. Verify overload, rejection ACKs, queue residence age and housekeeping progress under simultaneous USB/LoRa traffic. A bounded number of messages does not by itself bound serial parser byte work or downstream command execution.

## Pico and ESC: independent mechanisms with different meanings

Pico `src/pico/main.cpp` has a nominal 500 µs output interval, a 150 ms command-reception timeout, and a250 ms hardware watchdog. Core0 performs output/telemetry/control; Core1 handles UART. The cadence sets `next_out_us = micros()+500`, so time spent in work shifts subsequent cadence. The early-wait branch feeds the watchdog, and debug `Serial.printf()` runs in the output path every 500 ms. [Issue71](https://github.com/Compasless/srot-control-board/issues/71) remains the owner for possible blocking USB debug.

The command mutex is blocking on both cores. The command timestamp is written outside the guarded snapshot; the output takes `now` before reading the volatile stamp. A concurrent newer stamp can underflow the unsigned subtraction and produce a false timeout. Configuration floats arrive piecemeal on Core1 and are consumed on Core0, without a coherent version or complete finite/range validation. These belong with [PR75](https://github.com/Compasless/srot-control-board/pull/75), [issue62](https://github.com/Compasless/srot-control-board/issues/62) and the existing cross-layer configuration work.

The34-byte telemetry frame is emitted by Core1 at 200 Hz independently of Core0 progress. Its sequence is copied from the **accepted command**, not from an acknowledged PIO application. The ESP32 ignores that echo for freshness. Therefore fresh telemetry and a changing uptime do not prove that the output task applied a new command. RPM's sign is inferred from drive intent; it is not measured direction, and generic EDT refresh does not prove fresh eRPM. Keep [Mongla509](https://github.com/fh1m/mongla_ws/issues/509) and board62 as owners.

Packed command/telemetry/config frame sizes are 22/34/42 bytes. At 1 Mbaud with 8N1, 500 command frames/s use 110,000 bit/s (11% of the transmit direction); 200 telemetry frames/s use 68,000 bit/s (6.8% of the return direction); a 1 Hz configuration adds 420 bit/s. These are wire-budget calculations, not jitter measurements. A 1024-byte buffer at a fully occupied 1 Mbaud stream corresponds to 10.24 ms; comments referring to 2 Mbaud or request/response scheduling are stale.

The ESP32 e-stop GPIO27 drives PicoGP15, active high, and Pico uses an input pulldown. The output task currently passes `estop=false`; disconnected/floating input permits run. Actual power-cut wiring and polarity are unknown. Keep [issue41](https://github.com/Compasless/srot-control-board/issues/41) and existing kill work; restoration must require a deliberate new arm authorization.

Current ESC source, not the old upstream README, retains the neutral arming counter in `src/control/arming.asm:26–31`, stall restart logic in `src/control/stop.asm`, and interrupt-driven RC timeout in `src/interrupts/vectors.asm:499–543`. It also explicitly disables its hardware WDT in `src/core/startup.asm:15–16`. Consequently the ESC timeout is not an independently clocked hardware watchdog against arbitrary ESC firmware stalls. The verified1008 images validate source/binary policy; they do not validate commutation, current, restart timing, EMI, thermal limits or thrust. The re-arm-after-reset problem remains [board67](https://github.com/Compasless/srot-control-board/issues/67) and [Mongla510](https://github.com/fh1m/mongla_ws/issues/510). Do not automatically retry or restart thrust without a reviewed fault and reauthorization policy.

## Response-time and trigger acceptance criteria

For each hard task, collect worst observed execution `C`, blocking `B`, release jitter `J`, interrupt interference and flash stalls under a defined stress envelope. A fixed-priority response-time analysis can then iterate

`R_i = C_i + B_i + I_irq(R_i) + sum_j ceil((R_i + J_j)/T_j) C_j`.

The equal-priority control/output tasks, multicore locks and flash stalls need explicit treatment; the simple independent-task equation is not a proof for this application. Require an agreed deadline `D_i` and show both the analytical assumptions and measured traces. Average rate and an LED heartbeat are insufficient.

Use trace pins or buffered timestamp records at sensor receipt, control release/start/end, snapshot publication, UART TX, Pico acceptance and PIO update. Include command boot/generation and publication sequence. Test cold startup, sensor absence/recovery, I2C errors, parameter bursts, SD work, LoRa/USB floods, OLED updates, configuration commits, each task stall, mutex contention, UART noise, Pico reset and ESC power-cycle. Verify disarmed stop dominance, a bounded response, latched fault reason, and controlled recovery. High-water/heap and deadline counters must be observable without synchronous printing in the output path.

The two front AR0234 global-shutter cameras need a hardware-generated common trigger, exposure acknowledgement/measurement, and boot-scoped trigger identity. RP2350 has twelve PIO state machines in three blocks; the current bidirectional thruster setup requests four on PIO0 plus four on PIO1. PIO2 is an architectural candidate, not an approved wiring assignment or timing guarantee. Verify the actual board pinout, timer/PIO/DMA allocation, voltage levels and camera input specification before choosing pins. [RP2350 architecture](https://www.raspberrypi.com/documentation/microcontrollers/microcontroller-chips.html).

Measure left/right exposure skew and trigger-to-exposure jitter with a scope/logic trace or optical timing target under the same actuator/load stress envelope. Host delivery timestamps and reported120 fps are not exposure timestamps. Kutum must reject epoch changes, gaps, duplicates, out-of-order events and uncertain frame associations. The untriggered downward GXVISION camera needs independently measured capture latency/uncertainty and IMU interpolation; do not assign it the front trigger counter. Keep board44/80 and Mongla501–504 as the existing timing/vision owners. Board46 concerns legacy roll/heave geometry; it is not a camera-trigger owner.

## Installed-identity acceptance and physical unknowns

ESP32 `sendAutopilotVersion()` sends the constant `HENGLA` custom-version string, v0.2.0, behavior revision14 on main and the proposal's revised value; UID is zero (`mav_stream.cpp:508–540`). That is useful compatibility metadata but cannot identify an exact binary, pin map, compiled backend or accepted vehicle configuration. Pico command/telemetry packets have no protocol version, binary identity or boot nonce. ESC telemetry does not provide a cryptographic installed image or settings identity. The configurator can verify a bench-flashed image, but its four local channels are not the final vehicle's seven motor slots.

Before water qualification, record and verify:

1. ESP32/Pico/second-board image SHA256 and exact build manifest; declared backend and protocol version; reset reason and boot epoch; behavior/capability set.
2. A signed-off seven-slot hull map: CAD assembly identifier, physical ESC/motor serial, harness label, expected slot mask, direction, motor pole count, measured force curve, voltage and current limits. Do not substitute a T200-labelled CAD solid for the custom motor's pole count or force curve.
3. ESC target layout/MCU/deadtime/PWM, firmware image digest and readback, enforced3D mode, settings digest and power-cycle persistence; [Mongla511](https://github.com/fh1m/mongla_ws/issues/511) owns the vehicle-level commissioning record.
4. Validated sensor/camera serials, lens/exposure configuration, wet stereo calibration and extrinsics, trigger electrical interface, clock-map uncertainty and firmware/camera boot epochs.
5. An arm/mission handshake that compares the observed identities and configuration generation to the approved manifest. Unknown, reset, changed or stale required components must be explicit and must not become silently valid when traffic resumes.

Still unmeasured: actual installed images, actual PCB/harness revision, task WCET/deadline distributions, interrupt blackout durations, electrical kill behavior, PIO waveform timing, camera trigger response and USB capture latency, physical motor direction and force, seven-channel power/current/thermal behavior, buoyancy/stability and closed-loop water response. No outcome in this report closes those physical acceptance tests.
