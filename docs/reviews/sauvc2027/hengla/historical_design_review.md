# Hengla runtime and architecture review

Review baseline: `Compasless/srot-control-board` at
`db3004740a2a509f9cf39f7a74219f4a6fff8eae`. Local implementation:
`worktrees/firmware-runtime`, detached from that baseline. No commits, pushes,
flashes, deployments or hardware operations were performed. The per-file ledger
retains the prior exhaustive review of all 623 tracked baseline files and records
fresh production/configuration review separately from unchanged supporting and
vendored evidence. New local source, tests and documentation have separate entries.

## Decision

Keep the current split between companion intent, ESP32 control and Pico waveform
generation for this repair. The strongest immediate improvements are explicit
authority, truthful result correlation, sensor age and deterministic ownership;
changing the PID, ROS interface or DShot library wholesale would not repair those
boundaries. The local changes address the proven arithmetic, output permission,
power-cut, transport and reporting defects without guessing vehicle geometry,
controller gains or physical thresholds.

This is not yet a demonstrated working closed-loop AUV. In particular, output
freshness under a stalled control task, flash blackout duration, per-field IMU
freshness, actual hull allocation and wet-control performance remain unresolved.
Those limits are existing issues or measurements, rather than new claims that
the host regressions establish physical safety. See the prioritized work below.

## 1. The actual timing architecture

The authoritative configuration is **500 Hz** for SensorRead, ControlLoop and
DShot output. ControlLoop computes its period as `1000 / CONTROL_LOOP_HZ` and
uses fixed `CONTROL_LOOP_DT`, giving a nominal 2 ms interval. A stale 200 Hz
comment is not the configured rate. Task_MAVLink is nominally 100 Hz; the Pico
output interval is 500 microseconds, or 2 kHz. These are scheduled targets, not
measured achieved rates. [Configuration][config] [Control task][loop]
[Pico output loop][pico]

The basic separation is useful: Core 1 owns sensor polling/control/output, Core 0
owns communications and UI, I2C0 owns navigation sensors, and the Pico owns DShot
PIO and ESC telemetry. However, multiple sequential state acquisitions may each
wait 2 ms in a 2 ms control period. Calibration paths also use the 20 ms default
StateLock timeout. Fixed `dt` does not account for a missed deadline. This source
analysis proves that the configured wait budgets do not by themselves establish
a schedulable 500 Hz loop; it does not prove that those worst cases occur together.
[Control task][loop] [State types][state]

An actual-header size probe reports command 22 bytes, telemetry 34 bytes and
configuration 42 bytes. At 1 Mbaud, assuming 8N1, 500 command frames/s consume
11% of one UART direction and 200 telemetry frames/s consume 6.8% of the opposite
direction. A command takes 220 microseconds to serialize. These are line-budget
calculations, not CPU utilization or end-to-end latency measurements. The UART
bit budget alone gives no reason to replace this compact shared binary protocol.
[Shared link layout][linkproto] [Pico implementation][pico]

**Next measurement:** timestamp sensor acquisition, control start/end, output
publish and Pico application using monotonic counters/GPIO. Record distributions
and maxima under barometer conversion, telemetry bursts, SD logging and explicit
NVS writes. Measure the age of the demand actually transmitted, not just task
invocation frequency. Set deadline policy from those observations and the existing
safety budgets; do not introduce an arbitrary faster loop or new watchdog timeout.

## 2. Concurrency and persistence

The #484 repair makes Task_MAVLink the single command/NVS owner. LoRa now copies a
full frame, origin and receive timestamp into a static four-record inbox. Queue
admission and removal hold a short portMUX only around the bounded record copy.
Dispatch count is bounded per pass. Full or expired requests do not receive a
false acceptance. The original receive timestamp feeds manual/link freshness,
so delayed dispatch cannot create a current heartbeat. The deterministic fixture
injects LoRa arrival during `params::set` and verifies no shared Preferences handle
re-entry. [Previous command paths][commands] [Preferences implementation][params]

This solves a shared-object lifecycle bug, not storage timing. ESP-IDF documents
that classic ESP32 flash writes/erases can block the other CPU while caches are
unavailable. Placing the API caller on Core 0 does not remove that blackout. The
code and architecture notes now say this explicitly; upstream #47 remains open
scope. The inbox follows ESP-IDF's critical-section guidance by keeping blocking
calls and other mutexes outside the spinlock. [ESP-IDF flash constraints][flash]
[ESP-IDF SMP critical sections][smp]

Live `g_params` remains a different concurrency problem: parameter commands,
autotune/motor-tune and sensor policy can write fields on different cores. Aligned
32-bit hardware access does not create a coherent PID/configuration transaction,
nor language-level synchronization for the whole object. Recommended next design:
one validated configuration owner, generation-numbered immutable snapshots for
control, and explicit pending persistence. A complete configuration should become
visible at a control-cycle boundary. This gives coherent units and related limits
without putting flash or a long lock in the fast loop. It needs a schema and
source-by-source ownership migration, not an unreviewed atomic-float substitution.
[Parameter declarations][paramsheader] [Autotune][autotune]

## 3. Output permission, power cut and stale control

The #454 fix gives disarm precedence over motor-test overrides and applies a final
disarmed gate at both publication and backend output. A lock miss on override
cleanup cannot preserve a live local test output. #455 makes the first RMT zero
write construct a full stop frame rather than reusing uninitialized timing data.
The regressions exercise both backend gates and the actual RMT frame builder.
[Control publisher][loop] [Output task][output] [RMT driver][rmt]

These gates do not detect a control task stalled with its last snapshot still
armed. If the output task continues sending cached commands, the Pico's link
timeout remains satisfied. Upstream #75 already covers this missing control-output
watchdog and the queued-command arming race; neither is claimed fixed here. A
future output contract should carry a control-generation or production timestamp
and require fresh producer evidence independently of UART activity. The age limit
needs the measured timing budget and failure response, not a guessed constant.
[Output task][output] [Pico link check][pico]

The second-board #447 fix is independent of that software path. Invalid AS5600
transactions immediately command the configured OFF level and latch. A recovered
ON sample cannot re-enable power until a valid existing OFF zone is observed.
Packet size stays six bytes: 0 clear, 1 physical kill, 2 encoder fault, unknown
nonzero killed. All shipped raw receivers were traced to nonzero Boolean handling.
Both output polarities and old/new reason semantics pass the offline fixtures.
Actual MOSFET polarity, physical isolation and I2C timeout duration still require
bench checks. Valid-ON startup policy is intentionally unchanged. [Second board][second]
[ESP-NOW receiver][espnow] [Shared packet][espnowproto]

The current Pico PIO library already has the relevant offload: its implementation
uses PIO for DShot send/receive and recommends regular throttle updates above
500 Hz. The configured 2 kHz loop meets that recommendation nominally, but source
configuration does not prove a real waveform deadline. Keep this library pending
target builds and scope measurements; no measured benefit supports a rewrite.
The application maps raw DShot stop and 3D bands into the library's 0–2000 API.
[Library's own usage contract][dshotlib] [Pico conversion][pico]

## 4. Sensor freshness and numeric correctness

Root's #442 patch applies MS5837 second-order correction before pressure and adds
the 30BA warm branch. Its actual-source manufacturer-reference fixture changes
from seven failures in nine temperature points to nine passes, including cold
and warm arithmetic. Reset, PROM CRC and ADC timing behavior is retained. This
is numerical equivalence testing, not sensor calibration or pressure-vessel
validation. Root's independent probe and before/after records are included.
[Vendored driver][ms5837] [Vendor provenance][msreadme]

The sensor pipeline still deserves a separate freshness design. BNO quaternion
and gyro reports are requested at 400 Hz, while other reports are slower. Any
updated report can refresh the shared IMU timestamp; `attitudeValid` checks fused
attitude age, not independent gyro age. A common timestamp therefore cannot prove
that every copied field is current. The barometer path is blocking and shares
the navigation I2C/sensor task; existing issue #60 covers that interference.
Recommended contract: value, actual acquisition timestamp, validity and generation
per measurement family, propagated unchanged to each consumer. A status poll or
copy must not become a new measurement timestamp. [BNO reports][bno]
[Sensor publication][sensors] [Barometer wrapper][bar30]

The movement repair rechecks cached depth age every loop, including a snapshot
lock miss. DIVE timeout stops advancing its old goal, adopting current depth only
when finite and valid under the existing barometer freshness window. If that is
not available, existing sensor-invalid/failsafe policy controls the response.
PREFLIGHT_CALIBRATION and DO_START_MAG_CAL still lack an armed refusal in their
current command bodies. That is explicitly existing board #75, not a new finding
or a solved prerequisite. Host calibration freshness checks cannot substitute
for that firmware admission policy. [Calibration command bodies][calcommands]

## 5. Allocation, saturation and integral effort

The baseline matrix assumes eight thrusters: a horizontal four-motor
yaw/surge/sway group and a vertical four-motor roll/pitch/heave group. Saturation
normalizes each group independently, not all eight outputs together. We corrected
that documentation, without changing the matrix. Actual hull geometry and the
host's hardware manifest must agree before assessing an alternative allocator.
Existing geometry/allocation issues (#25/#39 and the cross-stack #84 discussion)
already cover this unresolved hardware correspondence. [Mixer][mixer]

There is a provable saturation-feedback gap: forward 1.0 plus yaw 0.5 produces a
horizontal maximum magnitude of 1.5, so the group scale is 2/3. The realized
normalized components are forward 2/3 and yaw 1/3 even though the yaw PID demand
0.5 has not reached its own clamp. The PID's local conditional integration cannot
observe this downstream loss of authority. Thruster shaping, floor and learned
trim introduce further actuator limits after the PID. This is a design deduction
from the current matrix and PID, not a newly measured vehicle oscillation.
[Mixer][mixer] [PID][pid]

The #456 fix is narrower and complete: transfer CoB bias in integral **output**
units, remove precisely that output effort from the PID, and subtract the moved
amount from the already-computed current-cycle demand before adding updated trim.
The tests cover zero and nonunit Ki, both signs, trim clamps and present/next-cycle
effort conservation. No trim gain, limit or physical tuning changed.
[Previous transfer][ff] [PID storage units][pid]

ArduPilot's AC_PID illustrates a useful interface rather than a drop-in dependency:
an external limit flag prevents further integral growth while allowing unwinding.
Applying that idea here requires feedback from the actual allocator, with signs
and units checked. Replacing the class alone would not provide that information.
[AC_PID implementation][acpid]

For a later geometry-driven allocator, Fossen and Johansen describe generalized
force allocation with actuator/rate/power constraints, and distinguish simple
inverse solutions from constrained optimization. The relevant choice is a
bounded, rank-aware method for the measured fixed hull, not adopting a large
optimizer by name. A proposed solver must show residual axis error, saturation
behavior, failed-thruster handling and worst-case ESP32 time within the 2 ms
budget. The present small matrix has deterministic low cost; an alternative
needs a quantified benefit under the actual geometry. [Allocation survey][allocation]

Keep optional measured-rate drag feedforward and RPM adaptation disabled until
their units and response are verified. Existing #73 covers reduced damping from
positive measured-rate compensation; #68 covers motor-tune/Pico integral-time
units; #62 covers RPM PI limits/freshness; #72 covers RPM versus thrust demand.
Pico “present” can be refreshed by non-RPM telemetry, so it is not proof of a new
RPM estimate. These are not solved by the CoB arithmetic fix. [Feedforward][ff]
[Motor tune][motortune] [Pico telemetry and PI][pico]

## 6. Results and transport contracts

Motor detection now has a sticky start/result pair with a boot-local uint32 run
ID, explicit SUCCESS/FAIL/ABORT and an eight-motor validity mask. Fast abort cannot
erase the start marker between communication snapshots; TX backpressure retains
the report. Partial conclusive corrections remain visible but cannot be presented
as overall success or automatically persisted. The host must see a matching fresh
pair, SUCCESS/FF and later MANUAL/DISARMED confirmation. An older firmware cannot
meet that guarantee. Human-readable direction lines remain diagnostics.

Movement similarly retains reached/timeout/cancel with its completion sequence,
and snapshot lock misses no longer fabricate zero-valued heartbeat/result state.
Result and destination survive terminal TX retry. However, neither UART acceptance
nor a boot-local report ID supplies end-to-end acknowledgement or a caller request
ID. The current one-slot preemption model can still lose intermediate commands.
The standard MAVLink long-running-command guidance describes progress followed
by explicit terminal status and normally rejects a second active instance. A
future typed operation service should define admission, cancellation, request IDs
and queryable results across both repositories. That is a separate contract change;
it is not claimed implemented by the bounded text extension. [MAVLink command
protocol][commandprotocol]

Mission execution remains absent under existing #38, but the transfer service is
live. The #485 repair therefore fixes requester destinations and upload peer/target
checks even though no autonomy module consumes the stored mission. The actual
MAVLink fixture exercises request, count, item and ACK frames. [Mission service][mission]

The new independently reproduced selector defect is a separate issue packet:
fractional actuator IDs were truncated before checks, and a negative relay index
could reach a lower PCA channel after offsetting. All three command bodies now
require finite integral selectors in their existing ranges before conversion.
The packet includes the portable actual-source probe, baseline/fixed JSONL,
cross-stack callers and exhaustive issue dedupe. Parent owns host fixes and issue
publication. [Actuator command bodies][calcommands]

## 7. Library and build choices

Do not replace the BNO library, RMT implementation or PIO library just because a
newer package exists. The project currently uses an ESP32 platform range, unpinned
registry libraries, and Git-head Pico platform/DShot dependencies. No PlatformIO
installation is available here; the three target toolchains were not built. A
reproducible dependency lock should be recorded from a successful known target
build, then replayed in clean builds. Inventing dependency versions would create
an untested baseline rather than improve reproducibility. [Build manifest][platformio]

The local verification uses actual source modules or whole production blocks with
deterministic host I/O boundaries. Ten behavioral families pass, including both
second-board polarities. Five unchanged-interface fixtures fail on the original
baseline. Complete modified command/stream/task units receive host syntax checks
under both configured backend branches. These checks are useful for logic and
cross-module C++ signatures; they do not establish the real Arduino/FreeRTOS API,
linker/flash size, ISR placement or target ABI. See `validation.md` and the raw logs.

## 8. Remaining work in practical order

| Priority | Work | Completion evidence |
|---|---|---|
| Before wet runtime | Build all three targets with recorded dependencies; review generated size/map and backend symbols. | Clean target build logs and reproducible tool versions. |
| Before relying on stop guarantees | Control-generation watchdog and queued-arming admission policy, coordinated with existing #75. | Actual task-stall/lock-miss injection shows bounded zero output independent of continuing UART traffic. |
| Before armed persistence | Resolve #47 flash writes while armed and measure blackout duration. | Demand age and task latency captured during writes/erase; explicit runtime policy. |
| Before closed-loop depth/heading | Per-field sensor acquisition ages and barometer/IMU scheduling, plus physical axis checks. | Freshness transitions and signs verified with fault injection and fitted sensors. |
| Before allocation changes | Confirm thruster count, positions, directions, thrust curves and failure modes for this hull. | Measured allocation matrix, rank/residual checks and bounded solver timing if replaced. |
| Before optional adaptation | Resolve existing RPM/trim/drag units and saturation issues. | Recorded wet step responses, limits, integral units and no unmeasured gain imports. |
| Next protocol iteration | Typed operation admission/result/cancel contract with request identity. | Loss/duplicate/reorder/reset tests across host and board, queryable terminal status. |

The local patch deliberately does not assert completion of these measurements or
the existing broader issues. It makes the proven defects concrete and reviewable
while retaining the working architecture where no replacement benefit has been
demonstrated.

[config]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/include/config.h#L332-L387
[loop]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/tasks/task_control_loop.cpp#L64-L145
[state]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/include/state_types.h
[pico]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/pico/main.cpp
[linkproto]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/shared/thruster_link_proto.h#L39-L80
[commands]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/mav_commands.cpp
[calcommands]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/mav_commands.cpp#L382-L508
[params]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/params.cpp#L637-L706
[paramsheader]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/params.h
[autotune]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/autotune.cpp
[output]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/tasks/task_dshot_rmt.cpp
[rmt]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/drivers/dshot_out.cpp
[second]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/second_board/main.cpp
[espnow]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/drivers/espnow_link.cpp
[espnowproto]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/shared/espnow_proto.h
[ms5837]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/lib/MS5837/MS5837.cpp
[msreadme]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/lib/MS5837/README
[bno]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/drivers/bno085.cpp
[sensors]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/tasks/task_sensor_read.cpp#L242-L270
[bar30]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/drivers/bar30.cpp
[mixer]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/mixer.cpp#L23-L67
[pid]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/pid.h#L75-L124
[ff]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/feedforward.cpp#L44-L95
[motortune]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/motor_tune.cpp#L131-L160
[mission]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/mission.cpp
[platformio]: https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/platformio.ini#L19-L99
[flash]: https://docs.espressif.com/projects/esp-idf/en/v4.4.4/esp32/api-reference/storage/spi_flash_concurrency.html
[smp]: https://docs.espressif.com/projects/esp-idf/en/v4.4.8/esp32/api-guides/freertos-smp.html#critical-sections
[dshotlib]: https://github.com/bastian2001/pico-bidir-dshot#usage
[acpid]: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AC_PID/AC_PID.cpp
[allocation]: https://www.fossen.biz/publications/2006%20Fossen%20and%20Johansen%20MED.pdf
[commandprotocol]: https://mavlink.io/en/services/command.html#long-running-commands
