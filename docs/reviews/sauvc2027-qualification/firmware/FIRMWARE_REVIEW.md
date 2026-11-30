# Firmware follow-up: output freshness, calibration, and RMT admission

## Outcome and source identity

The follow-up produces reviewable fixes for two previously reproduced output defects and a new, separately reproduced RMT SDK blocking path. It also provides a named, genuinely compilable alternate RMT configuration. The default Pico backend remains the default. No source was pushed to a protected branch, and no board, ESC, camera, serial port, or motor was flashed or operated in this firmware subtask.

Canonical board base: `Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae`. The exact recovered 64-file proposal on that base has tree `de061a532ff6f81719537b8e92acb2fe0153ec9d`. The final main-based composition has tree `58186a2241d6e2a52ce6448150909f9ecaae7b0e`; the final recovered composition has tree `731ca3cf4667d4cd74e32df34abaacbd17205aef`. These are source trees, not identities read from the installed vehicle. `evidence/PATCH_MANIFEST.json` records each patch digest, application order, and final tree.

The parent audit's GitHub Actions run [46508511208](https://github.com/fh1m/mongla_ws/actions/runs/46508511208) passed the original main/recovered alternate RMT builds and checked that the RMT symbols actually linked. That closes the former *unbuilt alternate configuration* gap for those source sets. The final composed fixes require the expanded target-build matrix in [Mongla PR535](https://github.com/fh1m/mongla_ws/pull/535); its final result must be reported from that run, not inferred from native tests. The earlier default-board, Pico, second-board, flasher, configurator, and all 1,008 ESC build results remain prior evidence; this follow-up did not repeat those broad builds.

## Defects and ownership

| Finding | Evidence | Correction supplied | Existing owner / communication |
|---|---|---|---|
| A running output task continually retransmits frozen armed demand, including after authoritative disarm | Prior real-task probes sent 2,501 armed frames over 5,000 simulated ms despite producer stop or mutex failure | Producer wall-time eligibility, separate authoritative-arm observation, final zeroing, Pico e-stop assertion on a fault, and a disarm-before-rearm latch | Follow-up to [board PR75](https://github.com/Compasless/srot-control-board/pull/75), not a competing replacement for its other changes |
| Calibration mutex failure substitutes positive motor direction for a previously negative direction | Prior actual `readInputs`/mixer probe flipped DShot direction; focused follow-up covers all sign combinations | Retain the last complete valid direction snapshot; inhibit output until the first valid snapshot and after an invalid read | [Mongla issue525](https://github.com/fh1m/mongla_ws/issues/525) |
| `rmt_write_items(..., false)` can wait indefinitely for a previous transmission and its errors are discarded | Exact IDF4.4.7 function requests `portMAX_DELAY` with `wait_tx_done=false`; production caller ignored returns | Poll all eight channels without waiting before submission, propagate errors, and latch output inhibition on refusal | New distinct canonical issue draft in `issue_drafts.json`; linked to PR75 and existing flash/cold-zero owners |
| Main RMT initial zero demand matches an uninitialized zero cache, so the first frame contains no timed bits | Actual-driver first-zero fixture fails before the additive fix and passes afterward | Invalidate every channel cache in `begin()`; preserve existing readiness/error handling | Existing [Mongla issue455](https://github.com/fh1m/mongla_ws/issues/455), no new duplicate issue |
| Default backend macro prevented a clean named alternate build | Source/build-configuration inspection | Overrideable validated backend selection and `esp32-rmt` environment | PR535 build matrix |

The calibration and RMT corrections are separate patches with explicit dependencies on the output-permission patch. They do not alter packed Pico frames, MAVLink constants, movement enum order, parameter defaults, or the behavior revision. The final main-based composition additionally carries a narrow cold-zero initialization patch; the recovered proposal already contains that correction. Other independent changes in the recovered proposal remain distinct review work. Neither composition is a hardware release.

## Output permission and restart behavior

`Task_ControlLoop` publishes validity, timestamp, and sequence under the same mutex as the raw and normalized demand. The output task never refreshes this producer timestamp merely because it reread the snapshot or sent another packet. It separately attempts the control-state lock with zero timeout and records the observed authoritative arm state. There is no nested lock.

The default 20 ms age is an engineering admission policy. Both producer age and authority-observation age must be within it. In the deterministic 2 ms fixture, an age of exactly 20 ms remains eligible and the first stale refusal occurs at 22 ms. A 200 ms scheduling gap produces refusal only when the output task next executes. These are simulated times, not measured execution times or physical stop times.

On loss of permission, both raw and RPM payloads are zeroed; motor-test selection cannot bypass the gate. The Pico path calls the existing transport with an e-stop flag. That transport sets its physical e-stop GPIO before attempting UART enqueue. This proves software ordering, not GPIO voltage, wiring, Pico execution, or thrust cessation. A resumed armed producer remains inhibited. Clearing the latch requires a fresh disarmed demand and a newly obtained disarmed authority observation after the fault; a cached pre-fault observation cannot clear it. A later arm is necessary for active output.

The backend command/e-stop attempt occurs before status queue work. The authority-fault fixture asserts that an accepted inactive backend frame exists before its notification. Status reads `Output authority lost - stop requested`. The four-entry status queue is best effort and can drop records. It is neither machine-readable applied-output evidence nor a physical-stop acknowledgement.

This guard addresses producer liveness and final output authority. It does not establish sensor freshness, coherent input/configuration generations, admission through every arming path, restart authorization after every remote boot, or an independent hardware kill. It cannot run during its own task stall or an SDK wait elsewhere in the path.

## RMT SDK finding and bounded admission argument

The official [IDF4.4.7 source at commit 38eeba213aa695aabfd6d89aa9f5078dbe5a94c3](https://github.com/espressif/esp-idf/blob/38eeba213aa695aabfd6d89aa9f5078dbe5a94c3/components/driver/rmt.c) takes the channel's previous-TX semaphore with `portMAX_DELAY` inside `rmt_write_items`, before checking whether the caller requests a completion wait. The false argument skips only the later completion wait. The [Arduino ESP32 2.0.17 SDK header](https://github.com/espressif/arduino-esp32/blob/2.0.17/tools/sdk/esp32/include/esp_common/include/esp_idf_version.h) identifies this SDK version as 4.4.7.

`reproduce_sdk_rmt_wait.py` extracts and compiles the exact upstream function with modeled peripheral/semaphore boundaries. When a previous TX holds the semaphore, the supposedly nonblocking call requests 4294967295 ticks. The fixture raises at that primitive rather than actually hanging. Full SDK source SHA256: `296168565bec32bc59ac25578c913165218c5ee45b42d9f64d6d6a8f9c237df6`; extracted-function SHA256: `d9db80dbc6603ce7f3c9e85cc08f31dd436a9de703d1fcbc11a369eff15a8d78`. The executable result is retained in `evidence/sdk-rmt-wait-result.json`.

The correction checks `rmt_wait_tx_done(channel, 0)` for all eight channels before modifying any buffer or submitting any part of the batch. The exact SDK poll takes and gives the same semaphore; under the current single-output-task owner, no second writer can take it between that poll and the subsequent write. The completion ISR releases it. A repository call-site review found only the output task calling this driver. The source and header now state this ownership requirement explicitly.

A busy channel refuses the entire new batch, avoiding another partially refreshed armed batch merely because the first few channels were ready. Every SDK write result is checked. Any refusal latches the output permission fault; when channels become available again, only zero retries can proceed until disarm and later rearm. A partial SDK failure can occur after earlier channels accepted their frames. A wedged channel prevents transmission of a new stop frame on that channel. Therefore the change does not prove atomic eight-channel output, successful stop transmission during a wedge, bounded behavior under arbitrary concurrent writers, or physical stop time. Its fault text is `RMT output refused - disarm before re-arm`.

An independent read-only reviewer checked the three production files, exact SDK semaphore implementation, and focused fixtures. No blocking defect was found under the stated single-owner contract; the reviewer specifically retained the partial-batch and wedged-stop limitations and verified the post-fault authority-observation reset rule.

## Main-only cold-zero follow-up

The separate `cold-zero-main.patch` applies after the four previously stable main patches; none of their hashes changes. The prior four-patch main tree was `9cf902c9374c777485194ed43f2d8fd34657f3ec`. At cold start, both the cached throttle and static RMT item buffers were zero. A first zero command therefore skipped frame construction, even though DShot zero still requires sixteen timed bits. The correction sets each cached value to -1 during `begin()`, using the same initialization policy already present in the recovered proposal.

The actual-driver fixture now starts with zero demand on all eight channels. It verifies item levels/durations and packet CRC, repeats zero, transitions to nonzero and back, and checks zero after modeled reinitialization. It failed at the first item's level assertion on the unchanged four-patch source, passed with the fix, and failed again when cache invalidation was removed as a targeted mutation. Existing busy/error admission scenarios remain in the same passing run. The evidence is `cold-zero-main-result.json` and its before/after/mutation logs. This is waveform construction evidence at the SDK boundary, not an electrical trace or a measured ESC stop response.

## Executed verification and its limits

| Check | Result | What it establishes |
|---|---|---|
| Final main output task | 31 deterministic schedules pass | Actual task statements on Pico raw, Pico RPM, RMT, including refusal/recovery |
| Final recovered output task | Same 31 schedules pass | The follow-up composes with the recovered task and its existing final disarm gate |
| Direct production permission checks in each suite | Pass | Producer and authority ages 20/21 across uint32 rollover; timestamp-zero validity; cached pre-fault disarm cannot reset latch |
| Calibration snapshots, both compositions | 512 combinations and 5,120 repeated mutex misses pass per composition | All 256 motor-sign patterns × both parameter polarities; cold/invalid publication and recovery; unchanged real mixer mapping |
| Real RMT driver, both compositions | Pass | All-channel readiness before writes, busy refusal, zero retry, partial SDK failure, initialization failure |
| Main-only cold-zero driver follow-up | Before-fix failure, after-fix pass, targeted mutation failure | All-eight first/repeated/reinitialized zero frames have timed items and valid CRC; existing readiness/error checks remain passing |
| Inherited recovered RMT/disarm groups | Pass | Cold zero frames, CRC, nonzero/zero/cache restart, disarm override and deadline-wrap checks remain compatible |
| Focused mutations | Nine detected | Three output-policy faults, two calibration faults, three RMT admission/error/latch faults, and the first-zero cache initialization fault are observed by the fixtures |
| Clean patch recomposition | Both pass | Every patch applies in manifest order, diff-check passes, and all tracked files equal the tested final composition |

Mutations were run when their relevant patches were introduced. The final class refinement adds a new-observation reset condition and direct age-boundary checks; the final full-task suites were rerun after those changes. The later cold-zero addition changes only driver cache initialization, its focused fixture, and documentation; its complete driver fixture was rerun without repeating unrelated whole-task/calibration suites. All tests use host clocks/RTOS/I/O boundaries. They do not emulate ESP32 instruction timing, UART electrical behavior, the complete RTOS, Pico execution, ESC commutation, or motor force.

Local native compiler: Debian G++ 14.2.0. Local PlatformIO 6.2.0 provisioning resolved Espressif32 6.13.0 and downloaded the Xtensa toolchain, but Arduino framework provisioning was blocked when normal package-manager mirrors returned proxy HTTP403. The attempted default telemetry path was rejected by automatic approval review; the retry explicitly set `PLATFORMIO_SETTING_ENABLE_TELEMETRY=no`. No policy bypass was attempted. Full target-build execution was transferred to the parent audit's GitHub Actions matrix. The local framework blocker is not described as a passing local target build.

## Trigger/perception integration implications

The actual board source still does not contain a camera trigger generator, exposure event protocol, or boot-scoped capture association. A servo function named camera is not that implementation. Both front cameras must be integrated against a measured electrical and temporal contract. The user's downward GXVISION has an external trigger input that is intentionally unwired; its current frames must not receive the front pair's trigger IDs. This corrects prior wording that could be read as saying it lacked a trigger input.

The alternate ESP32 RMT backend consumes all eight legacy RMT channels and uses pins that overlap the default Pico UART/e-stop wiring. Its successful build cannot justify flashing it onto a Pico-wired vehicle or assigning it an extra RMT trigger channel. The current Pico source allocates four bidirectional DShot channels to PIO0 and four to PIO1. Additional trigger design needs actual board pin allocation, PIO/DMA/resource verification, vendor input limits, pulse/polarity requirements, exposure acknowledgement, and load testing. No trigger pin or voltage was invented in this change.

The output-liveness fix helps preserve the control boundary under perception/command failures, but it cannot make a stale visual observation useful or establish full-load perception age. The perception agent owns the camera-mode/clock/fusion/Hailo analysis and its cross-repo admission contracts.

## Existing remaining work, with no new duplicate issue

The earlier audit's existing owners still apply: flash pauses (board47), sensor blocking/recovery (board51/60), Pico blocking debug (board71), Pico configuration/telemetry/application identity (board62 and Mongla509), boot/rearm behavior (board67 and Mongla510), installed seven-slot ESC/flasher mapping (Mongla511), and trigger/association work (board44/80 and Mongla501–504). This follow-up does not close them.

The Bondor agent independently reproduced that `params::set()` persists a changed parameter immediately through `putFloat`. The recovered proposal preserves that behavior. Consequently a Bondor claim that `FS_GCS_COMPID=0` is temporary until Save was false; that agent owns the correction and its issue communication. The resulting flash-load implication also belongs with board47.

ESC firmware remains pinned at `35ba14dc82552187a7e480828ea9adf29e3837b0`, flasher at `c30b843be4f7ffdf4eddaf360af30e1237712d01`, configurator at `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f`. Their existing successful broad software tests are not substitutes for installed image/configuration readback, actual motor/slot polarity, ESC power-cycle behavior, or physical flasher qualification.

Still unmeasured: installed firmware/camera/ESC identities, complete load-time/task timing traces, actual trigger voltage/skew, stop-response distribution, signed thrust/reversal, current and power transients, thermal margins, buoyancy/inertia, and water trajectories. All patch/test outcomes above are source/software evidence. No statement here declares the assembled AUV qualified or claims that no further bugs exist.
