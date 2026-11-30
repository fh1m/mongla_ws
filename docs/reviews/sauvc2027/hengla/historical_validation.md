# Firmware validation and limits

Baseline: `db3004740a2a509f9cf39f7a74219f4a6fff8eae`.
Worktree: `/workspace/scratch/2f20be5c0294/worktrees/firmware-runtime`.
No commits, branch/ref changes, pushes, hardware access, flashing or deployment.

## Observed results

| Check | Result | Evidence |
|---|---|---|
| Ten host behavioral families | All pass | `host_regressions_after.json` and `.txt`; runner in `test/host/run_regressions.py` |
| Second-board polarity | Both active-high and active-low pass, including unreadable boot | Same runner output; actual `setup`/`loop` compiled twice |
| Five original-baseline behavior fixtures | All five fail on their intended assertions | `host_regressions_before.json`: trim units, initial RMT timing, mission destination, encoder fault power, disarm override |
| Actuator selector actual-body probe | Invalid cases change from acceptance/wrong selection to DENIED/no mutation; valid edges retained | `channel_selectors_before.jsonl`, `channel_selectors_after.jsonl`, portable `probe_channel_selectors.py` |
| Modified complete task/comms source syntax | Pass for PICO and RMT branches | `syntax_validation.json` |
| Shared packed-frame sizes | 22 / 34 / 42 bytes for command / telemetry / config | `wire_budget.json`; actual shared header compiled by g++ |
| Root's independent MS5837 arithmetic probe | Baseline 7/9 fail; fixed 9/9 pass | `probe_ms5837_compensation.py`, `ms5837_before.jsonl`, `ms5837_after.jsonl` |
| Full patch applicability | `git apply --check` succeeds against the untouched baseline | `firmware_runtime_full.patch` |
| Isolated selector and root MS5837 patch applicability | Both `git apply --check` succeed independently against baseline | `channel_selectors_only.patch`, `ms5837_root_only.patch` |
| Whitespace / conflict markers | `git diff --check` succeeds | Final local worktree check |

The full host run includes actual modules and complete extracted production blocks
at otherwise hardware-dependent boundaries. It covers lock misses, bounded queue
capacity and refill, receive-time expiry/wrap, explicit result correlation,
terminal TX failure/retry, partial calibration failure and full-mask success,
DIVE timeout with fresh/stale/non-finite depth, and disarm dominance.

The five baseline cases deliberately use interfaces shared with the original
source. New-interface movement/report/inbox cases are not presented as baseline
compile tests. The separate selector probe handles both source versions without
depending on the new helper API. Root's MS5837 work is separately attributed and
does not imply this agent independently reproduced the manufacturer's physical
sensor performance.

The syntax check compiles these complete units with the host hardware headers:
`mav_commands.cpp`, `mav_stream.cpp`, `task_control_loop.cpp`,
`task_dshot_rmt.cpp`, `task_lora_sd.cpp`, `task_mavlink.cpp`. RMT selection is made
only in a temporary copied include directory. No production configuration is
changed to run the check. Other changed modules are compiled by their behavioral
fixtures. This does not link a complete target firmware.

## Not performed or established

- No PlatformIO/Arduino target build: `pio` and `platformio` are not installed.
  ESP32 main, RP2350 Pico and second-board target builds remain required.
- No target linker/map/flash-size/IRAM analysis or real FreeRTOS scheduling proof.
- No actual Preferences/flash hardware concurrency timing. The fixture injects a
  deterministic interleaving into the original `params::set` body with an in-memory
  Preferences boundary. The cross-core flash pause in existing #47 is unresolved.
- No sensor calibration, pressure chamber test, AS5600 electrical fault timing,
  MOSFET wiring/polarity measurement, DShot scope capture or ESC response test.
- No wet motor-direction, depth/attitude control, thrust-curve, braking-distance,
  hull allocation or gain validation. No physical tuning values were invented.
- No guaranteed end-to-end message delivery: UART acceptance and a boot-local
  operation ID do not constitute receiver acknowledgement or request correlation.
- No control-task stale-output watchdog, full queued-arming fix, calibration armed
  refusal, or atomic configuration snapshots. These remain explicitly tracked
  under existing issues, especially board #75 and #47.

## Coverage and ownership

`review_ledger.json` contains 653 entries: 623 original tracked files and 30 new
local files. There are 86 full fresh reads, one prior-full document with fresh
contract-section review, two root-reviewed MS5837 files, 534 preserved prior
coverage entries, and 30 newly authored/reviewed entries. No production/config
file in the delegated firmware scope remains pending. Preserved entries carry
their actual earlier methods, hashes and ranges rather than claiming a new
line-by-line review of vendor/generated/supporting files.

`patch_inventory.json` records all 34 modified tracked paths, 30 new paths and
the exact full-patch SHA-256. `channel_selectors_only.patch` and
`ms5837_root_only.patch` are alternative isolated review slices, already included
in the full patch; do not apply them a second time after the full patch.
