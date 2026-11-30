# Bondor integration follow-up — 30 November 2026

## Result

Bondor now has a reproducible production build and executed connection/store/UDP integration checks. This review implements concrete fixes for cross-session writes, wrong-source telemetry, addressed ACK handling, retired-link callbacks, pending serial opens, capped evidence history and UDP port contention. It also corrects a consequential false promise about bench-mode persistence.

The production main/preload/renderer bundles and Electron native serial binding build successfully. **All 15 behavioral checks pass under both Node 24.22.3 and the packaged Electron 33.4.11 Node 20.18.3 runtime. The same tests on the unmodified baseline fail 13 and pass 2.** These counts overlap: they are not 30 independent tests.

The native desktop smoke attempt did not complete in this execution environment. Native launch logs contain denied socket/netlink/udev operations and a process crash; the host's Chromium wrapper is missing its binary, and a separate Playwright browser download returned HTTP 403. No screenshot, successful GUI session, physical serial test, radio test, installed-device identity, full-vehicle latency result or water qualification is claimed.

## Exact baseline and scope

- Ground station: `Compasless/srot-ground-station@444f29a87c4eaaa9370c56784e842e355421de2a`.
- Paired board source: `Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae`.
- All 35 authored TypeScript/TSX files were inspected. The candidate source inventory has 5,579 lines; this is inventory, not a claim of line coverage or freedom from defects.
- Bridge `src/groundstation/main.cpp` and its compact wire header were read. The shared LoRa header is byte-identical to the board baseline. Vendored generated MAVLink headers were used by the integration codecs/build contracts, not independently audited line by line.
- No board/radio firmware or wire constants change in this patch. Main, preload and renderer must be deployed from the same build because the internal IPC envelope now carries connection/source provenance.

## Findings repaired

| Finding | Implemented behavior | Existing owner / status |
|---|---|---|
| Companion or another vehicle heartbeat overwrites the armed state | Accept vehicle telemetry only from the fixed command target 1/1; propagate source IDs in IPC and recheck in the store | [#8](https://github.com/Compasless/srot-ground-station/issues/8) |
| Vehicle move ACK addressed to companion 255/191 appears as Bondor feedback | Refuse nonzero foreign ACK recipient fields; retain legacy zero-target compatibility, which does not prove ownership | Additional executed evidence for #8 |
| Retired link's delayed error/close stops successor heartbeat or injects bytes | Bind callbacks and parser to a connection generation; invalidate before closing; destroy retired parsing streams | Partial [#13](https://github.com/Compasless/srot-ground-station/issues/13); automatic serial reconnect remains open |
| Disconnect while serial open is pending leaves a live descriptor and toggles DTR after cancellation | Close the eventual descriptor before DTR/asserting connected; ignore retired data/status/writes | Additional executed source test for #13 |
| An import/save crosses to a replacement connection | Clear cached configuration, cancel pending parameter flushes, bind async work and import preview to its session, and reject stale import/save IPC in main | [#5](https://github.com/Compasless/srot-ground-station/issues/5) |
| Renderer reload loses connection state and disables commands | Read the current main-process status after subscribing; a later event takes precedence over the snapshot | Partial [#9](https://github.com/Compasless/srot-ground-station/issues/9); heartbeat/UI liveness coupling remains open |
| Save failure and blackbox statuses disappear after display buffers fill | Use monotonically increasing local sequence IDs instead of capped array lengths | [#10](https://github.com/Compasless/srot-ground-station/issues/10) |
| Connecting Bondor to an occupied UDP port steals the companion's stream | Refuse detected conflicts, then use an exclusive final bind to close the probe/bind race | New concrete integration correction; configure a distinct router endpoint for Bondor |
| Bench-mode banner says the wildcard is temporary | State the actual immediate persistence and keep the explicit restore action visible | Corrects the premise in [#1](https://github.com/Compasless/srot-ground-station/issues/1), second finding |

### Bench mode is already persistent without pressing Save

The complete call chain is:

1. [DiveView](https://github.com/Compasless/srot-ground-station/blob/444f29a87c4eaaa9370c56784e842e355421de2a/bondor/src/renderer/src/views/DiveView.tsx) sends `PARAM_SET FS_GCS_COMPID=0`.
2. [onParamSet](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/mav_commands.cpp) calls `params::set(name,value,&persisted)`.
3. [params::set](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/params.cpp) writes an ordinary parameter through `Preferences.putFloat` immediately. `FS_GCS_COMPID` is an ordinary row.

`tests/probe_bench_persistence.py` extracts and compiles that exact function body with an in-memory Preferences adapter. One call writes the wildcard and a modeled reload reads zero, with **zero calls to saveAll**. This establishes the source behavior for a successful NVS write; it is not an actual flash power-cycle test. The recovered 64-file board proposal retains the same setter semantics.

The earlier explanation that an import or Save *makes* bench mode persistent was incomplete: it is already persistent after the initial parameter write. Reboot does not restore 191. Explicitly restore the flight identity and read it back before autonomous use. No unilateral firmware wire change is invented to make a saved parameter act temporary.

### UDP is an ownership boundary

The original source probes a port, notices that another process owns it, then deliberately binds it anyway with `SO_REUSEADDR`. Receiving telemetry after that can be evidence that Bondor took the companion's stream. A prominent warning cannot repair the companion's lost ACKs.

The executed integration test creates a real incumbent UDP socket with `reuseAddr: true`, opens Bondor on that same port, and sends 20 numbered datagrams. The corrected implementation remains disconnected and leaves all 20 with the incumbent. The original fails the assertions. This is a local Linux socket test, not a measurement of a deployed MAVLink router.

## Validation and commands

Run in `bondor/`:

```sh
npm ci
npm run typecheck
npm run build
npm test
npm run rebuild
```

The install in this environment was performed as `npm ci --ignore-scripts`, followed by the Electron download and `npm run rebuild` explicitly. The latter completed. No package lock or dependency version was changed.

To execute the same tests with the application's actual Electron Node ABI:

```sh
ELECTRON_RUN_AS_NODE=1 node_modules/electron/dist/electron --test tests/*.test.cjs
```

To repeat the firmware persistence probe:

```sh
python3 tests/probe_bench_persistence.py /path/to/srot-control-board
```

To apply the same behavioral tests to another source tree, point `BONDOR_SOURCE_DIR` to that tree's `bondor/src`; dependencies must be available through its normal Node resolution path. Baseline and candidate logs are retained in `evidence/`.

| Check | Result |
|---|---|
| Locked npm dependency install | 373 packages installed |
| Node and web TypeScript checks | Pass on baseline and candidate |
| Main, preload and renderer production bundles | Pass on baseline and candidate; 971 renderer modules transformed |
| Electron serialport rebuild | Pass |
| Native binding under Electron 33.4.11 / Node 20.18.3 / ABI 130 | Loads; serial enumeration returns `[]` |
| Node regression and real loopback suite | 15 pass, zero skipped |
| Same suite under Electron's Node runtime | 15 pass, zero skipped |
| Same suite against unchanged baseline | 13 fail, 2 pass |
| Exact firmware setter with Preferences adapter | Single setter persists wildcard without a save command |
| Full graphical Electron session | Attempted, not qualified |
| Physical USB, LoRa, MCU timing, vehicle identities | Not observed |

The UDP tests use actual sockets, actual node-mavlink encoders, packet splitter/parser and the declared mappings. They exchange a Bondor heartbeat from 255/190, a SROT command targeted to 1/1, vehicle and foreign heartbeats, addressed ACKs and signed ESC RPM. Serial lifecycle tests use the real SerialLink source with an explicitly simulated serial backend. Store tests use deterministic timers and simulated Electron IPC.

## Bridge target for compiler CI

The repository declares exactly one firmware environment:

| Item | Value |
|---|---|
| Source | `444f29a87c4eaaa9370c56784e842e355421de2a` |
| Command | `pio run -e groundstation-esp32` |
| Platform | `espressif32@^6.9.0` |
| Board / framework | `lolin_c3_mini` / Arduino |
| Source filter | `src/groundstation/` |
| Native USB flag | `ARDUINO_USB_CDC_ON_BOOT=1` |
| Radio dependency | `sandeepmistry/LoRa` (not version-pinned in the repository) |
| Wire dependencies | vendored `lib/mavlink`, shared 41-byte `lora_telem_proto.h` |

This pass does not claim a new local bridge compile. The shared ESP32 Arduino framework download was blocked by the environment's official-mirror HTTP 403 responses. The target is handed to the root compiler CI matrix. A successful compile remains distinct from SX127x timing and USB CDC behavior on the installed board.

## Remaining concrete risks

These are not closed by the 15 passing checks:

- [#1](https://github.com/Compasless/srot-ground-station/issues/1): motor-test keep-alives lack unmount/blur cleanup. The bench-mode persistence wording is corrected; the keep-alive finding remains.
- [#2](https://github.com/Compasless/srot-ground-station/issues/2) and [PR4](https://github.com/Compasless/srot-ground-station/pull/4): individual telemetry signals still lack expiry/unknown rendering. Connection reset clears old sessions but does not qualify a frozen sensor within one session.
- [#3](https://github.com/Compasless/srot-ground-station/issues/3): firmware behavior threshold is still 2, below the audited board revision. This requires a supported-pair policy, not an arbitrary version bump.
- [#7](https://github.com/Compasless/srot-ground-station/issues/7): radio commands lack expiry/stop priority; retries and parameter gap-fill share a finite uplink queue. Desktop session cancellation cannot recall already queued radio packets.
- [#9](https://github.com/Compasless/srot-ground-station/issues/9): main-process heartbeat can outlive a failed renderer; macOS window recreation also re-registers IPC handlers because connection construction lives inside `createWindow()`.
- [#11](https://github.com/Compasless/srot-ground-station/issues/11): compact radio telemetry cannot communicate all sensor invalidity and forwards the temperature sentinel.
- [#12](https://github.com/Compasless/srot-ground-station/issues/12): gamepad enable survives link/pad loss; neutral/focus/deadman behavior still needs repair.
- [#14](https://github.com/Compasless/srot-ground-station/issues/14): recorder is RAM-only and uses wall time. Local sequence IDs fix the capped-history defect; they do not make recording durable or clocks monotonic.
- [#15](https://github.com/Compasless/srot-ground-station/issues/15): UDP auto-learn still retargets to arbitrary sender addresses. Filtering decoded MAVLink source IDs does not authenticate or pin the UDP peer. Use an explicit router peer while this is unresolved. DTR/reset electrical behavior, UI argument validation and firmware radio-init failure reporting also remain open.
- `AttitudeIndicator.tsx` places the zero-pitch horizon at SVG `y=0` while the fixed reference is at `size/2`; the visual geometry needs correction and desktop verification. The numeric attitude is a separate field.
- `ParamControls.tsx` supplies HTML min/max hints but `commit()` only checks finiteness. It is not a range-enforcement boundary; coordinate with [board #48](https://github.com/Compasless/srot-control-board/issues/48).
- The Mission tab is an explicit placeholder, not an implemented mission upload/control path.

A connection generation is not a hardware serial number or a cryptographic identity. Legacy ACKs with zero recipient fields and untargeted save STATUSTEXT cannot uniquely identify a concurrent client's request. All hardware qualification and true full-load mission timing remain separate evidence requirements.
