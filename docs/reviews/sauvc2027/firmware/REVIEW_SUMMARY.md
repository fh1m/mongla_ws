# Firmware chain review: final Mongla, SAUVC 2027

Audit date: 2026-11-30. The user confirmed the final body is built, two side roll thrusters have been incorporated, and water testing is expected in approximately one week. The final CAD contains **seven motor/propeller assemblies total**, including those two additions; the physical build has not been inspected here. This report distinguishes current source, recovered code submitted for review, open proposals, mathematical inferences and unperformed physical qualification.

## Deliverables

- `board/SAUVC_2027_FIRMWARE_CONTRACT.md`: current capabilities, final geometry migration, trigger hardware/clock/identity contract, missing operations and navigation streams, link budget and staged acceptance.
- `esc/SAUVC_2027_THRUSTER_QUALIFICATION.md`: fixed-3D source behavior, release identity, RPM/EDT boundary, custom-thruster measurement plan and qualification gates.
- `configurator/SAUVC_2027_VEHICLE_COMMISSIONING.md`: seven physical thrusters through the existing four-channel flasher; bank-scoped identity, verified artifacts/settings and physical evidence.
- `reproduce_rpm_evidence.py` and `rpm_evidence.json`: exact-source host C++ reproducer for stale direction sign and EDT rejuvenation of an old RPM sample.
- `issues_and_updates.json`: three new issue drafts and updates to existing board issues/PRs, with explicit canonical target and fallback repository fields.
- `verification.json`: audited heads, commands, observed results and boundaries.
- `artifact_hashes.json`: SHA-256 values for every file in this packaged firmware directory except the manifest itself; paths are relative to this directory.
- `PACKAGE_PROVENANCE.md`: source-audit identity, editorial clarifications, confirmed publication links and the distinction between source and packaged hashes.

The fetched `existing_board_issues.json` was used only for deduplication and is intentionally excluded from this package.

## Reviewed baselines

| Repository | SHA | Scope |
|---|---|---|
| `Compasless/srot-control-board` | `db3004740a2a509f9cf39f7a74219f4a6fff8eae` | Config/pins, MAVLink dispatch/streams/TX, mixer, arming entry paths, Pico command/output/RPM/EDT, protocol boundaries and selected existing issue/PR claims. |
| `Compasless/srot-esc-firmware` | `35ba14dc82552187a7e480828ea9adf29e3837b0` | Fixed-3D decoder/commands, startup/reversal/stall/stop, thermal scheduler/defaults, qualification/release identity, test suite. |
| `Compasless/srot-esc-configurator` | `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f` | Target identity, HEX/digest/preflight/readback, settings verification, channel count, export provenance, build/tests and attempted UI QA. |
| `Compasless/srot-esc-flasher` | `c30b843be4f7ffdf4eddaf360af30e1237712d01` | Narrow dependency review: four actual output pins, protocol init state, transmit/receive timing rules, full-page receive bounds. No full build or input-security audit. |
| `Compasless/srot-ground-station` | `444f29a87c4eaaa9370c56784e842e355421de2a` | Narrow dependency review: mirrored protocol/movement/function identities, companion-vs-GCS heartbeat identity, visible bench wildcard, LoRa bandwidth constraints. No full Bondor/bridge audit or tests. |
| `bastian2001/pico-bidir-dshot` | `b46f54333abc30712d3ed6d0fd29ed1e686d7165` | Selected `BidirDShotX1` implementation/header: throttle-vs-raw-command mapping, unsigned eRPM, EDT decoding and PIO resource allocation. Board dependency is not pinned. |

All repository facts in the targeted documents refer to these baselines unless stated otherwise. The configurator's released firmware archive has a separate pinned source commit and digest; it is not implicitly the current ESC main tree.

## Priority findings

1. **The default mixer does not match the final hull.** Current firmware still assumes eight thrusters in a fixed vectored layout. The final seven-thruster CAD is ideally rank six, with important axis-dependent single-failure limitations. Preserve the eight-slot wire protocol and define a verified seven-motor profile with one disabled slot. Existing geometry issues/PRs own this work.
2. **Unsigned rotor telemetry is being presented with an inferred sign that can remain stale indefinitely.** The exact-source reproducer demonstrates that a missing <60 RPM sample prevents sign transition for arbitrarily repeated reverse-command samples. Physical rotor sign was not measured. Introduce uncertainty/provenance rather than relabelling sign from the command.
3. **EDT traffic can keep stale RPM feedback eligible indefinitely.** The same timestamp is used for presence and speed. Ten seconds of temperature-only packets preserve a stale filtered RPM in the PI path. Extend existing board issue #62; use separate family stamps and once-per-measurement integration.
4. **The requested hardware-synchronized stereo/navigation loop does not yet exist in production board code.** Trigger generation, `TIMESYNC`, acquisition/trigger metadata and vision consumers are absent. The host has disabled legacy producers with nonstandard field/frame semantics; enabling them without a negotiated migration would be incorrect.
5. **Critical existing safety issues remain outside the recovered patch.** Joystick ARM/toggle still bypass `canArm`, and output-task watchdog, kill restoration, leak configuration and ESC-reset reauthorization require their existing owners' tests. Do not present submission of the recovered patch as a readiness certificate.
6. **The custom ESC release remains hardware-unqualified.** The fixed-3D specialization preserves an upstream 3D concern, thermal protection defaults to disabled, restart/reversal dynamics are not instantaneous, and EDT must be explicitly enabled and restored after stops. Exact hardware qualification is the immediate requirement.
7. **The four-channel configurator limit is correct for its flasher.** The missing addition is multi-bank physical-unit provenance for the intended seven-motor configuration, with verified firmware/settings and separate physical qualification evidence.

## Existing work reconciled

The board has many open proposals already. The review specifically checked titles/bodies for the current open issue/PR set and Mongla issues #407–506. Reuse board issues #6/#41/#44/#46/#56/#62/#67/#76/#80/#82 and PRs #4/#5/#11/#17/#18/#39/#75/#84 where applicable. Mongla #495 already addresses rejection of a full-rank seven-thruster geometry; #501–504 already cover configuration generation, family acquisition age, typed operations and vision provenance.

The older five-DOF CAD premise and OV9281 stereo hardware premise are superseded. Do not close a geometry issue as solved merely because the ideal matrix has rank six; the output map, force signs, bounds and allocator implementation remain unverified.

The 64-file recovered board patch is review material. A byte comparison confirmed that its Pico main, mixer and arming files equal the reviewed baseline; the joystick direct-arm path remains present in its modified MAVLink command file. Separate patch scope from outstanding work in the handoff PR.

## Verification and limits

The ESC suite passed 34 tests. The configurator installed dependencies, built, and passed seven test cases with the 1,008-target catalog. Its UI QA could not launch because neither the expected Playwright browser nor a real system Chromium binary exists in this environment. A host-compiled reproducer exercised exact Pico source fragments and generated the attached JSON.

No ESP32/RP2350 firmware build, new full 8051 target build, complete processor simulation, physical flash, on-board binary identification, electrical measurement, USB camera test, load-cell test, thermal test, pressure test or water test was performed by this audit. Root may report separately verified recovered-patch tests; they do not expand this audit's physical coverage.

The following remain explicitly unaudited or unresolved:

- Actual SROT PCB revision, schematic/netlist, component BOM, copper routing, power and ground integrity, level translation, EMI, ESD, connector/penetrator pinout, and independent physical kill circuit.
- Actual ESP32/Pico/ESC binaries, bootloader revisions, flash settings, stored NVS values and operator parameter changes installed in the vehicle.
- Camera exact module revisions, vendor trigger specification, sensor-to-USB timing behavior, exposure/readout limits, USB bandwidth topology, external trigger input voltage, available exposure outputs, underwater housing dimensions and port optical geometry.
- Exact custom motor winding/pole count, ESC hardware target, propeller handedness/geometry, sealed thermal behavior, current limits, thrust/RPM maps, reversal reliability and physical failed-thruster authority.
- Full audit of every vendored MAVLink/Arduino/SDK/driver implementation, every UI screen, all flasher raw command/error sequences, and every ground-station/LoRa path.
- Observability and estimator consistency on real trajectories; depth/flow scale, underwater refraction, visual model accuracy and mission-level success. The other agents provide CAD and host/perception analysis; no claim of demonstrated autonomy follows from the contracts here.

## Publication routing

Canonical targets are the three Compasless repositories listed in the per-repository deliverables. Actual branch and issue creation attempts in those targets were rejected with `403 Resource not accessible by integration`. The user authorized storing otherwise unpublishable work in Mongla for transfer. Confirmed submissions are [host recovery PR #508](https://github.com/fh1m/mongla_ws/pull/508), [Hengla handoff PR #512](https://github.com/fh1m/mongla_ws/pull/512), [ESC qualification PR #513](https://github.com/fh1m/mongla_ws/pull/513), and issues [#509](https://github.com/fh1m/mongla_ws/issues/509), [#510](https://github.com/fh1m/mongla_ws/issues/510), [#511](https://github.com/fh1m/mongla_ws/issues/511). The configurator commissioning proposal is submitted as [PR #514](https://github.com/fh1m/mongla_ws/pull/514). These submissions do not constitute merging, deployment or hardware qualification. Existing-work comment drafts remain preserved without asserting that each canonical comment was posted.
