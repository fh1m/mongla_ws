# SAUVC2027 deep firmware build and fault audit

Completed 1 December 2026 (Asia/Dhaka). This is a review and implementation handoff. It contains no hardware qualification or authorization to flash/actuate.

## Outcomes

- **8/8 declared MCU target builds pass:** board main and recovered proposal each compile ESP32, RP2350 and second-board; both flasher targets compile.
- **1,008/1,008 ESC variants build and match existing binary/policy checks.** Actual alternate Linux ASEM/qemu provenance is explicit; the native Windows default invocation remains separately blocked on Linux.
- Configurator production build, **7/7 protocol tests** and full simulated Chromium browser QA pass.
- Real-source fault probes confirm stale armed output on both board versions, owned by existing [board PR75](https://github.com/Compasless/srot-control-board/pull/75).
- A distinct new reproduction shows a calibration mutex miss changing motor direction from −1 to +1, changing raw DShot 247 to 1248 under unchanged demand while armed.
- A bounded two-file ESC build-provenance correction passes **37 tests** and a complete target rebuild. It changes metadata/tests, not firmware behavior.

Read [BUILD_RESULTS.md](BUILD_RESULTS.md) for exact targets, versions, memory, commands, warnings and limitations. Read [SCHEDULING_AND_OUTPUT_FAULTS.md](SCHEDULING_AND_OUTPUT_FAULTS.md) for source-grounded scheduling, watchdog/kill/reset/identity analysis, mathematical acceptance criteria, camera-trigger resource constraints and required hardware traces.

`verification.json` is the machine-readable build/command matrix. `issues_and_updates.json` contains **two new issue drafts and six existing-owner updates**, also rendered in `existing_work_updates.md`. The parent agent centralizes publication; this agent made no remote writes. The owner graph preserves existing board#6/#41/#42/#44/#46/#47/#48/#51/#60/#62/#67/#71/#75/#76/#80/#82 and Mongla#509–#514, rather than duplicating the existing control/vision work.

## Reviewable code and evidence

- `patches/esc_assembler_provenance.patch` and its README: exact base, scope and validation.
- `probes/`: executable real-source reproducers, source hashes and recorded results. They demonstrate faults under explicit mocks; their simulated milliseconds are not MCU measurements.
- `evidence/records/`: successful builds/tests plus superseded provisioning failures and exact command records.
- `evidence/resolved_dependencies.json`: resolved platform/compiler/library versions, full Git/submodule refs and file fingerprints.
- `evidence/esc-all-build-manifest.json`, `esc-all-SHA256SUMS` and `esc_actual_toolchain_provenance.json`: all 1,008 target records, hashes and truthful toolchain attribution. Preserve the original manifest's provenance defect as evidence, using the sidecar to identify the actual toolchain.
- `artifact_hashes.json`: exact publication-file hashes, excluding the manifest itself.

The 6,504,713-byte generated ESC ZIP remains at `audit_deep_20261201/firmware/builds/esc-all/Compasless-SROT-ESC-v0.4.0.zip`, SHA256 `3e8de1a97cce45e7e10d001cbc5d4bb11849d5d82bc0bbcff58dfd5fa7c59702`. It is deliberately identified separately from this report package; the parent can preserve it as a build artifact without presenting it as a qualified release. Original vendor distributions/licenses and local compiler intermediates are retained in the audit workspace and not represented as our authored software.

The final CAD contains **seven motor/propeller assemblies**; the physical build was not inspected. Firmware still has eight logical slots and its legacy mixer; board#82 owns reconciliation. Camera specifications, physical trigger wiring, installed images, task deadlines, kill polarity/timing, motor force curves, thermal/current limits and underwater closed-loop behavior remain unmeasured. Successful compilation does not close those gaps.
