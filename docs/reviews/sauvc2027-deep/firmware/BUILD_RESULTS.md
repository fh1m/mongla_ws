# Complete software-build results

**All eight declared firmware builds completed successfully:** three targets on board main, the same three on the recovered 64-file proposal, and both ESC-flasher variants. All **1,008 ESC variants** assembled and passed the existing whole-image fingerprints and machine-code policy checks. The configurator production build, seven protocol tests and simulated browser QA also passed.

These are software build and simulated test results. They do not establish installed hardware identity or physical qualification. The runtime faults reproduced in `SCHEDULING_AND_OUTPUT_FAULTS.md` remain despite the successful builds.

## Exact source sets

| Component | Source used |
|---|---|
| Board main, all three targets | `Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae` |
| Board recovered proposal | Same base plus exact saved 64-file patch; resulting tree `de061a532ff6f81719537b8e92acb2fe0153ec9d` |
| ESC firmware | `Compasless/srot-esc-firmware@35ba14dc82552187a7e480828ea9adf29e3837b0` |
| Configurator | `Compasless/srot-esc-configurator@3c3f7bb84d706e8bf0c0262f920a25f94c00e15f` |
| Flasher | `Compasless/srot-esc-flasher@c30b843be4f7ffdf4eddaf360af30e1237712d01` |

Remote main refs were checked read-only at the start of the deeper audit and matched these baselines; the parent independently refreshed GitHub snapshots. Original source checkouts remained untouched. Isolated main worktrees were clean after all builds; the recovered and provenance worktrees contain their explicitly identified proposal changes. No remote writes, flashing or hardware actuation occurred in this subtask.

## Compiled MCU targets

| Source | Target | Result | Static RAM used / capacity, bytes | Reported program used / capacity, bytes |
|---|---|---|---:|---:|
| Board main | `esp32doit-devkit-v1` | PASS | 80,012 / 327,680 | 936,081 / 3,145,728 |
| Board recovered | `esp32doit-devkit-v1` | PASS | 81,252 / 327,680 | 939,733 / 3,145,728 |
| Board main | `pico` | PASS | 9,308 / 524,288 | 44,108 / 4,190,208 |
| Board recovered | `pico` | PASS | 9,308 / 524,288 | 44,108 / 4,190,208 |
| Board main | `second-board` | PASS | 44,080 / 327,680 | 758,601 / 1,310,720 |
| Board recovered | `second-board` | PASS | 44,080 / 327,680 | 758,765 / 1,310,720 |
| Flasher main | `esp32_4way` | PASS | 21,792 / 327,680 | 273,821 / 1,310,720 |
| Flasher main | `esp32_4way_diag` | PASS | 21,800 / 327,680 | 276,605 / 1,310,720 |

These are linker/PlatformIO size reports, not dynamic heap, stack high-water, CPU load or measured WCET. Matching main/recovered Pico size is not treated as proof of identical installed binaries. `verification.json` includes ELF/BIN/UF2/map hashes where generated.

### Resolved toolchains and libraries

- PlatformIO Core **6.2.0**, private Python **3.12.14** environment.
- `espressif32@^6.9.0` resolved to **6.13.0**. Arduino ESP32 package **3.20017.241212+sha.dcc1105b** corresponds to Arduino 2.0.17; Xtensa GCC **8.4.0**, package **8.4.0+2021r2-patch5**; esptool package **2.41100.260830** reports esptool 4.11.0.
- Raspberry Pi platform **caa384ac0e15195c163f0e69dcb153aae781e0b6**, platform 1.20.0; Arduino-Pico **50815827e7a552ef29cc84f25ae8abed4553ffcf**, package 1.60400.0; Pico SDK submodule **079c6f39023649b154152db30f1d781e884879bc**; Arm GCC **16.1.0**, toolchain package 5.160100.260719.
- Pico bidirectional DShot library **b46f54333abc30712d3ed6d0fd29ed1e686d7165**, version 1.0.2.
- ESP32 registry libraries: Adafruit BNO08x 1.2.7, BusIO 1.17.4, GFX 2.0.0, PWM Servo Driver 3.0.3, Unified Sensor 1.1.15, LoRa 0.8.0 and SH110X 2.1.15; every resolved library manifest/source hash are in `evidence/resolved_dependencies.json`.
- Native fault probes used Debian G++ **14.2.0**.

The unpinned platform/library declarations are not reproducibility locks. The recorded full commit hashes, submodule list, package manifests, compiler hashes and library file hashes identify this audit's actual resolution. A release gate should pin and reproduce them rather than assuming future builds use the same dependencies.

### Compiler warnings and provisioning history

The ESP32 flight-controller build produces an unsupported diagnostic-option warning at `src/comms/mavlink_bridge.h:16`; its GCC8 compiler does not recognize the requested warning suppression. It is repeated in multiple translation units. The completed Pico, second-board and flasher logs contain no compiler warning/error lines matching the recorded scan. This does not assert absence of all possible static-analysis findings.

Two initial ESP32 provisioning runs were interrupted while waiting on package/connectivity requests; their logs are preserved. Some official PlatformIO mirrors returned403 and the normal package manager selected another mirror. The diagnostic launcher uses finite request read timeouts and the already-reachable official registry for its connectivity probe. It does not change project code, compiler flags, authentication or package integrity checks. It also records stack traces every 45 seconds; `Timeout (0:00:45)!` in those diagnostic logs is a Python diagnostic dump, not a compiler failure. The final builds completed with exit 0.

Firmware jobs were limited to two compiler processes, with the initial Pico provisioning/build at one. The shared package manager serialized part of provisioning. No system packages were installed.

## All 1,008 ESC targets

Command, from unchanged ESC main:

```sh
python3 tools/build.py --all --assembler /absolute/path/to/asem-linux-emulated --output /absolute/path/to/esc-all --jobs 2
```

The actual absolute command, UTC start/end, **105.65 s** elapsed time and exit 0 are in `evidence/records/esc-all-1008.json`; the progress log reaches all 1,008 targets and reports the package. `evidence/esc-all-build-manifest.json` lists every target, target layout/MCU/deadtime/PWM, flash bytes, HEX hash, image hash and policy-check result. `evidence/esc-all-SHA256SUMS` lists every generated HEX digest. No image validation was skipped or weakened.

The repository's default verified build invokes native Windows `ASEMW.EXE`; an unchanged default invocation on this Linux worker was attempted and correctly rejected with `The verified build uses native Windows ASEMW.EXE; run on Windows.` It remains a distinct blocked native-Windows route.

To carry out an actual full source build here, the complete author-provided Linux ASEM-51 1.3 distribution was downloaded from `https://plit.de/asem-51/asem51-1.3-ELF.tar.gz`. Its published MD5 is `895fd5e6617f8b21b9f56484f9258c94`; the verified archive SHA256 is `5309ac4166d7c684efaa0a1c553daaccbefb51d297af5d1bff6154b3c50b91df`. The host kernel could not execute the static 32-bit i386 binary directly, so an official Debian qemu-user-static package was extracted privately, without system installation. QEMU i386 **7.2.22** executed the original assembler; absolute file arguments avoided the assembler's reproduced relative-path hang. The archive, original licenses and full extraction remain in the audit workspace; the author distribution is not repackaged as our software.

**Provenance defect:** the unchanged builder writes the Windows archive digest even when `--assembler` is externally supplied. Preserve that original manifest as evidence, but use `evidence/esc_actual_toolchain_provenance.json` for the actual Linux archive, ASEM binary, QEMU executable and wrapper hashes. The two-file correction in `patches/esc_assembler_provenance.patch` passes all 37 unit tests and a complete `A_H_5_48` rebuild with unchanged image fingerprint. Its scope is metadata, with no firmware source change.

The generated ZIP is **6,504,713 bytes**. Its digest and all constituent image digests are retained. It is a build artifact, not a qualified firmware release; `hardware_qualified` remains false.

## Configurator and flasher

On the exact configurator main, Node **24.22.3** and npm **11.19.1** completed `npm ci --ignore-scripts`, `npm run build` and `npm test` successfully. The production build verified and included 1,008 HEX targets. All **7** protocol tests passed, including simulated flash and reflash across all 1,008 supported targets and mismatch rejection before erase/write.

The first `npm run qa` failed because Chromium was missing. A private Playwright **1.56.1** Chromium **141.0.7390.37** runtime was then installed; the unchanged browser suite passed. It covers connection, scanning four channels, local flashing/readback, fixed 3D settings save, checksum rejection, download, responsive layout and disconnect. It used simulated serial ports and never requested physical devices. The first failure and successful retry both remain in the command records. npm also warned about the host's `http-proxy` environment configuration; that warning did not fail the builds/tests.

The two genuine flasher target builds are recorded in the MCU matrix. They verify compilation of the timing-sensitive bit-bang code; they do not measure electrical bit timing or prove compatibility with an attached ESC. The four local flasher channels still need mapping into the vehicle's seven physical motor slots, as tracked by [Mongla511](https://github.com/fh1m/mongla_ws/issues/511).

## Remaining evidence levels

| Question | Evidence from this audit | Still required |
|---|---|---|
| Can each declared source target build? | All8 compiled and linked; exact images hashed | Reproducible target-build CI with pinned dependencies |
| Does the ESC source match expected release machine code? | All1,008 full-image fingerprints and policy checks pass | Actual installed target/readback/configuration identity |
| Do serial/UI simulations work? | All7 configurator protocol tests and browser QA pass | Physical flasher/ESC electrical/protocol qualification |
| Can stale output and direction substitution occur? | Executable real-source fault reproducers confirm both | Reviewed fixes, source tests and hardware fault traces |
| Does 500 Hz control meet deadlines? | Source schedule and blocking paths reviewed | WCET/jitter/lock/interrupt/flash traces; justified deadline analysis |
| Are camera exposures synchronized? | Architecture/identity/resource acceptance specified | Electrical vendor specification, actual exposure/skew measurements |
| Is the seven-thruster AUV water-ready? | Source build evidence and remaining defects are concrete | Installed manifest, mapping/polarity, force/current/thermal calibration, kill qualification and staged water tests |

The alternate ESP32 RMT backend was not rebuilt with a changed configuration because it is not one of the declared final-build environments. Ground-station/Bondor target builds are outside this deeper firmware subtask. No HIL, physical reset injection, sensor disconnection, camera capture, motor operation or water trial occurred. These limits must remain visible when this material is transferred or cited.
