# Hengla recovery handoff for the final Mongla build

This PR preserves the complete **64-file Round 4 firmware patch** for `Compasless/srot-control-board`, whose firmware is Hengla. It is paired with [Mongla PR #508](https://github.com/fh1m/mongla_ws/pull/508). It is stored here under the author's explicit fallback instruction because GitHub refused creation of a board review branch with `403 Resource not accessible by integration` on 30 November 2026.

This directory is a transfer and review package. Applying it to the Mongla checkout would be incorrect. It does not install firmware or change host runtime behavior.

## Exact source identity

| Item | Identity |
|---|---|
| Board baseline | `db3004740a2a509f9cf39f7a74219f4a6fff8eae` |
| Original composed board tree | `de061a532ff6f81719537b8e92acb2fe0153ec9d` |
| Recovered board tree | Exactly the same tree; independently reconstructed from all 64 saved files |
| Host baseline | `b112893ee5ae35587038a8e892e27bb26b6c735c` |
| Host recovered PR | [#508](https://github.com/fh1m/mongla_ws/pull/508) |
| Firmware behavior revision after patch | 15 |
| Parameter-default revision | 4, unchanged |

The adjacent JSON records the canonical patch digest and resulting file hashes. The patch is a plain diff, not an instruction to flash or an assertion that it passes a target build.

## What is implemented in the recovered patch

MS5837 second-order compensation; conservative handling of unreadable power controls; final disarm precedence at the output path; valid cold-start DShot stop frames; integral-effort conservation during trim transfer; selector validation; truthful movement and motor-detect terminals; and bounded command/persistence ownership with requesting-peer identity. Read `historical_proposed_PR.md` and the patch itself for scope.

The new final CAD and three-camera capability are **additional work**. This patch does not implement the seven-thruster production allocation, timer-driven stereo trigger service, verified frame association, or the missing vision/odometry consumers. Those contracts are in the companion ecosystem review and the new board design document in this directory when supplied.

## Transfer to a review branch

Use a clean clone of the board repository at the baseline above. Create an isolated review branch; do not apply to or push the default branch. From that board checkout:

```bash
git switch -c review/mongla-r4-hengla db3004740a2a509f9cf39f7a74219f4a6fff8eae
git apply --check /path/to/04-hengla-runtime.patch
git apply /path/to/04-hengla-runtime.patch
git diff --check
```

Inspect the 64-file diff, coordinate the host schema migration, and open a board PR. The other firmware patch slices preserved inside the historical archive overlap this canonical patch and must not be applied again.

## Evidence and acceptance boundary

The historical evidence is retained without rewriting its dates or claiming that it ran today. It reports ten host-executed firmware behavioral families, PICO/RMT changed-unit syntax checks using hardware shims, and MS5837 reference arithmetic improving from seven failing temperature cases to nine passing cases. **It does not contain a complete ESP32/Pico/second-board target build, on-device scheduling result, oscilloscope trace, or water test.**

Current recovery independently verified the exact composed tree and patch applicability. Required next gates are real pinned-toolchain builds, queue/flash/deadline and output-age verification, kill/disarm/output-waveform checks, final seven-channel mapping, measured custom-thruster force calibration, and bounded wet tests. Existing board watchdog, configuration-coherence, flash-blackout and admission issues remain open.

Files prefixed `historical_` and `HISTORICAL_PATCH_APPLICATION.md` are original review evidence. Their earlier statements that no remote submission was authorized describe the earlier session; the current user explicitly requested these PR submissions. No historical claim is a deployment approval.
