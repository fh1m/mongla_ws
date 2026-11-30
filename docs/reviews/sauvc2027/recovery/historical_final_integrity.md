# Final package integrity review

Checked 2026-11-30T14:13:41.192701+00:00 by `/root/tooling_full_review`.

## Result

Canonical package integrity **PASS**. This is a packaging and evidence reconciliation, not a new claim of runtime or hardware qualification.

## Canonical patches

| Patch | Repository | Changed paths | Exact worktree regeneration | Forward / reverse apply-check | SHA-256 |
|---|---|---:|---|---|---|
| 01-control-runtime | mongla_ws | 70 | Pass | Pass / pass | `262ee4beb9c0e6d134f96821e9c9d13fcd094e0905a44d04b7aa2403e55a8545` |
| 02-vision-localization | mongla_ws | 71 | Pass | Pass / pass | `2ea95c86c65c3dee68f9429b97203b8bac4b10dc65e9e1cef0578c2d866caa51` |
| 03-autonomy-interfaces | mongla_ws | 77 | Pass | Pass / pass | `cb6f64ddc8fd79a5ef647213160b9d9a134e30418cbcfca0eb035238e519cfc9` |
| 04-hengla-runtime | srot-control-board | 64 | Pass | Pass / pass | `280d4cc7b6975f5f376d6127f1c026ad9ce0d43738ec315fce1ba0fab5838f56` |

Each canonical patch SHA, base commit, ordered path list, every file SHA and byte length match its metadata and frozen worktree. All real indexes remain byte-identical. Host patches have no overlapping paths; their exact per-file patch sections and all 218 final file hashes equal the integration checkout. The board patch has 64 paths and passes forward apply-check at the clean board baseline plus reverse apply-check in its frozen worktree.

## Baseline coverage and original checkouts

Both original checkouts remain clean, including untracked-file status, at the recorded baselines:

- Mongla: `b112893ee5ae35587038a8e892e27bb26b6c735c`, 1,503 tracked files.
- Board: `db3004740a2a509f9cf39f7a74219f4a6fff8eae`, 623 tracked files.

All three baseline inventories contain exactly the same 2,126 unique paths as the actual Git trees. Every final ledger SHA-256, byte length, Git blob SHA and on-disk baseline content matched. The original inventory's `pending` labels are its pre-review state; combined and final ledgers contain 2,126 covered paths.

The final ledger distinguishes 1,453 first-party full-text reviews, 14 vendor full-text reviews, 496 generated-vendor integrity/test checks, 87 binary structural reviews, 50 generated-layout comparisons, 13 LFS pointer reads, 10 empty markers and 3 structured-data reviews. Full-text entries total 279,819 lines. Range and hash-evidence summary counts independently reconcile. This count retains prior supporting-file evidence; it does not mean all 2,126 files were freshly reviewed for the current runtime changes.

## Prior artifacts and evidence freshness

- `audit_next/vision/vision_runtime.patch`: Same exact per-file patch sections; different section ordering changes whole-file SHA. Use canonical 01..04 distribution.
- `audit_next/autonomy/autonomy_runtime.patch`: Same exact per-file patch sections; different section ordering changes whole-file SHA. Use canonical 01..04 distribution.
- `audit_next/firmware/firmware_runtime_full.patch`: Same exact per-file patch sections; different section ordering changes whole-file SHA. Use canonical 01..04 distribution.
- Stored integration static evidence covers 218 files / 183 Python files. Its path set and hashes match canonical sources; validators were not rerun here.
- Independent host-review hashes: 8 checked; stale: 0. Firmware ledger: 653 current hashes checked; stale: 0. Vision byte reconciliation: 413 current hashes checked; stale: 0. Vision handoff: 17 artifact hashes checked; stale: 0.
- Autonomy's 368-entry ledger has 61 explicit current hashes and 23 explicit baseline hashes; all match their stated snapshots. Two delegated Batighor read hashes intentionally retain pre-fix baseline bytes (`batighor.launch.py`, `views.py`); their separate current hashes match the patched files. This is labeled prior evidence, not a stale claim of current bytes.
- Firmware's 653 ledger entries equal 623 baseline files plus 30 new local files; its 64 changed paths equal 34 tracked modifications plus those 30 additions. These are different denominators from the 2,126-file prior audit and 218 changed host paths.
- Earlier audit-only issue/report archives and per-owner validation logs remain historical evidence. They are not a replacement for canonical 01–04 patches or the latest integration result. Subsystem pass counts overlap and must not be added together as unique tests.

## Validation count reconciliation

The current combined-control log says **1,434 passed, 14 skipped, 1 deselected** in 124.75 seconds. The separate skip inventory says **153 passed, 14 skipped**; it repeats tests to explain the same skip categories. The 14 are: absent `flare_order.h` (3), absent Bondor checkout (2), integration control bench not built (1), and absent `rclpy` for planner import (8). Three additional real-ROS tests were ignored, as separately reported by the parent; they are not in the pytest skip summary. Five historical INDI comparisons are from a different bench suite and are not these 14 skips.

## Limits

- Integrity checks establish exact package/source identity and applyability at pinned baselines; they do not establish vehicle readiness.
- No source edits, real-index writes, commits, branch/ref changes, remote writes, hardware access, flashing, or deployment.
- No new tests, target PlatformIO build, ROS colcon/rosidl build, live DDS graph, browser session, sensor calibration, or physical timing/actuation measurements in this packaging pass.
- Previous review coverage uses different methods, including inherited unchanged evidence, binary inspection and generated-code checks; 2126 is not a fresh-runtime-read or test count.
- Validation logs are retained run evidence. Passing host shims do not substitute for target concurrency, serial loss, electrical kill/OFF, DShot timing, or wet-vehicle validation.

Detailed commands, metadata hashes, per-check results, count reconciliation and any mismatches are in `final_integrity.json`. The reproduction script is `check_final_integrity.py`.
