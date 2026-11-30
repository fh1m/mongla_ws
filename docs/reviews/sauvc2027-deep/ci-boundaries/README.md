# Deterministic boundaries for the two remaining Humble CI failures

## Reviewable patch

Base: `77a2026437a19891aec795f12444c0ddb17cf013` (PR508). Only these two test files change:

- `src/mongla_control/test/test_param_replies_survive_concurrency.py`
- `src/mongla_vision/test/test_runtime_capture_and_build_contracts.py`

Patch: `ci_boundary_fixtures.patch`, SHA256 `976362a30938122d8bb2d37bf0d8a53b7e69f94ff4826468b522faa0afbf60b4`.
Resulting Git tree: `aac834c8ed2b0d245ba7b781dd99d79c14f0cdf3`.

No production code, deadline, capture-hold duration, CI filter, skip or expected returned parameter value is relaxed. The original 51-file host audit package remains unchanged. No remote publication was performed by this child task.

## CI evidence and what can be inferred

Root supplied the exact Humble job 142101305999 log from run 46490448453: **6207 passed, 2 failed, 80 skipped**, in 509.80 s. The failures are the concurrent parameter-read test (`{'role': None, 'gain': None}`) and the valid OpenCV capture case (one PNG instead of two). Root separately verified that the corresponding Jazzy job passed **6209 tests**, and PR532's identical runtime plus receipt-benchmark files passed both full ROS distro jobs (**6224 passed, 80 skipped** each).

Those passes do not prove the fixtures are reliable. The failures alone also do not reveal the precise historical thread/clock interleaving. The pinned-base probes below demonstrate legal schedules under which the original fixtures fail while production behavior is correct. That sufficient causal defect, source inspection and explicit mutation controls justify test repairs without changing production behavior.

## Parameter replies: causality replaces a timer

The old helper launched a board-response thread, slept 50 ms, then emitted both replies. It started **before** either request thread. Scheduling that response thread first can put both reply receipt timestamps before the later request timestamps. `_send_param_and_wait()` correctly refuses those stale entries. The pinned probe waits until the old helper has sent its replies, then starts the two request threads, reproducing exactly two `None` values.

The repaired helper replaces the per-instance fake send methods. The first actual send records its parameter name and returns immediately; it does not wait while production holds `_tx_lock`. Once both expected sends have occurred, the helper feeds every reply through the actual `note_param_value()` demultiplexer and exposes only the last reply in pymavlink's single slot. This models a completed reply burst and makes the lost-earlier-value regression unambiguous. Both reply orders are tested. The `1.0s` production call timeout and exact `{'role':2.0,'gain':1.0}` result remain unchanged.

The set-parameter echo uses the same causal send boundary. The single-slot fallback test now answers from its fake send rather than an unrelated sleeping thread, retaining the actual fallback code path.

## Capture: frame times replace clock-resolution luck

The old fixture stopped after two real sharpness calls and used `HOLD_S=1e-9`. A positive threshold does not make elapsed time positive when adjacent `time.time()` reads are equal. A frame can start a hold without completing it; two sharpness calls therefore need not produce two captures. The pinned probe holds time constant within a frame and advances it between frames, reproducing one PNG with the original test.

The repaired fixture keeps the production `HOLD_S` (currently 0.5 s) and replaces only `guide_capture`'s module-local clock reference. It supplies four frame timestamps, each constant within the frame and separated by one hold interval. Frames 1/3 start their holds and 2/4 complete them. Real chessboard detection, subpixel refinement, sharpness estimation and PNG writing still run. Assertions now include:

- Four actual sharpness calls and valid step progression `[0,0,1,1]`, ending at step 2.
- Exactly `cal_000.png` and `cal_001.png`, with each decoded PNG pixel-identical to the original BGR image.
- Measured sharpness within the unchanged valid threshold.
- For the NaN branch, four real calculations, step 0 throughout, no saved image and `sharp is None`.

Loop termination is tied to the fourth real chessboard-detection call, so skipping sharpness cannot create an infinite test. Unexpected sleep after premature step exhaustion fails the test explicitly.

## Executed evidence

| Run | Exact outcome | Meaning |
|---|---|---|
| `negative_schedules_pinned_v2.log` | 2 failed, 1.37 s | Expected negative result: original tests loaded from exact base Git objects fail under controlled legal schedules |
| `positive_boundaries.log` | 12 passed, 0.63 s | Both complete affected test modules with repaired fixtures |
| `mutation_oracles.log` | 3 failed, 2.31 s | Expected negative controls: removing named demultiplexing loses role/gain respectively in the two reply orders; reverting sharpness extraction to `float(stats)` prevents valid capture |
| `ruff.log` | All checks passed | Both changed files under `F,E9`, Python 3.10 syntax target |
| `diff_check.log` | Empty, successful | No whitespace errors in the staged patch |

The negative controls are executable audit artifacts, deliberately outside the repository's normal test suite. They are expected to fail and are not counted as product regressions or passing tests. `test_negative_schedules.py` reads the original sources with `git show` at the pinned base, so the reproduction remains valid after the working tests are repaired. Production files are never mutated by `test_mutation_oracles.py`; the deliberate defects live only in test objects or an in-memory module copy.

The 12-test positive run used Python 3.12.14, pytest 8.4.2, numpy 1.26.4, OpenCV-headless 4.10.0.84 and pymavlink 2.4.49; the exact environment is recorded in `environment.json`. This focused run does not claim a new full Humble or Jazzy suite result.

An independent child review read the final diff and found no blocking regression, confirmed the transmit-lock/deadlock constraint and capture timing/oracle coverage, and requested the wording distinction between a demonstrated possible schedule and an unobserved exact CI interleaving. That correction is included.
