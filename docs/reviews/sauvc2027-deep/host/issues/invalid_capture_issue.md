# Invalid camera clocks must never become fresh control evidence

## Scope and reproduction

The PR508 recovery at `c4cbaedd6c83fc40a18930dd1d037e498afb4bef` carries stream identity/generation and capture ordering. Those checks alone do not establish capture freshness. In the current code, `capture_monotonic()` returns `(arrival_monotonic, nonempty_reason)` for a missing/zero stamp, a stamp over 5 s old, or one more than 0.5 s ahead of the local wall clock. `LockFramesMixin._on_det()` and `PoseFuseNode._on_pose()` ignored that refusal when admitting detections or pose support. They also advanced `StreamGate` first, so a rejected-in-principle future timestamp could block later valid frames.

Actual generated Jazzy messages and actual callbacks reproduced four failures: ±10 s timestamp error for each consumer. The ladder installed a target box, and pose fusion published a derived pose message. No physical camera was present. The exact negative result is retained in `logs/invalid_capture_before_fix.log`: **4 failed**. The accidental unchanged-code rerun is also retained as `logs/invalid_capture_after_fix.log` (**4 failed, 13 passed**); it must not be described as a successful fix. The corrected rerun is `logs/invalid_capture_after_fix_v2.log`: **17 passed**.

Source links at the reviewed recovery:

- [Clock conversion](https://github.com/fh1m/mongla_ws/blob/c4cbaedd6c83fc40a18930dd1d037e498afb4bef/src/mongla_vision/mongla_vision/stamps.py)
- [Ladder detection intake](https://github.com/fh1m/mongla_ws/blob/c4cbaedd6c83fc40a18930dd1d037e498afb4bef/src/mongla_vision/mongla_vision/lock_frames.py)
- [Pose fusion intake](https://github.com/fh1m/mongla_ws/blob/c4cbaedd6c83fc40a18930dd1d037e498afb4bef/src/mongla_vision/mongla_vision/pose_fuse_node.py)
- [Stream ordering](https://github.com/fh1m/mongla_ws/blob/c4cbaedd6c83fc40a18930dd1d037e498afb4bef/src/mongla_vision/mongla_vision/detection/stream.py)

## Bounded correction in the PR508 follow-up

Both detection/pose intake callbacks now check the clock result **before** mutating the stream watermark, identity, rung, or pose window. A nonempty reason causes refusal. The ladder logs the refusal once. The adjacent hull-yaw input (`PoseFuseNode._on_state`) now applies the same rejection before admitting yaw to the capture-time history. A second negative run reproduced **3 failures** for old/future/zero hull-yaw clocks (`logs/invalid_yaw_clock_before_fix.log`, 2 other tests deselected), then the combined timestamp, yaw-at-capture, and mirror-geometry rerun passed **46 tests** (`logs/invalid_capture_and_yaw_after_fix.log`). The converter documentation makes its fallback diagnostic only. A following current frame can immediately recover, and the existing producer/generation and ladder contracts remain in place.

Regression tests:

- `test_stamps.py::test_invalid_capture_never_seeds_or_poison_the_ladder_stream[10.0/-10.0]`
- `test_pose_fuse_capture_age.py::test_invalid_capture_does_not_enter_pose_support_or_block_recovery[10.0/-10.0]`
- `test_pose_fuse_capture_age.py::test_invalid_state_clock_never_becomes_capture_paired_yaw[10.0/-10.0/None]`

The tests check both no authority/publication from the invalid frame and recovery on valid evidence, rather than merely checking a helper return value.

## Remaining acceptance across the photon-to-thrust path

1. Reject or explicitly quarantine unsupported V4L2 clock semantics; retain kernel sequence, buffer flags, timestamp event semantics, and clock validity. A wall-looking number alone is not proof of exposure.
2. Prevent camera-health recovery, restart, decode, ROS publication, and derived observations from promoting invalid/unknown capture provenance to fresh authority. Preserve raw timestamp plus reason in diagnostics.
3. Join actual ingress, detector, ladder, pose fusion, mission consumption and command emission in one trace with producer/epoch/frame identity, and test stale/zero/future/reset/drop/reorder cases. Disallow stale generation completion after a model switch or cancellation.
4. Exercise wall-clock steps and simulated-time mode explicitly. The current bounded correction retains the existing 0.5 s skew tolerance and 5 s invalid-clock bound; neither is a mission freshness budget. Existing mission freshness gates must still reject otherwise valid but too-old evidence.
5. Demonstrate hardware exposure/trigger provenance and clock uncertainty separately on Kutum/Srot/cameras. Software-only tests cannot establish simultaneous physical exposure or motor application time.

Link existing work #34, #502 and #522; add the original V4L2 unsupported-clock diagnostic and its fresh rerun from the publication reconciliation. This issue owns the shared evidence contract, with the ladder and both pose-fusion inputs corrected and upstream physical provenance still open.
