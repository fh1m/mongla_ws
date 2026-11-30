## Follow-up: explicit three-role capture and driver provenance are prepared

Two additive changes reduce the capture admission gap while retaining this issue open:

- `FrameMeta` now carries driver sequence, a per-open epoch, original DQBUF flags, timestamp clock and event. The watched-only `/mongla/vision/<role>/capture_metadata` JSON diagnostic uses the same integer ROS header stamp and frame ID as the image. It includes directly consumed frames between image publish slots. Driver sequences are local to one stream; `trigger_sequence` stays null and `physical_exposure_verified` stays false.
- `capture_three.launch.py` requires three explicit device paths and explicit requested modes. It preserves semantic `forward` for the left camera, adds `forward_right`, and retains `downward`. It refuses path aliases and shared physical USB parents when sysfs can identify them. Calibration resolution is independent per role; no old Pi/Fantech profile is silently reused. Named missing, wrong-role or wet files are refused; absent calibration is reported as size-only CameraInfo.

Prepared commits: `af43cbe91779ff132e92d8fe8cbbfe9c82681d4c` and `d4da860efa1b0eb4673fb79c2da12deacdc55054`.

This is a **capture-only bench launch**, not the final mission graph. It starts no trigger, stereo depth, detector, Hailo worker, optical-flow estimator, manager or control output. It does not prove three installed identities, trigger/exposure alignment, correct wet geometry or sustained achieved rates. The best-effort diagnostic can lose records and covers consumed frames, not every exposure. Camera reopen creates a new epoch; missing sequence numbers must not be treated as common trigger IDs.

Local evidence: 54 focused source tests passed at the launch commit, and 56 after the separate corrupt-buffer follow-up. Camera-node methods were exercised with import/message stubs; actual launch rendering and ROS integration still require the integration branch's real ROS CI. Hardware admission remains pending.

Keep #515 open for a pairer that consumes explicit per-camera epochs and common trigger/exposure evidence, rejects unmatched/late/restarted frames, and passes fault-injected replay plus actual synchronized capture. Keep #516/#519/#522 open for wet metric geometry, calibrated downward flow and the measured full-load mission graph.
