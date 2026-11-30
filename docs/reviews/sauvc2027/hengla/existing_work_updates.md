# Existing board issue and PR updates for the final Mongla build

These seven updates preserve the drafted evidence for existing canonical work. They are not seven new implementation issues. Canonical comment publication may be blocked by the integration; this document preserves each complete update regardless of remote comment status. Root records successful publications separately.

New related Mongla issues: [RPM direction provenance #509](https://github.com/fh1m/mongla_ws/issues/509), [ESC qualification #510](https://github.com/fh1m/mongla_ws/issues/510), and [commissioning manifest #511](https://github.com/fh1m/mongla_ws/issues/511).

## [Compasless/srot-control-board issue #62](https://github.com/Compasless/srot-control-board/issues/62)

Additional exact-source reproducer for `db3004740a2a509f9cf39f7a74219f4a6fff8eae`: this stale-RPM condition can persist indefinitely with EDT-only traffic, not just for the 500 ms presence window.

[`src/pico/main.cpp:241–250`](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/pico/main.cpp#L241) gates integral updates on `s_last_tlm_ms`. The ERPM case updates it, but so do TEMPERATURE/VOLTAGE/CURRENT/STATUS/STRESS/debug cases at [lines 309–318](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/pico/main.cpp#L309), without updating `s_filt_rpm`. A compiled extraction of these exact code fragments receives one RPM sample followed by 100 temperature-only packets over ten seconds: the held RPM is unchanged and `has_tlm` remains true.

The Hengla handoff contains `reproduce_rpm_evidence.py` and `rpm_evidence.json`. No serial hardware or physical direction measurement was used. Split last-any-ESC-packet from last-valid-ERPM time/sequence. Integrate at a documented measurement cadence with dt, gate all feedback that requires fresh speed, and define stale-data behavior. Merely refreshing the presence bit or reducing its timeout does not solve EDT-only freshness. Coordinate with PR #4 and Mongla #502. The recovered board patch leaves Pico main unchanged.

## [Compasless/srot-control-board issue #82](https://github.com/Compasless/srot-control-board/issues/82)

Final CAD update for SAUVC 2027: there are seven motor instances total, including the two new side roll thrusters. The prior five-DOF geometry premise is superseded. The CAD analysis yields ideal allocation rank six; removing the sole longitudinal-axis motor or either of the two lateral-axis motors reduces rank to five. Removing one of the other four retains algebraic rank six, but bounded force authority is unverified.

Current main `db3004740a2a509f9cf39f7a74219f4a6fff8eae` still uses the fixed eight-thruster matrix in `src/control/mixer.cpp:23–37`. The 64-file recovered patch does not change it. Coordinate the existing geometry allocator PR #39 and redundancy PR #84 with the final machine-readable geometry and Mongla #495.

Keep eight transport slots with an explicit seven-unit enabled profile and one disabled slot if preserving the wire contract. Require physical label/CAD occurrence→controller slot→Pico pin→positive-force verification, actual motor pole pairs, center-of-mass origin, force bounds and slew/reversal limits. CAD construction-axis signs and occurrence order do not identify the real wiring or vehicle forward/down axes. Disable the unused slot consistently in arming/detection/tuning/motor-test/health expectations and allocation.

## [Compasless/srot-control-board issue #46](https://github.com/Compasless/srot-control-board/issues/46)

The user's final CAD supersedes this issue's older five-DOF premise: seven motors total, including both new roll thrusters, yield an ideal rank-six allocation. Implementation remains unresolved because main still contains the old fixed eight-motor matrix and no verified physical mapping. Please consolidate final-build implementation under #82 and existing PRs #39/#84 rather than closing geometry as solved solely from matrix rank. The new CAD artifact must be mapped to body frame/center of mass, motor polarity and measured force limits; some single-motor failures reduce rank to five.

## [Compasless/srot-control-board issue #44](https://github.com/Compasless/srot-control-board/issues/44)

Final hardware/contract update: use two purchased DECXIN AR0234 USB global-shutter front cameras, triggered together from SROT, plus an untriggered GXVISION S1MO3 monochrome downward USB camera on Kutum. Do not transfer electrical values or frame-rate guarantees from a different AR0234 module or the old OV9281 stereo proposal.

The new Hengla handoff includes a complete `SAUVC_2027_FIRMWARE_CONTRACT.md`: deterministic timer/PIO trigger; common fanout with exact module electrical validation; hardware edge/exposure timestamps; boot/session + configuration generation + sequence; dropped-frame-safe association; clock offset/drift/uncertainty including a separate Pico clock if used; capabilities and queryable configuration/start/stop/status operations.

Current main has no trigger scheduler, TIMESYNC handler or production vision consumer. The stored `SROT_SERVO_FUNC_CAMERA=5` is metadata only. PCA9685 is configured at 50 Hz and is not the precision stereo source. Current UART0 is 115200: unsigned MAVLink2 CAMERA_TRIGGER at 120 Hz is 2,880 B/s; signing would make that example 4,440 B/s, before inertial, health, parameter and ACK traffic. Budget the aggregate and preserve command capacity.

No new command ID is assigned by this proposal; retain existing 31000/types and resolve the 31001 collision already raised in PR #2 before allocating a versioned dialect. Coordinate #76/#80, PRs #5/#11/#17/#18 and Mongla #501–504. Begin with record-only observations; enable actuation only after timestamps, frames and failure behavior are demonstrated end-to-end.

## [Compasless/srot-control-board issue #80](https://github.com/Compasless/srot-control-board/issues/80)

The final purchased front pair is DECXIN AR0234 USB global-shutter (advertised 120 fps), not the OV9281 pair described earlier. The GXVISION S1MO3 mono down camera is free-running and has no trigger. Please reconcile this issue with #44 and the new final-build firmware contract rather than treating the advertised sensor rate as proven externally triggered module throughput.

Exact vendor/module trigger input voltage, pinout, pulse width, polarity, trigger-while-busy semantics, exposure/readout timing and exposure-feedback availability remain unverified. Scope at the camera connector/exposure output under load. Shared electrical edges do not synchronize USB timestamps, prevent dropped frames or identify image/trigger pairs. Use boot-scoped sequences/configuration generations, measured clock uncertainty, explicit camera association and reset/drop handling. Keep downward-camera acquisition timing separate and propagate its uncertainty into flow/inertial fusion.

## [Compasless/srot-control-board PR #4](https://github.com/Compasless/srot-control-board/pull/4)

Additional integration requirements from current-source audit, for this existing EDT PR:

- Pico main `db3004740a2a509f9cf39f7a74219f4a6fff8eae` only calls `sendRaw11Bit` for beacon command 2. There is no command-13 EDT enable/ack/recovery lifecycle.
- Custom ESC `35ba14dc82552187a7e480828ea9adf29e3837b0` requires six repeats for EDT commands (`src/protocol/dshot.asm:84–109`) and clears EDT after normal stop and repeated-stall return (`src/control/stop.asm:72–87`). Define enable, acknowledgement, timeout and re-enable in a controlled stopped/disarmed state; qualify behavior with optional EDT safety arm enabled.
- The decoder recognizing voltage/current types does not establish an actual voltage/current producer in this ESC target. Export only supported, scaled observations; unavailable is not zero.
- Preserve per-family acquisition times/validity. EDT traffic currently refreshes the timestamp used to approve old RPM feedback; the exact-source reproducer extends #62 with a ten-second EDT-only case.
- Keep raw eRPM magnitude and inferred sign provenance distinct; controller commutation direction is useful status but not independent measured physical rotor direction.

Coordinate the TL schema with Hengla, Mongla and Bondor and keep old decoders from silently interpreting the new layout.

## [Compasless/srot-control-board issue #6](https://github.com/Compasless/srot-control-board/issues/6)

Rechecked on current main `db3004740a2a509f9cf39f7a74219f4a6fff8eae` and the complete recovered 64-file board patch: the joystick bypass still exists. Baseline [`mav_commands.cpp:238–243`](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/comms/mav_commands.cpp#L238) directly calls `setArmed(true)` and `setArmed(!armed)`; recovered code retains the same behavior at lines 246–251, while command ARM separately checks `arming::canArm`.

The recovered patch submission must not be described as fixing this issue. Before water testing, use one admission function for command ARM, joystick ARM/toggle, motor-test/detect/tune entry and every other thrust-authorizing path. Rejected requests must leave the previous safe state and return/display a reason. Exercise stale/absent sensors, kill/link/companion states, the disabled eighth output of the seven-motor build, and pending calibration conflicts without energizing motors in host tests.
