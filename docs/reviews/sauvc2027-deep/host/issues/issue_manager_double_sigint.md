# [P2] Repeated SIGINT can interrupt the manager before disarm confirmation completes

## Reproduced current path

On PR508's candidate tree `ccc6c8af9a584f174fbd1aa177573ca92c417fb2` (published as `e351810fd7a332986f1d11a4d394185a89798591`), two independent real Jazzy multi-process launches reproduced the manager exiting `-2` during `_emergency_stop()`. No physical board, camera or actuation was used: the peer was the repository's explicit loopback MAVLink simulator, and no arm request was sent.

The harness started the ordinary `bringup.launch.py` with `vision:=false`, then sent SIGINT to the process group. This mirrors terminal Ctrl-C delivery. `ros2 launch` subsequently forwards SIGINT to each child. The manager catches the first interrupt around `executor.spin()` and begins its shutdown sequence, but the second lands in `SrotFC._arm_disarm()`'s polling sleep. The resulting `KeyboardInterrupt` escapes `_emergency_stop()` and prevents the remaining orderly teardown and confirmation from completing. Launch reports the child dead and invokes its abnormal-exit restart handler. The launch process itself still exits **0**, so its return code alone is not a successful-child-shutdown check.

Observed log sequence, in both runs:

- Abort signal, brake-running-move and neutral-send steps report OK.
- The stack trace reaches `auv_manager_node.py:383 -> _emergency_stop:291 -> srot_fc.py:395/441 -> time.sleep(_POLL_S)`.
- `KeyboardInterrupt`; child exit code `-2`; restart warning.

This evidence does **not** show that a physical board remained armed: the simulated board was already disarmed, the host had sent neutral, and the log proves an interrupted confirmation/teardown path. Severity P2 is bounded to that demonstrated behavior; a commanded/armed scenario requires its own safe simulation before making stronger claims.

## Source and existing mechanism

- [Manager entry point and shutdown](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_manager/mongla_manager/auv_manager_node.py)
- [Existing `deaf_to_ctrl_c()` helper and rationale](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_runtime/mongla_runtime/spin.py)
- [Confirmed disarm polling](https://github.com/fh1m/mongla_ws/blob/e351810fd7a332986f1d11a4d394185a89798591/src/mongla_control/mongla_control/fc/srot_fc.py)

Other nodes already invoke the helper before cleanup, because terminal group delivery plus launch forwarding can duplicate Ctrl-C. The manager does not. Candidate correction: call the same helper at entry to its `finally` block before emergency stop, preserving the first stop request and the existing forced-shutdown escalation. Review interaction with SIGTERM and parent-death handling rather than replacing those mechanisms.

## Reproduction and retained artifacts

`graph_probe.py --workspace <built candidate> --output <new directory> --duration 5` runs the no-IMU peer; add `--bench-motion` to use the existing peer's synthetic IMU/tremor. Both captured the same shutdown exception. Artifacts: `live_graph/launch.log` and `live_graph_with_simulated_imu/launch.log`. The latter also contains a real manager/localizer graph with 107 state and 17 odometry receipts during a 9.05 s total probe (5 s after readiness); these are synthetic-source software events, not physical motion or timing results.

## Acceptance

1. A real launched manager receives the initial process-group SIGINT and forwarded/additional SIGINT while a deliberately delayed simulated disarm response is outstanding; it sends neutral, observes confirmed disarm or reports its bounded failure, and finishes without an unhandled interruption.
2. A failed/unconfirmed disarm remains visibly failed; repeated signals must not turn it into success.
3. Preserve the ability of launch to terminate a truly hung child under its existing grace/escalation policy; preserve parent-death handling.
4. Check child exit and disarm outcome, not only the top-level launch exit code or endpoint discovery.
5. Keep no-camera/no-Hailo simulation distinct from the eventual Kutum and physical board shutdown test.

## Deduplication

Searched current issue snapshot #425–524 and recovered older #1–427 bodies for SIGINT, Ctrl-C, KeyboardInterrupt and shutdown. #182/#187 cover the related **vision** cleanup fix; #43 covers the earlier **mission client** Ctrl-C exception path. #449 is the standalone vision bench's browser lease. None is the manager entry point's repeated-SIGINT disarm-confirmation path. Link those related precedents, and do not reopen their distinct fixes as if they were this finding.
