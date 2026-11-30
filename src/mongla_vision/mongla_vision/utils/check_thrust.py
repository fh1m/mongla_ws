#!/usr/bin/env python3
"""vision_thrust_check -- end-to-end smoke test: detection -> a thrust command.

Sends a short `vision_align` (yaw axis) goal via /mongla/move and reports
what came back. Use BEFORE pool tests so a wiring mistake doesn't waste
pool time.

What it proves, and what it cannot. The result says whether the loop ran,
saw the target and closed the pixel error -- that is the detection -> command
half. The manager requires an armed vehicle even with gain zero; a disarmed
refusal is a failed check, not a perception result. This tool never arms.
`ros2 topic echo /mongla/esc_rpm` can corroborate thruster motion, but a
successful action alone does not establish thrust in water.

Examples
--------
ros2 run mongla_vision vision_thrust_check
ros2 run mongla_vision vision_thrust_check --camera laptop --duration 5

Requires both `mongla_manager` (action server) AND a vision pipeline
(camera_node + detector_node) to already be running. It does NOT arm
the vehicle; an operator must establish the controlled test conditions and
arm separately before a motion goal can run.

We deliberately use rclpy.ActionClient directly here (no MonglaClient
import) so mongla_vision stays free of a mongla_planner dependency
and the build order remains lean.
"""

from __future__ import annotations

import argparse
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node   import Node

from action_msgs.msg import GoalStatus
from mongla_interfaces.action import Move

# The verb's result codes. mongla_control's motion_vision/control.py owns them;
# this package does not depend on it, so a test keeps the copy equal.
OUTCOME = {0: 'ALIGNED', 1: 'LOST', 2: 'TIMEOUT', 3: 'NO_CAMERA', 4: 'ABORTED',
           5: 'DRIFTED', 6: 'ESTIMATED_CROSSING', 7: 'COMMIT_UNVERIFIED'}


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Vision -> thrust smoke test (sends one vision_align yaw goal).')
    parser.add_argument('--camera',          default='laptop')
    parser.add_argument('--target-class',    default='person')
    parser.add_argument('--duration',        type=float, default=5.0,
                        help='vision_align duration seconds (default: 5)')
    parser.add_argument('--err-px',          type=float, default=40.0,
                        help='pixel tolerance for "aligned" (default: 40)')
    parser.add_argument('--gain',            type=float, default=30.0,
                        help='hard max-speed cap %% (default: 30)')
    parser.add_argument('--kp-yaw',          type=float, default=0.0,
                        help='override yaw P gain (0 = use vision.kp_yaw param)')
    parser.add_argument('--connect-timeout', type=float, default=15.0)
    args = parser.parse_args(argv)

    rclpy.init()
    node = None
    client = None
    try:
        node = Node('vision_thrust_check')
        client = ActionClient(node, Move, '/mongla/move')

        print(f'[VTHR ] connecting to /mongla/move (timeout {args.connect_timeout:.0f}s)...')
        if not client.wait_for_server(timeout_sec=args.connect_timeout):
            print('[VTHR ] FAIL: action server /mongla/move not available')
            sys.exit(1)

        goal = Move.Goal()
        goal.cmd          = 'vision_align'
        goal.camera       = args.camera
        goal.target_class = args.target_class
        goal.axes         = 'yaw'
        goal.offset_yaw   = 0.0
        goal.err_px       = float(args.err_px)
        goal.duration     = float(args.duration)
        goal.gain         = float(args.gain)
        goal.kp_yaw       = float(args.kp_yaw)
        # No fallback from a raw goal -> hold through brief losses for the run.
        goal.hold_through_loss = True
        # Named, so a 0 the operator typed (gain 0: a no-thrust smoke test) runs
        # as 0 and not as the verb's default (Move.action `set_fields`).
        goal.set_fields = ['camera', 'target_class', 'axes', 'offset_yaw', 'err_px',
                           'duration', 'gain', 'hold_through_loss'] + (
                              ['kp_yaw'] if args.kp_yaw else [])

        print(f'[VTHR ] sending vision_align (yaw)  camera={args.camera}  '
              f'class={args.target_class}  duration={args.duration:.1f}s  '
              f'err={args.err_px:.0f}px gain={args.gain:.0f}%')
        print('[VTHR ] armed? `ros2 topic echo /mongla/esc_rpm` shows the thrusters respond')

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=args.connect_timeout)
        handle = send_future.result()
        if handle is None:
            print('[VTHR ] FAIL: no answer to the goal within '
                  f'{args.connect_timeout:.0f}s')
            sys.exit(1)
        if not handle.accepted:
            print('[VTHR ] FAIL: action server REJECTED the goal '
                  '(another command running?)')
            sys.exit(1)

        result_future = handle.get_result_async()
        # The verb ends itself at `duration`; past that plus a margin the server
        # has stalled, and a check that never returns says nothing.
        rclpy.spin_until_future_complete(node, result_future,
                                         timeout_sec=args.duration + args.connect_timeout)
        if result_future.result() is None:
            print(f'[VTHR ] FAIL: no result {args.duration + args.connect_timeout:.0f}s '
                  'after sending; cancelling the goal')
            handle.cancel_goal_async()
            sys.exit(1)
        response = result_future.result()
        result = response.result
        if (response.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                or result.code != Move.Result.SUCCEEDED):
            print(f'[VTHR ] FAIL: {result.message} '
                  f'(action status {response.status}, result code {result.code})')
            sys.exit(1)
        value = float(result.final_value)
        if not math.isfinite(value) or value not in OUTCOME:
            print(f'[VTHR ] FAIL: invalid vision outcome {value!r}: {result.message}')
            sys.exit(1)
        code = int(value)
        aligned = code == 0
        print()
        print(f'[VTHR ] {"PASS (aligned)" if aligned else "ran (not aligned)"}')
        print(f'  message            : {result.message}')
        print(f'  outcome            : {OUTCOME.get(code, code)}')
        print(f'  last pixel error   : {result.error_value:.1f}px')
        print()
        print('[VTHR ] An outcome of LOST or NO_CAMERA means the detector is not '
              'publishing this class: run `vision_check` first. Thrust itself is '
              'visible only armed, on /mongla/esc_rpm.')

        sys.exit(0 if aligned else 1)
    finally:
        if client is not None:
            client.destroy()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
