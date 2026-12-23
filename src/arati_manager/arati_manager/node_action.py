"""The /arati/move action server: which goals run, how they stop, what they report.

`ActionMixin` is the part of `AUVManagerNode` that faces the clients. A goal
is accepted or refused (`goal_callback`, via `dispatch_policy`), runs one verb
on the facade (`execute_callback`), can be cancelled (`cancel_callback`), and
streams feedback while it runs (`FeedbackPump`, and the board's own progress
for board verbs). Only one verb holds the gate at a time; `stop`, `disarm`
and `surface` pre-empt it.
"""

import math
import sys
import threading
import time

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import (MutuallyExclusiveCallbackGroup,
                                   ReentrantCallbackGroup)

from arati_interfaces.action import Move
from arati_control import COMMANDS, fields_for
from arati_control.fc.srot_fc import MOVE_VERBS as _BOARD_VERBS_WITH_PROGRESS

from . import doing as _doing
from .dispatch_policy import SAFETY_VERBS, goal_acceptance, _CommandGate
from .vision_tunables import runtime_defaults_for_command, snapshot_from_node

# Verbs that move the hull over the floor: each result says what the camera measured.
_TRAVELS = frozenset({'move_forward', 'move_back', 'move_left', 'move_right', 'move_arc',
                      'move_distance', 'go_to', 'drive', 'pause', 'vision_align', 'vision_move'})


class FeedbackPump:
    """Stream Move.Feedback at ~2.5 Hz while a goal is executing.

    Used as a context manager so the worker thread is guaranteed to be
    joined no matter how the command exits (success, exception, or a
    cancel mid-loop).

    `yaw_provider` is an optional ``fn(attitude) -> (yaw_deg, label)``
    injected by the node so the feedback line reports the same yaw the
    verbs read. When omitted, the attitude's own yaw.

    `vision_provider` is an optional ``fn() -> (x_px, y_px) | None`` -- the live
    signed target-from-centre px the active vision verb reports. When it returns
    a tuple the feedback carries `err_x_px`/`err_y_px` (else NaN) so an operator
    can watch a vision verb converge in real time via `ros2 topic echo`.
    """

    def __init__(self, fc, goal_handle, yaw_provider=None,
                 vision_provider=None):
        self._fc              = fc
        self._goal_handle     = goal_handle
        self._yaw_provider    = yaw_provider
        self._vision_provider = vision_provider
        self._stop            = threading.Event()
        self._thread          = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._thread.join(timeout=1.0)

    def _run(self):
        """Stream action feedback while a verb runs.

        GUARDED (B44 class). A bare Thread target: an exception here -- most
        plausibly `publish_feedback()` on a goal that has just been cancelled, or
        a vision provider raising mid-verb -- used to kill the pump outright. The
        verb kept running, but the operator's live `err_x_px` convergence view
        went dead with nothing said. Never fatal, so never allowed to be fatal.
        """
        fails = 0
        while not self._stop.is_set():
          try:
            attitude = self._fc.get_attitude()
            if attitude is not None:
                if self._yaw_provider is not None:
                    yaw_deg, _ = self._yaw_provider(attitude)
                else:
                    yaw_deg = attitude['yaw']
                yaw_str = f'{yaw_deg:.1f}' if yaw_deg is not None else 'N/A'
                vis = (self._vision_provider()
                       if self._vision_provider is not None else None)
                feedback              = Move.Feedback()
                feedback.phase        = 'EXECUTING'
                feedback.current_value = float(attitude['depth'])
                feedback.error_value   = 0.0
                feedback.err_x_px      = float(vis[0]) if vis else math.nan
                feedback.err_y_px      = float(vis[1]) if vis else math.nan
                vis_str = f'  VIS:({vis[0]:+.0f},{vis[1]:+.0f})px' if vis else ''
                feedback.status_line   = (
                    f'YAW:{yaw_str}  DEPTH:{attitude["depth"]:+.2f}m{vis_str}')
                self._goal_handle.publish_feedback(feedback)
            fails = 0
          except Exception:                    # noqa: BLE001 -- see the docstring
            fails += 1
            if fails in (1, 25):               # once, then once more if persistent
                import traceback
                print(f'[FBK  ] feedback pump fault #{fails} (verb continues): '
                      f'{traceback.format_exc(limit=1).strip()}', file=sys.stderr)
          self._stop.wait(timeout=0.4)


class ActionMixin:
    """The action server half of the manager node."""

    def _setup_action_server(self) -> None:
        """The callback groups and the /arati/move action server."""
        self.action_group = ReentrantCallbackGroup()
        self.timer_group  = MutuallyExclusiveCallbackGroup()

        # The gate is claimed in goal_callback, not in execute_callback.
        #
        # It used to be a plain bool READ in `goal_callback` (the accept/reject
        # decision) and WRITTEN in `execute_callback` (the start of the motion
        # loop). Those are two different callbacks on a ReentrantCallbackGroup
        # under a MultiThreadedExecutor, and nothing held a lock across the gap --
        # so a second goal arriving in that window saw `command_active` still
        # False and was ACCEPTED. Two motion loops then drove the board at once,
        # sharing one abort flag, and whichever finished first cleared the gate
        # while the other was still commanding thrust.
        #
        # REPRODUCED: 40/40 trials at every hand-off delay from 20 ms down to
        # 1 ms (`test_command_gate.py::test_two_goals_cannot_both_claim`).
        # rclpy only sets the WIDTH of the window, not whether it exists.
        #
        # Claiming at the accept decision makes test-and-set one operation. The
        # cost is that an accepted goal which never reaches execute_callback would
        # leak the claim, so the claim carries a monotonic stamp and
        # `_reap_stale_claim()` clears it from the telemetry timer -- loudly,
        # because a leak means an assumption above is wrong.
        self._gate = _CommandGate()
        self._cancelled_goals = set()
        self._cancel_lock = threading.Lock()
        self.action_server  = ActionServer(
            self, Move, '/arati/move',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.action_group,
        )
        # What the vehicle is doing, for every operator (doing.py). Latched, so
        # a browser that opens later sees the last verb and how it ended.
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self._doing, self._doing_lock = _doing.Doing(), threading.Lock()
        self._doing_msg = String
        self._doing_pub = self.create_publisher(
            String, _doing.TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Idle, said at start: silence would read as no manager at all.
        self._say_doing('text')

    def _say_doing(self, method: str, *args, **kw) -> None:
        """Update and publish the record. Never fatal: it reports, it never steers."""
        try:
            with self._doing_lock:
                text = getattr(self._doing, method)(*args, **kw)
            self._doing_pub.publish(self._doing_msg(data=text))
        except Exception as exc:                # noqa: BLE001 -- see the docstring
            self.get_logger().warn(f'[ACT  ] /arati/doing not published: {exc}')

    # ================================================================== #
    #  MAVLink reader -- only place recv_match() is called                #
    # ================================================================== #

    # ================================================================== #
    #  Action Server callbacks                                            #
    # ================================================================== #

    @property
    def command_active(self) -> bool:
        """Whether a command currently holds the gate.

        Read-only on purpose. Every write used to be a bare assignment from one of
        four places, which is what made the race invisible; the gate object now
        owns the transitions and the only way in is `claim()` / `release()`.
        """
        return self._gate.active

    def goal_callback(self, goal_request):
        # A verb that does not exist is refused here, before it can claim the
        # gate: claimed and then refused in execute_callback, it held the gate
        # for COMMAND_GATE_STALE_S and every real verb in that window bounced.
        if goal_request.cmd not in COMMANDS:
            self.get_logger().warn(f'[ACT  ] Rejected unknown command {goal_request.cmd!r}')
            self._say_doing('refused', goal_request.cmd, goal_request, 'not a verb')
            return GoalResponse.REJECT
        # A latched safety fault refuses everything but the safety verbs, so no
        # ordinary move can overwrite a recovery the board has not confirmed
        # (issues #71, #72). Refused here, before the claim, so it never holds
        # the gate.
        latch = self.safety_latch_reason()
        if latch and goal_request.cmd not in SAFETY_VERBS:
            self.get_logger().error(f'[ACT  ] Rejected {goal_request.cmd} -- {latch}')
            self._say_doing('refused', goal_request.cmd, goal_request, latch)
            return GoalResponse.REJECT
        # ONE atomic operation: decide and claim together. `goal_acceptance` stays
        # the pure policy (and stays unit-testable); the gate applies it under its
        # own lock so no second caller can observe the pre-claim state.
        accept, signal_abort = self._gate.claim(
            goal_request, goal_acceptance, self.arati.request_abort)
        if not accept:
            self.get_logger().warn(
                f'[ACT  ] Rejected {goal_request.cmd} -- command already active')
            self._say_doing('refused', goal_request.cmd, goal_request,
                            'another verb is running')
            return GoalResponse.REJECT
        if signal_abort:
            # Safety command accepted while busy: signal abort so the running
            # loop exits at its next tick, releasing the lock for us.
            self.get_logger().info(
                f'[ACT  ] {goal_request.cmd} (safety) accepted -- signalling abort')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('[ACT  ] Cancel requested for this goal')
        # Remembered HERE, before the abort below: the running verb can exit
        # and reach `execute_callback`'s result before rclpy has moved the goal
        # to CANCELING, so `is_cancel_requested` alone loses the race.
        with self._cancel_lock:
            if not goal_handle.is_active:
                return CancelResponse.REJECT
            self._cancelled_goals.add(bytes(goal_handle.goal_id.uuid))
            # Owner check and cooperative signal are one short operation. A
            # cancel for an older goal cannot disturb a new disarm/surface.
            # The facade owns neutralisation under its command lock.
            self._gate.cancel(goal_handle.request, self.arati.request_abort)
        return CancelResponse.ACCEPT

    def _cancel_requested(self, goal_handle) -> bool:
        """Accepted cancellation remains true through dispatch and cleanup."""
        with self._cancel_lock:
            return (bytes(goal_handle.goal_id.uuid) in self._cancelled_goals
                    or bool(goal_handle.is_cancel_requested))

    def _was_cancelled(self, goal_handle, wait_s: float = 0.5) -> bool:
        """True once the goal is CANCELING; waits briefly for rclpy to get there.

        `canceled()` is only a legal transition from CANCELING. The cancel
        callback has already fired the abort, so the verb may finish first;
        rclpy's own state change follows on another executor thread within
        milliseconds. Not cancelled at all: False at once, no wait.
        """
        if not self._cancel_requested(goal_handle):
            return False
        deadline = time.monotonic() + wait_s
        while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.005)
        return bool(goal_handle.is_cancel_requested)

    def _finish_goal(self, goal_handle, cmd, result):
        """Choose the terminal state atomically against cancellation acceptance."""
        with self._cancel_lock:
            cancelled = (bytes(goal_handle.goal_id.uuid) in self._cancelled_goals
                         or bool(goal_handle.is_cancel_requested))
            if not cancelled:
                if result.success:
                    goal_handle.succeed()
                    self.get_logger().info(f'[ACT  ] {cmd} -> DONE ({result.message})')
                    return _doing.DONE, result.message, result.final_value
                goal_handle.abort()
                self.get_logger().error(f'[ACT  ] {cmd} -> FAILED ({result.message})')
                return _doing.FAILED, result.message, result.final_value

        # A verb may return a successful loop outcome while a cancel is being
        # accepted. That still ends this goal unsuccessfully. Wait outside the
        # cancellation lock for rclpy's CANCELING transition after the callback.
        result.success = False
        result.code = Move.Result.ABORTED
        result.message = f'{cmd}: cancelled ({result.message})'
        if self._was_cancelled(goal_handle):
            goal_handle.canceled()
            self.get_logger().warning(f'[ACT  ] {cmd} -> CANCELED ({result.message})')
            return _doing.CANCELED, result.message, result.final_value
        goal_handle.abort()
        self.get_logger().error(
            f'[ACT  ] {cmd}: cancel accepted but ROS did not enter CANCELING; aborted')
        return _doing.FAILED, result.message, result.final_value

    def execute_callback(self, goal_handle):
        request = goal_handle.request
        cmd     = request.cmd

        # Already claimed in goal_callback. Confirm the hand-off arrived, and take
        # the claim's token: only that token can release the gate, so a loop a
        # safety verb pre-empted cannot free the gate while the safety verb runs.
        token = self._gate.confirm(request)
        try:
            gid = bytes(bytearray(goal_handle.goal_id.uuid)).hex()[:8]
        except Exception:                   # noqa: BLE001 -- a log field only
            gid = '?'
        ended = (_doing.FAILED, 'ended without a result', None)

        try:
            try:
                if cmd not in COMMANDS or token is None:
                    result = Move.Result()
                    result.success = False
                    result.code = (Move.Result.DENIED if cmd not in COMMANDS
                                   else Move.Result.PREEMPTED)
                    result.message = f'{cmd}: not admitted or superseded before dispatch'
                elif self._cancel_requested(goal_handle):
                    result = Move.Result()
                    result.success = False
                    result.code = Move.Result.ABORTED
                    result.message = f'{cmd}: cancelled before dispatch'
                else:
                    self.get_logger().info(f'[ACT  ] {cmd} -> EXECUTING (goal {gid})')
                    self._say_doing('start', cmd, request, gid)
                    with self.arati.command_context(
                            cancelled=lambda: (self._cancel_requested(goal_handle)
                                               or self._gate.revoked(token)),
                            abort_current=lambda: self._gate.signal_if_current(
                                token, self.arati.request_abort)):
                        with FeedbackPump(self.fc, goal_handle,
                                          yaw_provider=self._effective_yaw_deg,
                                          vision_provider=self.arati.vision_telemetry):
                            snap = snapshot_from_node(self)
                            runtime = runtime_defaults_for_command(cmd, snap)
                            self.arati.vision_mixer_aware = bool(
                                snap.get('vision.mixer_aware', True))
                            kwargs = fields_for(cmd, request, runtime_defaults=runtime)
                            method = getattr(self.arati, cmd)
                            if cmd in _BOARD_VERBS_WITH_PROGRESS:
                                kwargs['on_progress'] = self._progress_relay(cmd, goal_handle)
                            # Safety verbs may bypass the facade's long-running
                            # command scope. They still need an admission check
                            # here; the facade/FC also checks at the TX boundary
                            # to close a pre-emption between this check and send.
                            if (self._cancel_requested(goal_handle)
                                    or self._gate.revoked(token)):
                                result = Move.Result()
                                result.success = False
                                result.code = Move.Result.PREEMPTED
                                result.message = f'{cmd}: admission revoked before dispatch'
                            else:
                                mark = self._travel_mark(cmd)
                                began = self._offset_begin(cmd)
                                try:
                                    result = method(**kwargs)
                                finally:
                                    offset = self._offset_from_turn(began)
                                self._add_travel(mark, result)
                                if offset:
                                    result.message += f' | {offset}'
            except Exception as exc:
                result = Move.Result()
                result.success = False
                result.code = Move.Result.FAILED
                result.message = f'{cmd}: exception -- {exc}'
                result.final_value = math.nan
                try:
                    attitude = self.fc.get_attitude()
                    if attitude is not None:
                        result.final_value = float(attitude['depth'])
                except Exception:
                    pass                       # reporting must not mask the failure
                self.get_logger().error(f'[ACT  ] {cmd} FAILED: {exc}')
            ended = self._finish_goal(goal_handle, cmd, result)
            return result
        finally:
            self._gate.release(token)
            with self._cancel_lock:
                self._cancelled_goals.discard(bytes(goal_handle.goal_id.uuid))
            self._say_doing('end', gid, *ended)

    def _travel_mark(self, cmd):
        """Where a move starts, by the camera's path; None for any other verb."""
        try:
            return self._travel_now() if cmd in _TRAVELS else None
        except Exception as exc:                # noqa: BLE001 -- a report must not stop a move
            self.get_logger().warning(f'[DIST ] no start reading for {cmd}: {exc!r}')
            return None

    def _offset_begin(self, cmd):
        """Keep the camera's speeds if this is a turn; never stops the turn."""
        try:
            return self._turn_begin(cmd)
        except Exception as exc:                # noqa: BLE001 -- a report must not stop a turn
            self.get_logger().warning(f'[DIST ] no camera offset from this turn: {exc!r}')
            return None

    def _offset_from_turn(self, began) -> str:
        """The lens's place as the turns so far measure it; never fails the turn."""
        try:
            return self._turn_end(began)
        except Exception as exc:                # noqa: BLE001 -- a report must not fail a done turn
            self.get_logger().warning(f'[DIST ] no camera offset from this turn: {exc!r}')
            return ''

    def _add_travel(self, mark, result) -> None:
        """What the camera saw the move drive, added to its message. Said only
        when it saw something: it never changes the verdict or the numbers."""
        try:
            now = self._travel_now() if mark is not None and mark.samples else None
            leg = now.since(mark) if now is not None else None
        except Exception as exc:                # noqa: BLE001 -- nor turn a done move into a failed one
            self.get_logger().warning(f'[DIST ] no reading after the move: {exc!r}')
            return
        if leg is not None:
            result.message += f' | camera: {leg}'

    @staticmethod
    def _progress_relay(cmd, goal_handle):
        """The board's progress fraction, relayed as action feedback."""
        def relay(frac):
            fb = Move.Feedback()
            fb.phase         = cmd
            fb.current_value = float(frac)
            fb.status_line   = f'{cmd} {frac * 100:.0f}%'
            goal_handle.publish_feedback(fb)
        return relay
