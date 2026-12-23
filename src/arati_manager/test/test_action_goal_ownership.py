"""Goal cancellation owns one request, including the accepted/executing gap."""
from contextlib import nullcontext
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from arati_interfaces.action import Move
from arati_manager import node_action
from arati_manager.dispatch_policy import _CommandGate


class Goal:
    def __init__(self, cmd, number):
        self.request = SimpleNamespace(cmd=cmd)
        self.goal_id = SimpleNamespace(uuid=[number] * 16)
        self.is_cancel_requested = False
        self.terminal = None

    @property
    def is_active(self):
        return self.terminal is None

    def succeed(self):
        self.terminal = 'succeeded'

    def abort(self):
        self.terminal = 'aborted'

    def canceled(self):
        self.terminal = 'canceled'


def result(success=True):
    r = Move.Result()
    r.success, r.message = success, 'fixture result'
    r.code = Move.Result.SUCCEEDED if success else Move.Result.ABORTED
    return r


@pytest.fixture
def manager(monkeypatch):
    node = node_action.ActionMixin()
    node._gate = _CommandGate()
    node._cancelled_goals = set()
    node._cancel_lock = threading.Lock()
    node.get_logger = lambda: MagicMock()
    node._say_doing = lambda *_, **__: None
    node.safety_latch_reason = lambda: ''
    node._effective_yaw_deg = lambda *_: (0., 'fixture')
    node.fc = MagicMock()
    node.arati = MagicMock()
    for verb in ('stop', 'disarm', 'move_forward', 'move_left'):
        getattr(node.arati, verb).side_effect = lambda **_: result()
    monkeypatch.setattr(node_action, 'FeedbackPump', lambda *_, **__: nullcontext())
    monkeypatch.setattr(node_action, 'snapshot_from_node', lambda _: {})
    monkeypatch.setattr(node_action, 'runtime_defaults_for_command', lambda *_: {})
    monkeypatch.setattr(node_action, 'fields_for', lambda *_, **__: {})
    return node


def accept(node, goal):
    assert node.goal_callback(goal.request) == node_action.GoalResponse.ACCEPT


def cancel(node, goal):
    assert node.cancel_callback(goal) == node_action.CancelResponse.ACCEPT
    goal.is_cancel_requested = True       # rclpy's transition after the callback


def test_cancel_of_old_goal_preserves_a_newly_accepted_disarm(manager):
    old, new = Goal('move_forward', 1), Goal('disarm', 2)
    entered, finish = threading.Event(), threading.Event()

    def moving(**_):
        entered.set()
        assert finish.wait(2), 'test did not release the old verb'
        return result(False)

    manager.arati.move_forward.side_effect = moving
    accept(manager, old)
    thread = threading.Thread(target=manager.execute_callback, args=(old,))
    thread.start()
    try:
        assert entered.wait(2)
        accept(manager, new)
        abort_count = manager.arati.request_abort.call_count
        cancel(manager, old)
        assert manager.arati.request_abort.call_count == abort_count
        manager.fc.send_neutral.assert_not_called()
    finally:
        finish.set()
        thread.join(2)
    assert not thread.is_alive()
    assert manager.execute_callback(new).success
    assert new.terminal == 'succeeded'
    manager.arati.disarm.assert_called_once()
    assert not manager.command_active


def test_cancel_before_execution_runs_no_verb_and_releases_its_claim(manager):
    goal = Goal('move_forward', 1)
    accept(manager, goal)
    cancel(manager, goal)
    response = manager.execute_callback(goal)
    assert not response.success and response.code == Move.Result.ABORTED
    assert goal.terminal == 'canceled'
    manager.arati.move_forward.assert_not_called()
    assert not manager.command_active
    accept(manager, Goal('move_left', 2))


def test_two_same_verb_requests_do_not_exchange_ownership(manager):
    first, second = Goal('stop', 1), Goal('stop', 2)
    accept(manager, first)
    accept(manager, second)
    response = manager.execute_callback(first)
    assert not response.success and response.code == Move.Result.PREEMPTED
    manager.arati.stop.assert_not_called()
    assert manager.execute_callback(second).success
    manager.arati.stop.assert_called_once()
    assert not manager.command_active


def test_accepted_cancel_wins_over_a_verb_success_result(manager):
    goal = Goal('move_forward', 1)

    def completes_while_cancel_is_accepted(**_):
        cancel(manager, goal)
        return result(True)

    manager.arati.move_forward.side_effect = completes_while_cancel_is_accepted
    accept(manager, goal)
    response = manager.execute_callback(goal)
    assert goal.terminal == 'canceled'
    assert not response.success and response.code == Move.Result.ABORTED
    assert not manager.command_active


def test_cancelled_exception_reports_canceled_without_unowned_neutral(manager):
    goal = Goal('move_forward', 1)

    def interrupted(**_):
        cancel(manager, goal)
        raise RuntimeError('fixture cancellation in command context')

    manager.arati.move_forward.side_effect = interrupted
    accept(manager, goal)
    response = manager.execute_callback(goal)
    assert goal.terminal == 'canceled'
    assert not response.success and response.code == Move.Result.ABORTED
    manager.fc.send_neutral.assert_not_called()
    assert not manager._cancelled_goals


def test_cancel_predicate_lives_until_command_context_exits(manager):
    goal = Goal('move_forward', 1)
    predicates = []

    class Context:
        def __enter__(self):
            cancel(manager, goal)

        def __exit__(self, *_):
            assert predicates[0]() is True
            assert bytes(goal.goal_id.uuid) in manager._cancelled_goals

    def context(*, cancelled, abort_current):
        predicates.append(cancelled)
        return Context()

    manager.arati.command_context.side_effect = context
    accept(manager, goal)
    response = manager.execute_callback(goal)
    assert not response.success and goal.terminal == 'canceled'
    assert not manager._cancelled_goals


def test_cancel_after_terminal_state_is_rejected(manager):
    goal = Goal('move_forward', 1)
    accept(manager, goal)
    assert manager.execute_callback(goal).success
    assert manager.cancel_callback(goal) == node_action.CancelResponse.REJECT
    assert not manager._cancelled_goals


def test_confirmed_arm_cannot_resume_after_a_newer_disarm_has_finished(manager):
    from arati_control.arati import Arati

    class FC:
        armed = False

        def __init__(self):
            self.calls = []

        def arm(self, timeout, abort=None):
            if abort is not None and abort():
                return False, 'ABORTED_BEFORE_SEND'
            self.calls.append('ARM')
            self.armed = True
            return True, 'ARMED'

        def disarm(self, timeout, abort_fn=None):
            if abort_fn is not None and abort_fn():
                return False, 'SUPERSEDED_BEFORE_SEND'
            self.calls.append('DISARM')
            self.armed = False
            return True, 'DISARMED'

        def is_armed(self):
            return self.armed

        def get_attitude(self):
            return None

    manager.fc = FC()
    manager.arati = Arati(manager.fc, manager.get_logger())
    paused, resume = threading.Event(), threading.Event()

    def doing(*args, **_):
        if args[:2] == ('start', 'arm'):
            paused.set()
            assert resume.wait(3)

    manager._say_doing = doing
    old, safety = Goal('arm', 1), Goal('disarm', 2)
    responses = []
    accept(manager, old)
    worker = threading.Thread(target=lambda: responses.append(manager.execute_callback(old)))
    worker.start()
    try:
        assert paused.wait(3)
        accept(manager, safety)
        assert manager.execute_callback(safety).success
        assert not manager.command_active
    finally:
        resume.set()
        worker.join(3)
    assert not worker.is_alive()
    assert manager.fc.calls == ['DISARM']
    assert not manager.fc.armed
    assert responses and not responses[0].success
    assert old.terminal == 'aborted'


def test_a_moves_result_says_what_the_camera_measured_while_it_ran(manager):
    from arati_control.flow_path import Travel
    path = {'x_m': 0.0, 'y_m': 0.0, 'length_m': 0.0, 'blind_s': 0.0, 'samples': 5, 'run': 1,
            'heading_deg': 0.0, 'age_s': 0.0}
    manager._travel_now = lambda: Travel.of(path)

    def moving(**_):
        path.update(x_m=1.0, length_m=1.0)
        return result()

    manager.arati.move_forward.side_effect = moving
    goal = Goal('move_forward', 1)
    accept(manager, goal)
    r = manager.execute_callback(goal)
    assert r.success and goal.terminal == 'succeeded'
    assert r.message == ('fixture result | camera: +1.00 m forward, +0.00 m right '
                         '(1.00 m straight, 1.00 m driven, seen throughout)')
