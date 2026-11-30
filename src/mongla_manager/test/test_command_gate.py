"""Offline tests of the actual request-owned action admission gate.

These model callback hand-off with threads; they do not spin an rclpy executor.
"""
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from mongla_manager.dispatch_policy import (
    goal_acceptance, _CommandGate, SAFETY_VERBS, COMMAND_GATE_STALE_S)


def request(cmd):
    return SimpleNamespace(cmd=cmd)


def _run_goal(gate, cmd, hand_off_s, tally):
    goal = request(cmd)
    accept, _ = gate.claim(goal, goal_acceptance)
    if not accept:
        return
    time.sleep(hand_off_s)
    token = gate.confirm(goal)
    if token is None:
        return
    with tally['lock']:
        tally['n'] += 1
        tally['max'] = max(tally['max'], tally['n'])
    try:
        time.sleep(0.03)
    finally:
        with tally['lock']:
            tally['n'] -= 1
        gate.release(token)


@pytest.mark.parametrize('hand_off_s', [0.020, 0.005, 0.001])
def test_two_goals_cannot_both_claim(hand_off_s):
    for _ in range(40):
        gate = _CommandGate()
        tally = {'n': 0, 'max': 0, 'lock': threading.Lock()}
        threads = [threading.Thread(target=_run_goal,
                                    args=(gate, cmd, hand_off_s, tally))
                   for cmd in ('move_forward', 'move_left')]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        assert tally['max'] == 1


@pytest.mark.parametrize('verb', sorted(SAFETY_VERBS))
def test_a_safety_verb_still_preempts_a_running_command(verb):
    gate, move, safety = _CommandGate(), request('move_forward'), request(verb)
    assert gate.claim(move, goal_acceptance) == (True, False)
    old = gate.confirm(move)
    signal = Mock()
    assert gate.claim(safety, goal_acceptance, signal) == (True, True)
    signal.assert_called_once_with()
    assert gate.release(old) is False
    assert gate.confirm(safety) is gate._token


def test_an_ordinary_verb_is_still_rejected_while_busy():
    gate, move, other = _CommandGate(), request('move_forward'), request('move_left')
    gate.claim(move, goal_acceptance)
    token = gate.confirm(move)
    assert gate.claim(other, goal_acceptance) == (False, False)
    gate.release(token)
    assert gate.claim(other, goal_acceptance) == (True, False)


@pytest.mark.parametrize('confirmed', [False, True])
def test_cancel_keeps_its_owner_until_execute_finishes(confirmed):
    gate, move = _CommandGate(), request('move_forward')
    gate.claim(move, goal_acceptance)
    token = gate.confirm(move) if confirmed else None
    signal = Mock()
    assert gate.cancel(move, signal)
    signal.assert_called_once_with()
    assert gate.active
    assert gate.claim(request('move_left'), goal_acceptance) == (False, False)
    if not confirmed:
        token = gate.confirm(move)
    assert gate.release(token)
    assert not gate.active


def test_cancel_for_an_old_owner_preserves_pending_disarm():
    gate, move, disarm = _CommandGate(), request('move_forward'), request('disarm')
    gate.claim(move, goal_acceptance)
    old = gate.confirm(move)
    gate.claim(disarm, goal_acceptance)
    signal = Mock()
    assert not gate.cancel(move, signal)
    signal.assert_not_called()
    safety_token = gate.confirm(disarm)
    assert (gate.active and gate._token is safety_token)
    assert not gate.release(old)
    assert gate.active
    assert gate.release(safety_token)


def test_safety_verb_can_preempt_cancelled_owner():
    gate, move = _CommandGate(), request('move_forward')
    gate.claim(move, goal_acceptance)
    gate.confirm(move)
    gate.cancel(move, Mock())
    assert gate.claim(request('disarm'), goal_acceptance) == (True, True)


def test_a_leaked_claim_is_reaped_but_a_long_command_is_not(monkeypatch):
    now = [1.0]
    monkeypatch.setattr('mongla_manager.dispatch_policy.time.monotonic', lambda: now[0])
    gate, move = _CommandGate(stale_s=0.05), request('move_forward')
    gate.claim(move, goal_acceptance)
    assert gate.reap_stale() is None
    now[0] += 0.06
    assert gate.reap_stale() == 'move_forward'
    assert not gate.active
    assert gate.confirm(move) is None
    assert gate.reap_stale() is None

    gate.claim(move, goal_acceptance)
    gate.confirm(move)
    now[0] += 120
    assert gate.reap_stale() is None
    assert gate.active


def test_the_policy_itself_is_untouched():
    assert goal_acceptance('move_forward', False) == (True, False)
    assert goal_acceptance('move_forward', True) == (False, False)
    assert goal_acceptance('disarm', True) == (True, True)
    assert COMMAND_GATE_STALE_S > 0.5


def test_only_latest_same_verb_request_can_confirm():
    gate, first, second = _CommandGate(), request('stop'), request('stop')
    assert first == second and first is not second
    gate.claim(first, goal_acceptance)
    gate.claim(second, goal_acceptance)
    assert gate.confirm(first) is None
    latest = gate.confirm(second)
    assert (gate.active and gate._token is latest)
    assert gate.confirm(second) is None
    assert not gate.release(first)
    assert not gate.release(None)
    assert gate.release(latest)


def test_preemption_stays_revoked_after_safety_finishes_or_request_is_reused():
    gate, old, safety = _CommandGate(), request('arm'), request('disarm')
    gate.claim(old, goal_acceptance)
    token = gate.confirm(old)
    assert (gate.active and gate._token is token)
    assert not gate.revoked(token)
    gate.claim(safety, goal_acceptance)
    assert not (gate.active and gate._token is token)
    assert gate.revoked(token)
    assert gate.release(gate.confirm(safety))
    assert not gate.active and not (gate.active and gate._token is token)
    assert gate.revoked(token)
    # Request identity alone cannot be an immutable admission token.
    gate.claim(old, goal_acceptance)
    later = gate.confirm(old)
    assert (gate.active and gate._token is later) and not (gate.active and gate._token is token)
    assert gate.revoked(token) and not gate.revoked(later)
    assert not gate.release(token)


def test_normal_completion_does_not_cancel_its_admitted_async_payload():
    gate, goal = _CommandGate(), request('vision_align')
    gate.claim(goal, goal_acceptance)
    token = gate.confirm(goal)
    assert gate.release(token)
    assert not (gate.active and gate._token is token)
    assert not gate.revoked(token)
    assert gate.revoked(None)


def test_safety_abort_signal_requires_current_nonrevoked_admission():
    gate, first, second = _CommandGate(), request('disarm'), request('surface')
    gate.claim(first, goal_acceptance)
    old = gate.confirm(first)
    signal = Mock()
    assert gate.signal_if_current(old, signal)
    assert not gate.revoked(old)
    gate.claim(second, goal_acceptance)
    current = gate.confirm(second)
    assert not gate.signal_if_current(old, signal)
    assert gate.signal_if_current(current, signal)
    gate.cancel(second, Mock())
    assert not gate.signal_if_current(current, signal)
    assert signal.call_count == 2


def test_cancel_without_an_owner_leaves_gate_idle():
    gate, signal = _CommandGate(), Mock()
    assert not gate.cancel(request('move_forward'), signal)
    signal.assert_not_called()
    assert not gate.active
    assert gate.claim(request('move_left'), goal_acceptance) == (True, False)
