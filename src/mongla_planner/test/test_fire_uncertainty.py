"""Real client result handling and DSL keep uncertain activations from being retried."""
from types import SimpleNamespace as N
from unittest.mock import MagicMock

import pytest

from mongla_control.fc.base import FIRE_DENIED, FIRE_FIRED, FIRE_NO_ACK, FIRE_OFF_UNCONFIRMED
from mongla_interfaces.action import Move
from mongla_planner import client as client_module
from mongla_planner.client import MonglaClient, MoveFailed, _failed
from mongla_planner.mongla_dsl import MonglaMission
from mongla_planner.resilience import retry


class Future:
    def __init__(self, value): self.value = value
    def done(self): return True
    def result(self): return self.value


def result(payload_code):
    r = Move.Result()
    r.success = payload_code == FIRE_FIRED
    r.code = Move.Result.SUCCEEDED if r.success else Move.Result.FAILED
    r.final_value = float(payload_code)
    r.message = f'payload outcome {payload_code}'
    return r


def mission(monkeypatch, responses):
    monkeypatch.setattr(client_module, 'ActionClient', lambda *a, **kw: MagicMock())
    monkeypatch.setattr(client_module.rclpy, 'spin_until_future_complete', lambda *a, **kw: None)
    client = MonglaClient(MagicMock())
    goals = []
    replies = iter(responses)

    def send(goal, **kw):
        goals.append(goal)
        reply = next(replies)
        return Future(N(accepted=True, goal_id=N(uuid=[1]*16),
                        get_result_async=lambda: Future(N(result=reply))))
    client._client.send_goal_async = send
    m = object.__new__(MonglaMission)
    m.client, m.log, m._scoreboard = client, MagicMock(), []
    return m, goals


def test_failed_action_retains_its_structured_payload_reply():
    r = result(FIRE_OFF_UNCONFIRMED)
    failure = _failed('fire', r)
    assert isinstance(failure, MoveFailed)
    assert failure.result is r and failure.code == Move.Result.FAILED
    assert failure.result.final_value == FIRE_OFF_UNCONFIRMED


@pytest.mark.parametrize('code', [FIRE_NO_ACK, FIRE_OFF_UNCONFIRMED])
def test_actual_client_to_dsl_unknown_shot_is_false_but_cannot_reenergise(monkeypatch, code):
    m, goals = mission(monkeypatch, [result(code)])
    outcome = m.fire(9)
    assert not outcome and not outcome.fired
    assert outcome.uncertain and outcome.may_have_fired and outcome.no_retry
    assert outcome.off_unconfirmed == (code == FIRE_OFF_UNCONFIRMED)
    assert outcome.code == code
    attempted = retry(lambda: m.fire(9), times=3)
    assert not attempted.ok
    assert len(goals) == 1, 'even a generic retry wrapper cannot re-fire an uncertain channel'


def test_explicit_refusal_does_not_claim_spent_payload_or_block_a_later_attempt(monkeypatch):
    m, goals = mission(monkeypatch, [result(FIRE_DENIED), result(FIRE_FIRED)])
    refused = m.fire(9)
    assert not refused and not refused.uncertain and not refused.may_have_fired
    assert m.fire(9)
    assert len(goals) == 2


def test_uncertainty_is_scoped_to_the_affected_channel(monkeypatch):
    m, goals = mission(monkeypatch, [result(FIRE_NO_ACK), result(FIRE_FIRED)])
    assert m.fire(9).uncertain
    assert m.fire(10)
    assert [g.fire_channel for g in goals] == [9.0, 10.0]
