"""Omitted mission knobs reach the real manager defaults; explicit zero survives."""
from types import SimpleNamespace
from unittest.mock import MagicMock
import pytest

from arati_control.commands import fields_for
from arati_control.motion_vision import ALIGNED, DRIFTED, LOST
from arati_interfaces.action import Move
from arati_manager.vision_tunables import VISION_PARAM_DEFAULTS, runtime_defaults_for_command
from arati_planner.client import AratiClient
from arati_planner.vision_dsl import _VisionDSL


class Future:
    def __init__(self, value): self.value = value
    def done(self): return True
    def result(self): return self.value


def dispatch(monkeypatch, verb, **kwargs):
    from arati_planner import client as module
    monkeypatch.setattr(module.rclpy, 'spin_until_future_complete', lambda *_, **__: None)
    monkeypatch.setattr(module, 'ActionClient', lambda *_, **__: MagicMock())
    goals = []
    response = Move.Result()
    response.success, response.final_value = True, float(ALIGNED)

    def send(goal, **_):
        goals.append(goal)
        return Future(SimpleNamespace(accepted=True,
            goal_id=SimpleNamespace(uuid=[1] * 16),
            get_result_async=lambda: Future(SimpleNamespace(result=response))))

    client = AratiClient(MagicMock())
    client._client.send_goal_async = send
    mission = MagicMock(camera='downward', target='bin')
    mission._send = client.send
    mission.wait_for.return_value = False       # not in the picture yet: the verb itself is sent, and not the board's move
    getattr(_VisionDSL(mission), verb)('bin', **kwargs)
    assert len(goals) == 1
    params = dict(VISION_PARAM_DEFAULTS)
    params['vision.fire_max_tilt_deg'] = 7.0
    goal = goals[0]
    resolved = fields_for(goal.cmd, goal,
        runtime_defaults=runtime_defaults_for_command(goal.cmd, params))
    return goal, resolved


def test_omitted_alignment_knobs_inherit_deck_defaults(monkeypatch):
    goal, values = dispatch(monkeypatch, 'align', lat=0, fwd=0)
    assert values['surge_sign'] == -1.0
    assert values['fire_max_tilt_deg'] == 7.0
    for field in ('surge_sign', 'fire_max_tilt_deg', 'standoff_max_tilt_deg',
                  'gain_lat', 'gain_yaw', 'brake_gain', 'hold_s', 'fire_t', 'fire_gap'):
        assert field not in goal.set_fields


def test_explicit_zero_is_an_override_and_explicit_sign_is_preserved(monkeypatch):
    goal, values = dispatch(monkeypatch, 'align', lat=0, fwd=0,
        fire_max_tilt=0, standoff_max_tilt=0, surge_sign=1, lat_gain=0,
        brake_gain=0, fire_t=0, hold=0, fire_gap=0)
    assert values['fire_max_tilt_deg'] == 0.0
    assert values['standoff_max_tilt_deg'] == 0.0
    assert values['surge_sign'] == 1.0
    for field in ('fire_max_tilt_deg', 'standoff_max_tilt_deg', 'surge_sign',
                  'gain_lat', 'brake_gain', 'fire_t', 'hold_s', 'fire_gap'):
        assert field in goal.set_fields


def test_move_omissions_do_not_claim_explicit_zero(monkeypatch):
    goal, values = dispatch(monkeypatch, 'move', camera='forward')
    assert values['fwd_fill'] == -1.0  # deliberate pass-through sentinel
    assert 'gain_lat' not in goal.set_fields
    assert 'brake_gain' not in goal.set_fields
    assert 'hold_s' not in goal.set_fields


@pytest.mark.parametrize('code', [DRIFTED, LOST])
@pytest.mark.parametrize('outcome', ['FIRED', 'NO_ACK', 'OFF_UNCONFIRMED', 'RAISED'])
def test_potentially_spent_payload_is_never_retried(code, outcome):
    mission = MagicMock(camera='forward', target='hole')
    first = SimpleNamespace(final_value=code, message=f'align fired=ch9:{outcome}')
    second = SimpleNamespace(final_value=ALIGNED, message='unexpected retry')
    mission._send.side_effect = [first, second]
    result = _VisionDSL(mission).align('hole', lat=0, hold=2, fire=9,
                                      fallback=lambda _: None)
    assert not result.ok
    assert mission._send.call_count == 1
