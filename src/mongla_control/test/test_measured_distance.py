from types import SimpleNamespace

import pytest

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import DENIED
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc.srot_moves import _build_params


def test_distance_maps_signed_sway_metres_and_physical_speed():
    assert _build_params('move_distance', dict(
        target=-0.3, target_name='sway', speed_mps=0.2, timeout=10,
    )) == (10, -0.3, 0.2, 1.0, 10)


@pytest.mark.parametrize(('field', 'value'), [
    ('target', 0), ('target', float('nan')), ('target', 20.1),
    ('speed_mps', float('inf')), ('speed_mps', 0), ('timeout', 0),
    ('target_name', 'world'),
])
def test_distance_refuses_bad_fields(field, value):
    args = dict(target=-0.3, target_name='sway', speed_mps=0.2, timeout=10)
    args[field] = value
    with pytest.raises(ValueError):
        _build_params('move_distance', args)


def test_distance_requires_fresh_board_capability_and_depth_hold():
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    args = dict(target=0.3, target_name='surge', speed_mps=0.2, timeout=10)
    fc.get_mode = lambda: 'DEPTH_HOLD'
    result = fc.move('move_distance', **args)
    assert result.code == DENIED and 'capability' in result.reason
    fc.note_velocity_ingest()
    fc.get_mode = lambda: 'STABILIZE'
    result = fc.move('move_distance', **args)
    assert result.code == DENIED and 'DEPTH_HOLD' in result.reason
    ack = SimpleNamespace(result=sp.ACK_FAILED, command=sp.CMD_SROT_MOVE,
                          result_param2=sp.MOVE_DETAIL_VELOCITY_LOST)
    fc.master.messages['COMMAND_ACK'] = ack
    result = fc._relay_move_ack('move_distance', None, None, 0.1)
    assert 'fresh velocity' in result.reason


@pytest.mark.parametrize('verb, loses_depth', [
    ('move_distance', True), ('set_depth', True), ('move_forward', False)])
def test_a_leg_that_reached_and_then_lost_depth_control_is_not_a_success(verb, loses_depth):
    """The board hands a finished move to STABILIZE only when depth is unhealthy.
    For a verb that holds depth that is a failure even though the ACK says REACHED."""
    import time
    from mongla_control.fc.base import FAILED, SUCCEEDED
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    now = time.monotonic()
    fc.master.messages['COMMAND_ACK'] = SimpleNamespace(
        result=sp.ACK_ACCEPTED, command=sp.CMD_SROT_MOVE, progress=100,
        result_param2=sp.MOVE_DETAIL_REACHED, _mono=now)
    fc.master.messages['HEARTBEAT'] = SimpleNamespace(
        base_mode=128, custom_mode=sp.MODE_STABILIZE, _timestamp=time.time(),
        _mono=now + 0.01)
    result = fc._relay_move_ack(verb, None, None, 0.5)
    if loses_depth:
        assert result.code == FAILED and 'lost depth control' in result.reason
    else:
        assert result.code == SUCCEEDED


def test_a_failed_distance_move_says_what_the_flow_receiver_saw():
    """A leg closes on the board's flow; when it fails, the result names the
    receiver's verdict and the last sample's age (srot #230, #234)."""
    from types import SimpleNamespace as NS
    from mongla_control.mongla import Mongla
    m = object.__new__(Mongla)
    m._board = lambda verb, prog, **kw: NS(success=False, message='board refused: no fresh flow')
    m.fc = NS(board_velocity_verdict=lambda: 'REJECTING (40 rejected since boot: expired 40)',
              board_velocity_record=lambda: {'receive_age_ms': 412.0})
    res = m.move_distance(1.0)
    assert res.message.startswith('board refused: no fresh flow; flow at the board: REJECTING')
    assert 'expired 40' in res.message and '412 ms old' in res.message
    m.fc = NS()                                         # a link that counts nothing
    assert 'says nothing about camera flow' in m.move_distance(1.0).message
    m._board = lambda verb, prog, **kw: NS(success=True, message='reached')
    assert m.move_distance(1.0).message == 'reached'    # success is left alone
