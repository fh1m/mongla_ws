"""Decode the board's terminal move reason without using elapsed time."""

from types import SimpleNamespace

import pytest

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import FAILED, SUCCEEDED
from mongla_control.fc.srot_fc import SrotFC


@pytest.mark.parametrize(('detail', 'text'), [
    (sp.MOVE_DETAIL_TIMED_OUT, 'board timeout before reaching the target'),
    (sp.MOVE_DETAIL_NOT_STARTED, 'the board did not start the move in AUTO'),
    (0, 'board reported a failure'),
    (999, 'board reported a failure'),
])
def test_move_failed_uses_only_the_board_detail(detail, text):
    ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_FAILED, result_param2=detail)
    banner = SimpleNamespace(text='CFG board banner', severity=6)
    fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack, 'STATUSTEXT': banner}), log=None)
    result = fc._relay_move_ack('set_depth', None, None, 0.1)
    assert result.code == FAILED
    assert result.reason == f'set_depth: {text}'


@pytest.mark.parametrize(('mode', 'armed', 'detail', 'expected'), [
    (sp.MODE_DEPTH_HOLD, True, sp.MOVE_DETAIL_REACHED, SUCCEEDED),
    # set_depth owns depth: STABILIZE after it means depth control was lost.
    (sp.MODE_STABILIZE, True, sp.MOVE_DETAIL_REACHED, FAILED),
    (sp.MODE_SURFACE, True, sp.MOVE_DETAIL_REACHED, FAILED),
    (sp.MODE_DEPTH_HOLD, False, sp.MOVE_DETAIL_REACHED, FAILED),
    (sp.MODE_DEPTH_HOLD, True, 0, FAILED),
])
def test_completion_requires_the_board_detail_for_an_auto_handoff(mode, armed, detail, expected):
    ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_ACCEPTED,
                          result_param2=detail, _mono=1.0)
    heartbeat = SimpleNamespace(base_mode=128 if armed else 0, custom_mode=mode, _mono=1.1)
    fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack, 'HEARTBEAT': heartbeat}), log=None)
    assert fc._relay_move_ack('set_depth', None, None, 0.1).code == expected


def test_bondor_and_other_vehicle_acks_cannot_complete_a_mongla_move():
    ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_ACCEPTED,
                          target_system=sp.SOURCE_SYSID, target_component=190,
                          get_srcSystem=lambda: sp.VEHICLE_SYSID,
                          get_srcComponent=lambda: sp.VEHICLE_COMPID)
    fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack}), log=None)
    assert fc._move_ack() is None
    ack.target_component = sp.SOURCE_COMPID
    ack.get_srcSystem = lambda: 2
    assert fc._move_ack() is None
    ack.get_srcSystem = lambda: sp.VEHICLE_SYSID
    assert fc._move_ack() is ack


def test_legacy_failure_can_still_show_board_warnings():
    ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_FAILED)
    warning = SimpleNamespace(text='Barometer jitter', severity=4)
    fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack, 'STATUSTEXT': warning}), log=None)
    result = fc._relay_move_ack('set_depth', None, None, 0.1)
    assert result.reason == 'set_depth: board reported a failure (Barometer jitter)'


def test_a_reached_depth_that_ends_in_stabilize_is_not_a_held_depth():
    """The board hands a finished move to STABILIZE only when depth is not
    healthy (task_control_loop.cpp: `depth_ok ? DEPTH_HOLD : STABILIZE`), and
    STABILIZE flies the pilot's throttle, not the pressure loop. A set_depth
    that ends there has lost the depth it was asked for (#609, #620)."""
    def run(verb):
        ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_ACCEPTED,
                              result_param2=sp.MOVE_DETAIL_REACHED, _mono=1.0)
        heartbeat = SimpleNamespace(base_mode=128, custom_mode=sp.MODE_STABILIZE, _mono=1.1)
        fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack, 'HEARTBEAT': heartbeat}), log=None)
        return fc._relay_move_ack(verb, None, None, 0.1)
    held = run('set_depth')
    assert held.code == FAILED and 'depth' in held.reason
    assert run('move_forward').code == SUCCEEDED
