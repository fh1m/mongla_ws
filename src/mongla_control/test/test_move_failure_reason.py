"""Decode the board's terminal move reason without using elapsed time."""

from types import SimpleNamespace

import pytest

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import FAILED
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


def test_legacy_failure_can_still_show_board_warnings():
    ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=sp.ACK_FAILED)
    warning = SimpleNamespace(text='Barometer jitter', severity=4)
    fc = SrotFC(SimpleNamespace(messages={'COMMAND_ACK': ack, 'STATUSTEXT': warning}), log=None)
    result = fc._relay_move_ack('set_depth', None, None, 0.1)
    assert result.reason == 'set_depth: board reported a failure (Barometer jitter)'
