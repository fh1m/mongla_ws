"""A move that ran to its timeout is not a move that could not start.

The board answers SROT_MOVE with MAV_RESULT_FAILED for two different events:
its own move timeout (`MoveOutcome::TIMED_OUT`) and a move that never entered
AUTO (the 500 ms escape hatch in `mav_stream.cpp updateMove`). Armed on the
bench on 2026-12-03, every set_depth ran its closed depth loop for its full
6 s timeout, since depth cannot change in air, and the host reported
"could not start" with the board's periodic config banner appended. The
operator was told the opposite of what happened.

The host tells them apart by when the FAILED arrives against the timeout it
sent as p5, and it appends only board text of WARNING severity or worse.
"""
import threading
import time

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import FAILED
from mongla_control.fc.srot_fc import SrotFC


class _Mav:
    def __init__(self):
        self.sent = []


class _Master:
    def __init__(self):
        self.mav = _Mav()
        self.messages = {}


def _fc():
    fc = SrotFC(_Master(), log=None)
    fc.stop_motion = lambda *a, **k: None
    return fc


def _ack(result):
    return type('A', (), {'command': sp.CMD_SROT_MOVE, 'result': result,
                          'progress': 0})()


def _text(text, severity):
    return type('ST', (), {'text': text.encode(), 'severity': severity})()


def _failed_after(fc, delay_s):
    def later():
        time.sleep(delay_s)
        fc.master.messages['COMMAND_ACK'] = _ack(sp.ACK_FAILED)
    threading.Thread(target=later, daemon=True).start()


def test_a_failed_at_the_board_timeout_says_the_move_ran():
    fc = _fc()
    fc.master.messages['COMMAND_ACK'] = _ack(sp.ACK_IN_PROGRESS)
    _failed_after(fc, 0.4)
    res = fc._relay_move_ack('set_depth', None, None, 5.0, board_timeout_s=0.4)
    assert res.code == FAILED
    assert 'could not start' not in res.reason
    assert 'timeout' in res.reason and '0.4' in res.reason


def test_a_failed_well_before_the_timeout_still_says_could_not_start():
    fc = _fc()
    fc.master.messages['COMMAND_ACK'] = _ack(sp.ACK_FAILED)
    res = fc._relay_move_ack('set_depth', None, None, 5.0, board_timeout_s=6.0)
    assert res.code == FAILED
    assert 'could not start' in res.reason


def test_the_board_config_banner_is_not_a_failure_reason():
    fc = _fc()
    # MAV_SEVERITY_INFO (6), as the board's configBanner sends it every 60 s.
    fc.master.messages['STATUSTEXT'] = _text('CFG r15 FR=1 DIR=-1,1,1,1,1,1,1,-1', 6)
    out = fc._terminal_reason('set_depth', FAILED, sp.ACK_FAILED)
    assert 'CFG' not in out


def test_a_board_error_is_still_the_failure_reason():
    fc = _fc()
    fc.master.messages['STATUSTEXT'] = _text('Depth refused: baro jitter 20.1 mbar', 3)
    out = fc._terminal_reason('set_depth', FAILED, sp.ACK_FAILED)
    assert 'baro jitter' in out
