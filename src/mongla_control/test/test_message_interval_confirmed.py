"""The rate the board runs, read back, not the rate we asked for (#615).

SET_MESSAGE_INTERVAL is ACCEPTED even when the board clamps the rate (20 ms
floor), so the ACK cannot say what was delivered. GET_MESSAGE_INTERVAL makes
the board emit MESSAGE_INTERVAL with its own value: microseconds, -1 for a
disabled stream, 0 for one it does not own (mav_stream.cpp getMessageInterval).
"""
from types import SimpleNamespace as NS

import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
from pymavlink import mavutil

from mongla_control.fc.srot_fc import SrotFC

GET = mavutil.mavlink.MAV_CMD_GET_MESSAGE_INTERVAL


class _Board:
    """A master whose board answers GET_MESSAGE_INTERVAL from a table."""

    def __init__(self, intervals_us, answer=True):
        self.messages = {}
        self.intervals = intervals_us
        self.answer = answer
        self.mav = NS(command_long_send=self._cmd)

    def _cmd(self, _sys, _comp, command, _conf, p1, *_rest):
        if command == GET and self.answer:
            mid = int(p1)
            self.messages['MESSAGE_INTERVAL'] = NS(
                message_id=mid, interval_us=self.intervals.get(mid, 0))


def _fc(board):
    return SrotFC(board, log=None)


def test_the_board_s_own_interval_is_returned_in_hz():
    assert _fc(_Board({30: 20000})).message_interval_hz(30, timeout=0.2) == 50.0


def test_disabled_and_unowned_streams_are_not_rates():
    fc = _fc(_Board({30: -1}))
    assert fc.message_interval_hz(30, timeout=0.2) == 0.0
    assert fc.message_interval_hz(99, timeout=0.2) is None


def test_no_reply_is_unknown():
    assert _fc(_Board({30: 20000}, answer=False)).message_interval_hz(30, timeout=0.1) is None


def test_a_stale_reply_for_another_stream_is_not_taken():
    board = _Board({30: 20000}, answer=False)
    board.messages['MESSAGE_INTERVAL'] = NS(message_id=30, interval_us=100000)
    assert _fc(board).message_interval_hz(30, timeout=0.1) is None


def test_shortfalls_name_a_clamped_or_unconfirmed_stream():
    from mongla_control.fc.srot_params import rate_shortfalls
    asked = {0: 10, 30: 100, 27: 50}
    got = {0: 10.0, 30: 50.0, 27: None}
    lines = rate_shortfalls(asked, got)
    assert len(lines) == 2
    assert any('30' in s and '100' in s and '50' in s for s in lines)
    assert any('27' in s and 'not confirmed' in s for s in lines)
    assert rate_shortfalls({0: 10}, {0: 10.0}) == []
