"""A motion verb must never undo SURFACE, and a move a failsafe cut short
must never be reported as completed.

Firmware facts these guard against (srot-control-board f1d3ba9):
  * mav_commands.cpp: the SROT_MOVE handler sets `mode = AUTO` for EVERY
    move type, STOP included -- so the next mission leg, or a plain `stop`,
    pulls the board out of a leak/battery/GCS failsafe SURFACE and re-dives.
  * mav_stream.cpp: a move whose AUTO was displaced (failsafe, baro loss,
    disarm) is latched done and ACKed ACCEPTED at 100 %.
"""

import time
from types import SimpleNamespace

import pytest
import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
from pymavlink import mavutil

from arati_control.fc import srot_protocol as sp
from arati_control.fc.base import DENIED, FAILED, SUCCEEDED
from arati_control.fc.srot_fc import SrotFC

from test_srot_fc import _FakeMaster, _ack  # noqa: E402  (shared fakes)

_ARMED = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED


@pytest.fixture(autouse=True)
def _fast(monkeypatch):
    import arati_control.fc.srot_motion as motion
    import arati_control.fc.srot_moves as moves
    monkeypatch.setattr(moves, '_ACK_MIN_BUDGET_S', 0.3)
    monkeypatch.setattr(moves, '_ACK_MARGIN_S', 0.2)
    monkeypatch.setattr(motion, '_POST_ACK_HB_WAIT_S', 0.1)   # read by move()


def _hb(mode, armed=True, t=None):
    return SimpleNamespace(custom_mode=sp.MODE_INTS[mode],
                           base_mode=_ARMED if armed else 0,
                           autopilot=mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                           _timestamp=time.time() if t is None else t,
                           _mono=time.monotonic())


def _fc_with_board(mode, armed=True):
    m = _FakeMaster()
    m.messages['HEARTBEAT'] = _hb(mode, armed)
    m.messages['HEARTBEAT']._mono -= 0.1
    return SrotFC(m)


def _moves_sent(fc):
    return [s for s in fc.master.mav.sent
            if s[0] == 'cmd' and s[1] == sp.CMD_SROT_MOVE]


@pytest.mark.parametrize('verb,kw', [
    ('move_forward', dict(duration=3.0, gain=50.0)),
    ('set_depth', dict(target=-1.0)),
    ('yaw_left', dict(duration=1.0, gain=30.0)),
])
def test_no_move_is_sent_into_surface(verb, kw):
    fc = _fc_with_board('SURFACE')
    fc.master.auto_ack = _ack(sp.ACK_ACCEPTED)
    res = fc.move(verb, **kw)
    assert res.code == DENIED and 'SURFACE' in res.reason
    assert not _moves_sent(fc), 'a SROT_MOVE would have switched the board to AUTO'


def test_stop_in_surface_is_a_no_op_not_a_re_dive():
    fc = _fc_with_board('SURFACE')
    res = fc.move('stop')
    assert res.code == SUCCEEDED
    assert not _moves_sent(fc)
    fc.stop_motion()
    assert not _moves_sent(fc)


def _board_answers(fc, hb_after_ack):
    """The ACK lands on send; a heartbeat after it only if `hb_after_ack`."""
    master = fc.master
    orig = master.mav.command_long_send

    def send(*a):
        orig(*a)
        master.messages['COMMAND_ACK'] = _ack(sp.ACK_ACCEPTED)
        if hb_after_ack:
            master.messages['HEARTBEAT'] = _hb('AUTO', t=time.time() + 0.01)
    master.mav.command_long_send = send


def test_moves_still_go_out_in_normal_modes():
    fc = _fc_with_board('AUTO')
    _board_answers(fc, hb_after_ack=True)    # the board sends HEARTBEAT at 10 Hz
    res = fc.move('move_forward', duration=3.0, gain=50.0)
    assert res.code == SUCCEEDED
    assert _moves_sent(fc)


def test_a_heartbeat_from_before_the_ack_cannot_vouch_for_the_move():
    """Cloud audit, 2026-11-07. With no heartbeat after the ACK, the one in
    hand predates the move's end: ARMED and AUTO whatever a failsafe did since.
    Judged on it, a cut-short move read as completed exactly when the link was
    struggling. INJECTION-VERIFIED: drop the stale-heartbeat return and this
    reports SUCCEEDED."""
    fc = _fc_with_board('AUTO')
    _board_answers(fc, hb_after_ack=False)
    res = fc.move('move_forward', duration=3.0, gain=50.0)
    assert res.code == FAILED, res.reason
    assert 'unverified' in res.reason


def test_a_move_cut_short_by_a_failsafe_surface_is_failed_not_completed():
    """The ACK says ACCEPTED 100 %, but the heartbeat after it says SURFACE."""
    fc = _fc_with_board('AUTO')
    master = fc.master
    orig = master.mav.command_long_send

    def send(*a):
        orig(*a)
        # The board: failsafe -> SURFACE, the move is cancelled and latched done.
        master.messages['COMMAND_ACK'] = _ack(sp.ACK_ACCEPTED)
        master.messages['HEARTBEAT'] = _hb('SURFACE', t=time.time() + 0.01)
    master.mav.command_long_send = send
    res = fc.move('move_forward', duration=3.0, gain=50.0)
    assert res.code == FAILED, res.reason
    assert 'SURFACE' in res.reason


def test_a_move_cut_short_by_a_disarm_is_failed():
    fc = _fc_with_board('AUTO')
    master = fc.master
    orig = master.mav.command_long_send

    def send(*a):
        orig(*a)
        master.messages['COMMAND_ACK'] = _ack(sp.ACK_ACCEPTED)
        master.messages['HEARTBEAT'] = _hb('AUTO', armed=False, t=time.time() + 0.01)
    master.mav.command_long_send = send
    res = fc.move('move_forward', duration=3.0, gain=50.0)
    assert res.code == FAILED and 'DISARM' in res.reason


def test_a_genuinely_completed_move_still_succeeds():
    fc = _fc_with_board('AUTO')
    master = fc.master
    orig = master.mav.command_long_send

    def send(*a):
        orig(*a)
        master.messages['COMMAND_ACK'] = _ack(sp.ACK_ACCEPTED)
        master.messages['HEARTBEAT'] = _hb('AUTO', t=time.time() + 0.01)
    master.mav.command_long_send = send
    assert fc.move('move_forward', duration=3.0, gain=50.0).code == SUCCEEDED


def test_the_manager_asks_for_a_fast_heartbeat():
    from arati_manager.node_support import SROT_MESSAGE_RATES
    hz = SROT_MESSAGE_RATES.get(mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 1)
    assert hz >= 10, 'at 1 Hz a failsafe SURFACE is invisible for up to a second'


def test_a_wall_clock_step_back_cannot_make_a_pre_ack_heartbeat_vouch():
    """Issue #432. The heartbeat in hand arrived BEFORE the ACK, but the wall
    clock stepped back between them, so its wall stamp reads later than the
    ACK's. Ordered by wall time it vouched for the move: ARMED and AUTO, so
    SUCCEEDED, whatever a failsafe did after it. Ordered by receipt on the
    monotonic clock it is older, and the move is unverified."""
    fc = _fc_with_board('AUTO')
    fc.master.messages['HEARTBEAT']._timestamp = time.time() + 60.0
    _board_answers(fc, hb_after_ack=False)
    res = fc.move('move_forward', duration=3.0, gain=50.0)
    assert res.code == FAILED, res.reason
    assert 'unverified' in res.reason


@pytest.mark.parametrize('verb,code', [('stop', SUCCEEDED), ('pause', FAILED)])
def test_only_a_stop_is_done_when_the_board_is_disarmed(verb, code):
    """A refused mission stops an unarmed board on its way out, and that read FAIL."""
    fc = _fc_with_board('STABILIZE', armed=False)
    master = fc.master
    orig = master.mav.command_long_send

    def send(*a):
        orig(*a)
        master.messages['COMMAND_ACK'] = _ack(sp.ACK_ACCEPTED)
        master.messages['HEARTBEAT'] = _hb('STABILIZE', armed=False, t=time.time() + 0.01)
    master.mav.command_long_send = send
    res = fc.move(verb, **({'duration': 0.1} if verb == 'pause' else {}))
    assert res.code == code and 'disarmed' in res.reason.lower()
    assert _moves_sent(fc), 'the stop still goes out: the heartbeat before it may be old'
