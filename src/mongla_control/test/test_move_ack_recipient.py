"""A MOVE result addressed to another controller can neither complete nor
erase ours (#627).

pymavlink keeps one COMMAND_ACK per msgid. Hengla addresses every MOVE ACK to
the requester (`mav_stream.cpp updateMove`), so with Bondor on the same link
its ACK lands in the slot ours was in, and the host read the slot: #597 made it
refuse the stranger, which left our own terminal ACK lost and the move waiting
out its budget. The reader thread now keeps the last ACK addressed to us.
"""
from types import SimpleNamespace

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import SUCCEEDED
from mongla_control.fc.srot_fc import SrotFC


def _ack(component, result=sp.ACK_ACCEPTED, detail=sp.MOVE_DETAIL_REACHED, mono=1.0):
    return SimpleNamespace(command=sp.CMD_SROT_MOVE, result=result, result_param2=detail,
                           target_system=sp.SOURCE_SYSID, target_component=component,
                           get_srcSystem=lambda: sp.VEHICLE_SYSID,
                           get_srcComponent=lambda: sp.VEHICLE_COMPID,
                           get_type=lambda: 'COMMAND_ACK', _mono=mono)


def _fc():
    hb = SimpleNamespace(base_mode=128, custom_mode=sp.MODE_DEPTH_HOLD, _mono=1.1)
    return SrotFC(SimpleNamespace(messages={'HEARTBEAT': hb}), log=None)


def test_a_bondor_ack_after_ours_does_not_erase_ours():
    fc = _fc()
    mine, bondor = _ack(sp.SOURCE_COMPID), _ack(190, result=sp.ACK_IN_PROGRESS)
    for msg in (mine, bondor):            # the reader sees both, in this order
        fc.master.messages['COMMAND_ACK'] = msg
        fc.note_command_ack(msg)
    assert fc._move_ack() is mine
    assert fc._relay_move_ack('move_forward', None, None, 0.5).code == SUCCEEDED


def test_an_ack_for_another_controller_never_reaches_the_slot():
    fc = _fc()
    fc.note_command_ack(_ack(190))
    assert fc._move_ack() is None


def test_clearing_before_a_new_command_forgets_the_old_result():
    fc = _fc()
    fc.note_command_ack(_ack(sp.SOURCE_COMPID))
    fc._clear_ack()
    assert fc._move_ack() is None


# ── Request tokens (#627, srot-control-board#119) ────────────────────────────
# SROT_MOVE param6 carries a token and every COMMAND_ACK for that request
# returns it in result_param2 above the detail byte, in the same frame.
def _tok(token, detail=0):
    return (token << sp.MOVE_TOKEN_SHIFT) | detail


def _cap(value=sp.MOVE_CAP_TOKEN):
    return SimpleNamespace(name='MOVE_CAP', value=float(value),
                           get_srcSystem=lambda: sp.VEHICLE_SYSID,
                           get_srcComponent=lambda: sp.VEHICLE_COMPID)


def _feed(fc, msg):
    fc.master.messages['COMMAND_ACK'] = msg
    fc.note_command_ack(msg)


def test_the_token_and_the_detail_come_apart():
    p2 = _tok(sp.MOVE_TOKEN_MAX, sp.MOVE_DETAIL_REACHED)
    assert 0 < p2 < 2 ** 31
    assert sp.move_ack_token(p2) == sp.MOVE_TOKEN_MAX
    assert sp.move_ack_detail(p2) == sp.MOVE_DETAIL_REACHED
    # A reply from firmware without tokens is the bare detail.
    assert sp.move_ack_token(sp.MOVE_DETAIL_REACHED) == 0
    assert sp.move_ack_detail(sp.MOVE_DETAIL_REACHED) == sp.MOVE_DETAIL_REACHED
    assert sp.move_ack_token(None) == 0 and sp.move_ack_detail(None) == 0


def test_a_late_terminal_ack_for_the_previous_request_cannot_complete_this_one():
    fc = _fc()
    _feed(fc, _ack(sp.SOURCE_COMPID, detail=_tok(5, sp.MOVE_DETAIL_REACHED)))
    assert fc._move_ack(token=6) is None
    assert fc._move_ack(token=5) is not None
    assert fc._move_ack() is not None                  # the drain still sees it
    fc._command_long = lambda *a, **k: True          # the timeout path sends a STOP
    assert fc._relay_move_ack('move_forward', None, None, 0.2, token=6).code != SUCCEEDED


def test_our_own_token_completes_the_move_and_keeps_its_detail():
    fc = _fc()
    _feed(fc, _ack(sp.SOURCE_COMPID, detail=_tok(6, sp.MOVE_DETAIL_REACHED)))
    assert fc._relay_move_ack('move_forward', None, None, 0.5, token=6).code == SUCCEEDED


def test_a_tokened_failure_still_gives_its_reason():
    fc = _fc()
    _feed(fc, _ack(sp.SOURCE_COMPID, result=sp.ACK_FAILED,
                   detail=_tok(6, sp.MOVE_DETAIL_TIMED_OUT)))
    res = fc._relay_move_ack('set_depth', None, None, 0.5, token=6)
    assert 'board timeout before reaching the target' in res.reason


def test_a_board_without_tokens_is_matched_as_before():
    fc = _fc()
    _feed(fc, _ack(sp.SOURCE_COMPID))                  # bare detail, no MOVE_CAP
    assert fc._move_ack(token=6) is not None


def test_a_board_that_announces_tokens_cannot_complete_a_move_without_one():
    fc = _fc()
    fc.note_named_value(_cap())
    _feed(fc, _ack(sp.SOURCE_COMPID))                  # no token in it
    assert fc._move_ack(token=6) is None


def test_a_capability_without_the_token_bit_changes_nothing():
    fc = _fc()
    fc.note_named_value(_cap(0))
    _feed(fc, _ack(sp.SOURCE_COMPID))
    assert fc._move_ack(token=6) is not None


def test_one_tokened_reply_is_enough_to_know_the_board_sends_them():
    fc = _fc()
    _feed(fc, _ack(sp.SOURCE_COMPID, result=sp.ACK_IN_PROGRESS, detail=_tok(6)))
    assert fc._move_ack(token=6) is not None
    _feed(fc, _ack(sp.SOURCE_COMPID))                  # then one with none
    assert fc._move_ack(token=7) is None


def test_each_move_and_each_stop_sends_a_fresh_valid_token():
    fc = _fc()
    sent = []
    fc._command_long = lambda cmd, **kw: sent.append(kw) or True
    fc._relay_move_ack = lambda *a, **k: sent.append({'wait': k.get('token')}) or \
        SimpleNamespace(code=SUCCEEDED)
    fc.get_mode = lambda: 'AUTO'
    fc.move('move_forward', duration=1.0, gain=30)
    fc.move('move_forward', duration=1.0, gain=30)
    fc.stop_motion()
    tokens = [kw['p6'] for kw in sent if 'p6' in kw]
    assert len(tokens) == 3 and len(set(tokens)) == 3, tokens
    assert all(float(t).is_integer() and 1 <= t <= sp.MOVE_TOKEN_MAX for t in tokens)
    # The wait is for the token that was sent.
    assert [kw['wait'] for kw in sent if 'wait' in kw] == tokens[:2]


def test_the_token_counter_wraps_inside_the_valid_range():
    fc = _fc()
    fc._move_token = sp.MOVE_TOKEN_MAX
    assert fc._next_move_token() == 1.0


def test_a_board_that_returns_tokens_over_the_wire_completes_only_its_own_request():
    """The same two cases through the bytes a board with srot-control-board#119
    sends: a COMMAND_ACK from the vehicle, addressed to us, with the token packed
    into result_param2 above the detail byte."""
    from io import BytesIO
    import pytest
    dialect = pytest.importorskip('pymavlink.dialects.v20.ardupilotmega')
    wire = BytesIO()
    board = dialect.MAVLink(wire, srcSystem=sp.VEHICLE_SYSID, srcComponent=sp.VEHICLE_COMPID)
    board.named_value_float_send(1000, b'MOVE_CAP', float(sp.MOVE_CAP_TOKEN))
    board.command_ack_send(sp.CMD_SROT_MOVE, sp.ACK_ACCEPTED, 100,
                           _tok(5, sp.MOVE_DETAIL_REACHED), sp.SOURCE_SYSID, sp.SOURCE_COMPID)
    cap, ack = dialect.MAVLink(None).parse_buffer(wire.getvalue())
    ack._mono = 1.0
    fc = _fc()
    fc.master.mav = SimpleNamespace(command_long_send=lambda *a, **k: None)   # the brake after a refusal
    fc.note_named_value(cap)
    _feed(fc, ack)
    assert sp.move_ack_token(ack.result_param2) == 5
    assert sp.move_ack_detail(ack.result_param2) == sp.MOVE_DETAIL_REACHED
    assert fc._move_ack(token=6) is None
    assert fc._relay_move_ack('move_forward', None, None, 0.2, token=6).code != SUCCEEDED
    _feed(fc, ack)                                     # the refusal consumed it
    assert fc._relay_move_ack('move_forward', None, None, 0.5, token=5).code == SUCCEEDED
