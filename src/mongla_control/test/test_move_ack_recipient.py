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
