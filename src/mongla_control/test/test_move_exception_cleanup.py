"""A feedback/I/O failure must not leave an admitted board primitive running."""
import pytest
from mongla_control.fc import srot_protocol as sp
from test_srot_fc import _fc, _ack, _moves, mavutil


def test_feedback_exception_brakes_before_it_leaves_the_driver(monkeypatch):
    fc = _fc()
    fc.master.auto_ack = _ack(sp.ACK_IN_PROGRESS, progress=20)
    monkeypatch.setattr(fc, '_drain_move_acks', lambda: 0)
    def broken_feedback(_):
        raise RuntimeError('feedback subscriber died')
    with pytest.raises(RuntimeError, match='feedback subscriber died'):
        fc.move('move_forward', duration=20, on_progress=broken_feedback)
    assert [m[0] for m in _moves(fc)] == [sp.MOVE_FORWARD, sp.MOVE_STOP]


def test_exception_cleanup_preserves_a_newer_surface_request(monkeypatch):
    fc = _fc()
    fc.master.auto_ack = _ack(sp.ACK_IN_PROGRESS, progress=20)
    monkeypatch.setattr(fc, '_drain_move_acks', lambda: 0)
    def interrupted(_):
        fc._command_long(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=1, p2=sp.MODE_SURFACE)
        raise RuntimeError('superseded')
    with pytest.raises(RuntimeError, match='superseded'):
        fc.move('move_forward', duration=20, on_progress=interrupted)
    assert [m[0] for m in _moves(fc)] == [sp.MOVE_FORWARD]


def test_failed_stop_does_not_hide_original_exception(monkeypatch):
    fc = _fc()
    fc.master.auto_ack = _ack(sp.ACK_IN_PROGRESS, progress=20)
    calls=[]
    def fail_stop():
        calls.append('stop')
        raise OSError('link failed')
    monkeypatch.setattr(fc, 'stop_motion', fail_stop)
    with pytest.raises(RuntimeError, match='original'):
        fc.move('move_forward', duration=20,
                on_progress=lambda _: (_ for _ in ()).throw(RuntimeError('original')))
    assert calls == ['stop']
