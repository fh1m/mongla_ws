"""Control conclusions use monotonic receipts, including when wall time steps."""
import time
from types import SimpleNamespace
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc import srot_protocol as sp
from test_srot_fc import _FakeMaster
from test_srot_leak_bit import _fc, _payload, LEAK


def test_post_ack_heartbeat_cannot_be_forged_by_wall_clock_step(monkeypatch):
    fc = SrotFC(_FakeMaster())
    fc.master.messages['HEARTBEAT'] = SimpleNamespace(
        _mono=50., _timestamp=1000., custom_mode=sp.MODE_INTS['AUTO'],
        base_mode=128, autopilot=0)
    monkeypatch.setattr('mongla_control.fc.srot_motion._POST_ACK_HB_WAIT_S', 0)
    # ACK was received at monotonic 51, after this heartbeat, even though a
    # backwards wall-clock step would put its wall timestamp at 900.
    assert fc._cut_short_by_mode_change(51.) is not None


def test_no_receipt_stamp_cannot_confirm_completion(monkeypatch):
    fc = SrotFC(_FakeMaster())
    fc.master.messages['HEARTBEAT'] = SimpleNamespace(
        _timestamp=time.time(), custom_mode=sp.MODE_INTS['AUTO'],
        base_mode=128, autopilot=0)
    monkeypatch.setattr('mongla_control.fc.srot_motion._POST_ACK_HB_WAIT_S', 0)
    assert fc._cut_short_by_mode_change(0.) is not None


def test_old_dry_health_cannot_hide_fresh_leak():
    fc = _fc(_payload(LEAK, LEAK, LEAK))
    fc.master.messages['SYS_STATUS']._mono = time.monotonic() - 30
    fc.note_named_value(SimpleNamespace(name='LEAK', value=1.))
    assert fc.sys_status_leak() is None
    assert fc.telemetry().leak is True
