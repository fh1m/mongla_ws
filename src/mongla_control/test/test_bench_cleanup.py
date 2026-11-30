"""Bench operations own cleanup on normal, aborted, unconfirmed and exceptional exits."""
import pytest
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc import srot_protocol as sp
from test_srot_fc import _FakeMaster


def fixture_fc(disarm_ok=True):
    fc = SrotFC(_FakeMaster())
    fc.is_armed = lambda: True
    fc.get_param = lambda *a, **kw: 1.0
    fc.thruster_health = lambda: (True, 'good')
    fc.set_mode = lambda *a, **kw: (False, 'unconfirmed')
    calls = []
    def disarm(*a, **kw):
        calls.append('DISARM')
        return disarm_ok, 'DISARMED' if disarm_ok else 'UNCONFIRMED'
    fc.disarm = disarm
    return fc, calls


def test_motor_test_end_explicitly_disarms():
    fc, calls = fixture_fc()
    ok, why = fc.motor_test(1, 10, seconds=0)
    assert calls == ['DISARM']
    assert ok and 'confirmed' in why.lower()


def test_motor_test_does_not_claim_success_without_disarm_confirmation():
    fc, calls = fixture_fc(False)
    ok, why = fc.motor_test(1, 10, seconds=0)
    assert calls == ['DISARM']
    assert not ok and 'UNCONFIRMED' in why


@pytest.mark.parametrize('method, token', [
    ('motor_detect', sp.MOTOR_DETECT_TOKEN), ('autotune', sp.AUTOTUNE_TOKEN),
    ('motor_tune', sp.MOTOR_TUNE_TOKEN)])
def test_unconfirmed_mode_entry_still_disarms(method, token):
    fc, calls = fixture_fc()
    ok, _ = getattr(fc, method)(token, timeout=0.01)
    assert not ok and calls == ['DISARM']


def test_abort_callback_exception_still_disarms():
    fc, calls = fixture_fc()
    def abort():
        raise RuntimeError('worker failed')
    with pytest.raises(RuntimeError, match='worker failed'):
        fc.motor_test(1, 10, seconds=1, abort_fn=abort)
    assert calls == ['DISARM']
