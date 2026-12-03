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


@pytest.mark.parametrize('method, token', [
    ('motor_detect', sp.MOTOR_DETECT_TOKEN), ('autotune', sp.AUTOTUNE_TOKEN),
    ('motor_tune', sp.MOTOR_TUNE_TOKEN)])
def test_a_timed_out_procedure_disarms_then_leaves_its_mode(method, token):
    """Issue #431: a timeout left the board armed AND in the procedure's mode,
    so the next arm restarted it. Cleanup is DISARM first, then a mode that is
    not the procedure, and success needs both confirmed."""
    fc, calls = fixture_fc()
    def set_mode(mode, *a, **kw):
        calls.append(mode)
        return (True, '') if mode not in ('MOTOR_DETECT', 'AUTOTUNE', 'MOTOR_TUNE') \
            else (False, 'unconfirmed')
    fc.set_mode = set_mode
    ok, why = getattr(fc, method)(token, timeout=0.01)
    assert not ok
    exits = calls[calls.index('DISARM'):]
    assert len(exits) == 2 and exits[1] not in ('MOTOR_DETECT', 'AUTOTUNE', 'MOTOR_TUNE'), calls
