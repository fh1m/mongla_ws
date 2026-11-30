"""Actual pulse decisions with reconfiguration, cancellation and failed OFF ACKs."""
import pytest
from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.base import FIRE_REJECTED_ARM, FIRE_OFF_UNCONFIRMED
from test_srot_fc import _payload


@pytest.fixture(autouse=True)
def short_pulse(monkeypatch):
    monkeypatch.setattr('mongla_control.fc.srot_payload._FIRE_PULSE_S', 0)


def test_role_changed_after_preflight_is_rechecked():
    p = _payload({9: sp.PCA_ROLE_SWITCH})
    assert p.channel_role(9) == sp.PCA_ROLE_SWITCH
    p._fc.roles[9] = sp.PCA_ROLE_SERVO
    result = p.fire(9)
    assert result.code == FIRE_REJECTED_ARM
    assert p._fc.servo_calls == []


@pytest.mark.parametrize('off', [None, sp.ACK_DENIED, sp.ACK_TEMPORARILY_REJECTED])
def test_accepted_on_with_unconfirmed_off_is_not_complete(off):
    p = _payload({9: sp.PCA_ROLE_SWITCH},
                 ack=lambda us: sp.ACK_ACCEPTED if us == sp.PCA_SWITCH_ON_US else off)
    result = p.fire(9)
    assert not result.ok
    assert result.code == FIRE_OFF_UNCONFIRMED
    assert 'OFF' in result.reason and 'ENERGISED' in result.reason


def test_cancel_during_role_read_prevents_on():
    p = _payload({9: sp.PCA_ROLE_SWITCH})
    cancelled = [False]
    original = p._fc.get_param
    def read(*a, **kw):
        value = original(*a, **kw)
        cancelled[0] = True
        return value
    p._fc.get_param = read
    # The keyword is part of the corrected driver contract; the baseline has
    # no way to re-check cancellation after this blocking read.
    result = p.fire(9, abort_fn=lambda: cancelled[0])
    assert not result.ok
    assert not any(us == sp.PCA_SWITCH_ON_US for _, us in p._fc.servo_calls)


@pytest.mark.parametrize('off_fails', [False, True])
def test_activation_io_failure_still_deenergises_and_retains_uncertainty(off_fails):
    from test_srot_fc import _fc, _hb
    from mongla_control.fc.srot_payload import SrotPayload
    from mongla_control.fc.base import FIRE_NO_ACK, FIRE_OFF_UNCONFIRMED
    from mongla_control.fc import srot_protocol as sp
    fc=_fc(); fc.master.messages['HEARTBEAT']=_hb(False)
    writes=[]
    def write(ch,us,*a,**kw):
        writes.append(us)
        if us == sp.PCA_SWITCH_ON_US or off_fails:
            raise OSError('link failed after possible write')
        return sp.ACK_ACCEPTED
    fc.set_servo_acked=write
    result=SrotPayload(fc).fire(9)
    assert writes == [sp.PCA_SWITCH_ON_US,sp.PCA_SWITCH_OFF_US]
    assert not result.ok
    assert result.code == (FIRE_OFF_UNCONFIRMED if off_fails else FIRE_NO_ACK)
    assert 'may have fired' in result.reason
