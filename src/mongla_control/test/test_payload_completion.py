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
    from mongla_control.fc.srot_payload import _OFF_ATTEMPTS
    offs = _OFF_ATTEMPTS if off_fails else 1      # a failed OFF is retried (#439)
    assert writes == [sp.PCA_SWITCH_ON_US] + [sp.PCA_SWITCH_OFF_US] * offs
    assert not result.ok
    assert result.code == (FIRE_OFF_UNCONFIRMED if off_fails else FIRE_NO_ACK)
    assert 'may have fired' in result.reason


def _offs(p):
    return [c for c in p._fc.servo_calls if c[1] == sp.PCA_SWITCH_OFF_US]


def _ons(p):
    return [c for c in p._fc.servo_calls if c[1] == sp.PCA_SWITCH_ON_US]


def _scripted(off_answers):
    """ON is accepted; OFF answers come from `off_answers` in order, then ACCEPTED."""
    answers = list(off_answers)
    def ack(us):
        if us == sp.PCA_SWITCH_ON_US:
            return sp.ACK_ACCEPTED
        return answers.pop(0) if answers else sp.ACK_ACCEPTED
    return ack


def test_a_temporarily_rejected_off_is_retried_and_the_shot_completes():
    """Issue #439. The board returns TEMPORARILY_REJECTED when its aux-state lock
    is busy, before changing the channel: OFF is idempotent, so it is sent again.
    One ON, two OFFs, de-energised, FIRED."""
    p = _payload({9: sp.PCA_ROLE_SWITCH}, ack=_scripted([sp.ACK_TEMPORARILY_REJECTED]))
    result = p.fire(9)
    assert result.ok, result.reason
    assert len(_ons(p)) == 1 and len(_offs(p)) == 2


@pytest.mark.parametrize('bad', [sp.ACK_TEMPORARILY_REJECTED, sp.ACK_DENIED, None])
def test_an_off_never_confirmed_is_retried_a_bounded_number_of_times(bad):
    from mongla_control.fc.srot_payload import _OFF_ATTEMPTS
    p = _payload({9: sp.PCA_ROLE_SWITCH}, ack=_scripted([bad] * 99))
    result = p.fire(9)
    assert result.code == FIRE_OFF_UNCONFIRMED and 'ENERGISED' in result.reason
    assert len(_ons(p)) == 1 and len(_offs(p)) == _OFF_ATTEMPTS > 1


def test_a_channel_whose_off_is_owed_is_never_fired_again_until_off_lands():
    """After every OFF failed, the next fire() on that channel sends OFF first
    and refuses the shot while OFF still fails: no second ON onto a channel
    that may still be energised."""
    from mongla_control.fc.srot_payload import _OFF_ATTEMPTS
    p = _payload({9: sp.PCA_ROLE_SWITCH}, ack=_scripted([sp.ACK_DENIED] * (2 * _OFF_ATTEMPTS)))
    assert p.fire(9).code == FIRE_OFF_UNCONFIRMED
    again = p.fire(9)
    assert again.code == FIRE_OFF_UNCONFIRMED and 'owed' in again.reason
    assert len(_ons(p)) == 1, 'a second ON went to a channel that may be energised'
    third = p.fire(9)                       # OFF now lands: the debt is paid first
    assert third.ok, third.reason
    assert len(_ons(p)) == 2


def test_an_exception_during_off_is_retried_too():
    p = _payload({9: sp.PCA_ROLE_SWITCH})
    calls = []
    original = p._fc.set_servo_acked
    def flaky(ch, us, timeout, **kw):
        if us == sp.PCA_SWITCH_OFF_US and not calls:
            calls.append(1)
            raise OSError('link hiccup')
        return original(ch, us, timeout, **kw)
    p._fc.set_servo_acked = flaky
    assert p.fire(9).ok
    assert len(_offs(p)) == 1 and calls == [1]
