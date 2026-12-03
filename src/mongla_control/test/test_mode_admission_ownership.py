"""Actual driver admission/cleanup must not supersede a newer surface request."""
import pytest
from types import SimpleNamespace as N
from test_srot_fc import _fc, _hb, _ARM_CMD
from mongla_control.errors import MovementError
from mongla_control.vision_verbs import _require_srot_vision_mode
from mongla_control.fc import srot_protocol as sp


def test_cancelled_arm_never_reaches_wire():
    fc = _fc()
    ok, why = fc.arm(timeout=0, abort=lambda: True)
    assert not ok and why == 'ABORTED_BEFORE_SEND'
    assert not any(s[0]=='cmd' and s[1]==_ARM_CMD for s in fc.master.mav.sent)


def test_late_arm_cleanup_preserves_surface():
    fc = _fc()
    fc.set_mode('SURFACE', timeout=0)
    fc.master.mav.sent.clear()
    assert fc._disarm_after_abort() == (False, 'ABORTED_SUPERSEDED_BY_SURFACE')
    assert fc.master.mav.sent == []


def test_vision_mode_read_then_surface_then_write():
    fc = _fc()
    fc.master.messages['HEARTBEAT'] = _hb(True)
    original = fc.set_mode
    def interleave(mode, **kw):
        original('SURFACE', timeout=0)
        return original(mode, timeout=0, **kw)
    fc.set_mode = interleave
    with pytest.raises(MovementError, match='SUPERSEDED_BY_SURFACE'):
        _require_srot_vision_mode(fc, None, 'vision_move')
    sent = [s[2][1] for s in fc.master.mav.sent
            if s[0]=='cmd' and s[1]==176]
    assert sent == [sp.MODE_INTS['SURFACE']]


def test_unconfirmed_mode_is_not_admitted_from_cached_stabilize():
    modes=iter(['AUTO', 'STABILIZE'])
    fc=N(get_mode=lambda:next(modes),set_mode=lambda *a,**kw:(False,'UNCONFIRMED'))
    with pytest.raises(MovementError, match='UNCONFIRMED'):
        _require_srot_vision_mode(fc,None,'vision_move')


@pytest.mark.parametrize('method,args', [('_motor_detect_run',(0,)),('_autotune_run',(0,)),('_motor_tune_run',(0,))])
def test_cancel_during_parameter_preflight_never_enters_tune(method,args):
    fc=_fc(); fc.get_param=lambda name:0.
    fc.set_mode=lambda *a,**kw:pytest.fail('cancelled mode sent')
    call=getattr(fc,method)
    result=call(*args,lambda:True,**({'warn':''} if method=='_motor_tune_run' else {}))
    assert not result[0] and 'before mode entry' in result[1]


@pytest.mark.parametrize('operation', ['arm', 'disarm', 'mode', 'servo', 'move'])
def test_cancel_after_tx_wait_is_checked_before_wire(operation):
    from mongla_control.fc.base import ACTUATION_NOT_SENT
    fc=_fc(); cancelled={'yes':False}
    class QueueBoundary:
        def __enter__(self):
            # A safety owner changed while this old caller waited for TX.
            cancelled['yes']=True
        def __exit__(self,*a): pass
    fc._tx_lock=QueueBoundary()
    abort=lambda:cancelled['yes']
    if operation=='arm':
        assert not fc._arm_disarm(True,0,abort)[0]
    elif operation=='disarm':
        assert not fc.disarm(0,abort_fn=abort)[0]
    elif operation=='mode':
        assert not fc.set_mode('STABILIZE',0,abort_fn=abort)[0]
    elif operation=='servo':
        assert fc.set_servo_acked(9,2000,0,abort_fn=abort) is ACTUATION_NOT_SENT
    else:
        assert not fc.move('move_forward',duration=1,abort_fn=abort).ok
    assert not any(s[0]=='cmd' for s in fc.master.mav.sent)


@pytest.mark.parametrize('verb', ['disarm','surface'])
def test_safety_method_already_entered_cannot_send_after_losing_tx_admission(verb):
    from mongla_control.mongla import Mongla
    import logging
    fc=_fc(); m=Mongla(fc,logging.getLogger('safety-owner'))
    revoked={'yes':False}
    class QueueBoundary:
        def __enter__(self): revoked['yes']=True
        def __exit__(self,*a): pass
    fc._tx_lock=QueueBoundary()
    def signal():
        assert not revoked['yes']
        m.request_abort()
        return True
    with m.command_context(cancelled=lambda:revoked['yes'],abort_current=signal):
        result=m.disarm(timeout=0) if verb=='disarm' else m.surface(wait=False)
    assert not result.success
    assert not any(s[0]=='cmd' for s in fc.master.mav.sent)


def test_explicit_new_mode_can_leave_surface_but_revoked_mode_cannot():
    import logging
    from mongla_control.mongla import Mongla
    fc=_fc();m=Mongla(fc,logging.getLogger('mode-owner'))
    fc.set_mode('SURFACE',timeout=0);fc.master.mav.sent.clear()
    with pytest.raises(MovementError):
        with m.command_context(cancelled=lambda:True):
            m.set_mode('STABILIZE',timeout=0)
    assert not fc.master.mav.sent
    with m.command_context(cancelled=lambda:False):
        m.set_mode('STABILIZE',timeout=0)
    assert len(fc.master.mav.sent)==1
    assert not fc._surface_requested
