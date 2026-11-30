"""Cancellation must survive later admissions and a delayed STOP must not undo SURFACE."""
from contextlib import nullcontext
import threading
from types import SimpleNamespace

import pytest

from mongla_control.errors import MovementError
from mongla_control.mongla import Mongla
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc import srot_protocol as sp
from test_srot_fc import _FakeMaster


def facade():
    fc = SimpleNamespace(is_armed=lambda: True,
                         get_attitude=lambda: None,
                         stop_motion=lambda **kw: None,
                         set_mode=lambda mode, **kw: (True, mode))
    log = SimpleNamespace(info=lambda s: None, warning=lambda s: None,
                          error=lambda s: None)
    return Mongla(fc, log)


def test_new_scope_cannot_revive_old_abort_predicate():
    m = facade()
    with m._command_scope('move_forward'):
        old_abort = m._abort_fn
    m.request_abort()
    with m._command_scope('move_forward'):
        assert old_abort(), 'new admission revived an old command'
        assert not m._abort_fn()


def test_cancel_between_dispatch_and_scope_prevents_board_call():
    m = facade()
    sent = []
    m.fc.move = lambda *a, **kw: sent.append(a)
    context = getattr(m, 'command_context', lambda **kw: nullcontext())
    with pytest.raises(MovementError, match='abort|cancel|revoked'):
        with context(cancelled=lambda: True):
            m.move_forward(1)
    assert sent == []


def test_arm_waits_for_prior_scope_cleanup():
    m = facade()
    held, release, armed, attempted = (threading.Event() for _ in range(4))
    m.fc.arm = lambda *a, **kw: (armed.set() or True, 'ARMED')
    def old_command():
        with m._command_scope('move_forward'):
            held.set()
            release.wait(1)
    first = threading.Thread(target=old_command)
    first.start()
    assert held.wait(1)
    m.request_abort()
    def arm():
        attempted.set()
        m.arm()
    second = threading.Thread(target=arm)
    second.start()
    assert attempted.wait(1)
    try:
        assert not armed.wait(0.05), 'arm cleared cancellation before old cleanup'
    finally:
        release.set()
        first.join(1)
        second.join(1)
    assert armed.is_set()


def test_direct_surface_signals_host_loops_too():
    m = facade()
    assert m.surface(wait=False).success
    assert m._abort_fn()


def test_delayed_stop_does_not_undo_unconfirmed_surface_request():
    master = _FakeMaster()
    fc = SrotFC(master)
    fc.set_mode('SURFACE', timeout=0)
    master.mav.sent.clear()
    fc.stop_motion()
    assert not any(s[0] == 'cmd' and s[1] == sp.CMD_SROT_MOVE
                   for s in master.mav.sent)


def test_stale_bench_cleanup_cannot_disarm_or_change_surface():
    master = _FakeMaster()
    fc = SrotFC(master)
    fc.set_mode('SURFACE', timeout=0)
    master.mav.sent.clear()
    assert not fc.disarm(timeout=0, preserve_surface=True)[0]
    assert not fc.set_mode('STABILIZE', timeout=0, preserve_surface=True)[0]
    assert master.mav.sent == []
