"""Two threads asking for parameters at once both get their answers (issue #17).

pymavlink keeps ONE PARAM_VALUE slot. get_param / set_param / set_default_gain
each popped it and polled it, so the telemetry timer's set_default_gain could
erase an action thread's channel_role reply -- the loser timed out reading
"unreadable", and `fire()` turns an unreadable role into a refusal. The reader
now files every reply under its own name.
"""
import threading
import time
from types import SimpleNamespace

import pytest

from test_srot_fc import _fc


def _reply(name, value):
    return SimpleNamespace(param_id=name.encode(), param_value=float(value),
                           _timestamp=time.time())


def _board(fc, replies):
    """Deliver a completed reply burst only after every expected request.

    The old 50 ms timer started before the callers and could answer before
    either request; the production freshness gate correctly refuses such old
    answers. The send boundary establishes causality without a
    scheduling assumption. The first send returns immediately: waiting there
    would deadlock the second caller behind the production transmit lock.
    """
    requested = set()
    expected = {name for name, _ in replies}

    def request(_sysid, _compid, pid, *_rest):
        name = pid.decode() if isinstance(pid, bytes) else str(pid)
        requested.add(name)
        if requested == expected:
            # The reader retained every name, but pymavlink's one slot exposes
            # only the LAST reply of this completed burst. Even a waiter that
            # runs between callbacks cannot recover the overwritten first name
            # through that slot; both reads must use the actual demultiplexer.
            for reply_name, value in replies:
                msg = _reply(reply_name, value)
                fc.note_param_value(msg)
            fc.master.messages['PARAM_VALUE'] = msg

    # Replace the fake sends completely: the shared _fc helper auto-answers
    # through the one slot, which would bypass this test's scripted boundary.
    fc.master.mav.param_request_read_send = request
    fc.master.mav.param_set_send = request
    return requested


@pytest.mark.parametrize('replies', [
    [('SERVO9_ROLE', 2.0), ('JS_GAIN_DEFAULT', 1.0)],
    [('JS_GAIN_DEFAULT', 1.0), ('SERVO9_ROLE', 2.0)],
])
def test_two_concurrent_reads_both_get_their_own_value(replies):
    """Falsified by a None: that is the reply the other thread erased."""
    fc = _fc()
    fc.note_param_value(_reply('WARMUP', 0))            # the reader is running
    out = {}
    requested = _board(fc, replies)
    t1 = threading.Thread(target=lambda: out.__setitem__(
        'role', fc.get_param('SERVO9_ROLE', timeout=1.0)))
    t2 = threading.Thread(target=lambda: out.__setitem__(
        'gain', fc.get_param('JS_GAIN_DEFAULT', timeout=1.0)))
    t1.start(); t2.start(); t1.join(); t2.join()
    assert requested == {'SERVO9_ROLE', 'JS_GAIN_DEFAULT'}
    assert out == {'role': 2.0, 'gain': 1.0}


def test_a_reply_older_than_the_request_is_not_the_answer():
    """A value filed BEFORE this request was sent is last time's, not this one's."""
    fc = _fc()
    fc.note_param_value(_reply('SERVO9_ROLE', 1.0))     # stale
    assert fc.get_param('SERVO9_ROLE', timeout=0.2) is None


def test_set_param_confirms_on_its_own_echo():
    fc = _fc()
    fc.note_param_value(_reply('WARMUP', 0))
    _board(fc, [('JS_GAIN_DEFAULT', 1.0)])
    assert fc.set_default_gain(1.0, timeout=1.0) is True


def test_without_a_reader_the_single_slot_path_still_works():
    fc = _fc()
    def respond(_sysid, _compid, pid, _index):
        assert pid == b'SERVO9_ROLE'
        fc.master.messages['PARAM_VALUE'] = _reply('SERVO9_ROLE', 2.0)
    fc.master.mav.param_request_read_send = respond
    assert fc.get_param('SERVO9_ROLE', timeout=1.0) == 2.0


def test_the_reader_routes_every_param_value_to_the_table():
    import pathlib
    src = (pathlib.Path(__file__).resolve().parents[2] / 'mongla_manager'
           / 'mongla_manager' / 'auv_manager_node.py').read_text(encoding='utf-8')
    assert "'PARAM_VALUE': note_param" in src


class _Clock:
    def __init__(self):
        self.t = 100.0

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


@pytest.mark.parametrize('reader', [False, True])
@pytest.mark.parametrize('write', [False, True])
def test_a_reply_while_waiting_for_tx_is_not_this_requests_echo(monkeypatch, reader, write):
    """Another writer owns TX; its reply arrives before this request can send."""
    from mongla_control.fc import srot_params
    fc, clock = _fc(), _Clock()
    monkeypatch.setattr(srot_params, 'time', clock)
    if reader:
        fc.note_param_value(_reply('WARMUP', 0.0))

    class WaitingForWriter:
        def __enter__(self):
            clock.t += 0.05
            old = _reply('SERVO9_ROLE', 2.0)
            if reader:
                fc.note_param_value(old)
            else:
                fc.master.messages['PARAM_VALUE'] = old
            clock.t += 0.05

        def __exit__(self, *_args):
            pass

    fc._tx_lock = WaitingForWriter()
    sent = []
    fc.master.mav.param_request_read_send = lambda *args: sent.append(args)
    fc.master.mav.param_set_send = lambda *args: sent.append(args)
    if write:
        assert fc.set_param('SERVO9_ROLE', 2.0, timeout=0.2) is False
    else:
        assert fc.get_param('SERVO9_ROLE', timeout=0.2) is None
    assert len(sent) == 1


@pytest.mark.parametrize('reader', [False, True])
@pytest.mark.parametrize('write', [False, True])
def test_reply_budget_begins_when_the_parameter_request_can_send(monkeypatch, reader, write):
    """A queued request still has its response budget after it owns the wire."""
    from mongla_control.fc import srot_params
    fc, clock = _fc(), _Clock()
    monkeypatch.setattr(srot_params, 'time', clock)
    if reader:
        fc.note_param_value(_reply('WARMUP', 0.0))

    class WaitingForWriter:
        def __enter__(self):
            clock.t += 1.0          # longer than the response timeout

        def __exit__(self, *_args):
            pass

    fc._tx_lock = WaitingForWriter()

    def respond(*_args):
        reply = _reply('SERVO9_ROLE', 2.0)
        if reader:
            fc.note_param_value(reply)
        else:
            fc.master.messages['PARAM_VALUE'] = reply

    fc.master.mav.param_request_read_send = respond
    fc.master.mav.param_set_send = respond
    if write:
        assert fc.set_param('SERVO9_ROLE', 2.0, timeout=0.2) is True
    else:
        assert fc.get_param('SERVO9_ROLE', timeout=0.2) == 2.0
