"""The autotune CLI: briefing without the token, the tune with it, Ctrl-C aborts."""
import os
import threading
import time
from unittest.mock import MagicMock

import pytest

os.environ.setdefault('MAVLINK20', '1')

from mongla_control.fc import srot_protocol as sp
from mongla_manager.srot_autotune import run
from mongla_manager import srot_autotune as cli


def test_without_the_token_only_the_briefing_is_shown():
    fc = MagicMock()
    fc.autotune_briefing.return_value = 'briefing'
    lines = []
    assert run(fc, None, 150.0, threading.Event(), out=lines.append) == 1
    assert lines == ['briefing']
    fc.autotune.assert_not_called()
    assert run(fc, 'run autotune in water', 150.0, threading.Event(), out=lines.append) == 1
    fc.autotune.assert_not_called()                     # near-miss token is not the token


def test_with_the_token_the_tune_runs_and_ctrl_c_is_its_abort():
    fc = MagicMock()
    fc.autotune.return_value = (True, 'autotune finished')
    stop = threading.Event()
    assert run(fc, sp.AUTOTUNE_TOKEN, 120.0, stop, out=lambda s: None) == 0
    args, kw = fc.autotune.call_args
    assert args == (sp.AUTOTUNE_TOKEN,) and kw['timeout'] == 120.0
    assert kw['abort_fn']() is False
    stop.set()                                          # what the SIGINT handler does
    assert kw['abort_fn']() is True


def test_a_refused_tune_exits_nonzero():
    fc = MagicMock()
    fc.autotune.return_value = (False, 'autotune requires ARMED')
    assert run(fc, sp.AUTOTUNE_TOKEN, 150.0, threading.Event(), out=lambda s: None) == 1


def test_worker_failure_aborts_before_reporting_original_link_error():
    fc, cleaned = MagicMock(), []
    calls = []

    def check():
        calls.append(True)
        if len(calls) > 1:
            raise RuntimeError('fixture receive worker failed')

    def tune(*_, abort_fn, **__):
        assert abort_fn() is True
        cleaned.append(True)  # the tuner's own stop/disarm boundary
        return False, 'aborted'

    fc.autotune.side_effect = tune
    with pytest.raises(RuntimeError, match='receive worker failed'):
        run(fc, sp.AUTOTUNE_TOKEN, 150.0, threading.Event(), check_link=check)
    assert cleaned == [True]


def test_initial_heartbeat_failure_releases_both_connection_and_guard(monkeypatch):
    guard, conn = MagicMock(), MagicMock()
    conn.wait_heartbeat.return_value = None
    monkeypatch.setattr(cli, 'PortGuard', lambda _: guard)
    monkeypatch.setattr(cli.mavutil, 'mavlink_connection', lambda *_, **__: conn)
    with pytest.raises(ConnectionError, match='HEARTBEAT'):
        cli._open('offline-test', 115200)
    conn.close.assert_called_once()
    guard.release.assert_called_once()


def test_main_receives_live_parameter_replies_and_sends_heartbeats(monkeypatch, capsys):
    """Real loopback MAVLink; no serial device, ROS executor or motor command."""
    from pymavlink import mavutil
    host = mavutil.mavlink_connection('udpin:127.0.0.1:0',
        source_system=sp.SOURCE_SYSID, source_component=sp.SOURCE_COMPID)
    port = host.port.getsockname()[1]
    peer = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}',
                                     source_system=1, source_component=1)
    stopped = threading.Event()
    received, pending = [], []

    def board():
        next_hb = 0.
        while not stopped.is_set():
            now = time.monotonic()
            if now >= next_hb:
                peer.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_SUBMARINE, 3, 0, 0, 4)
                next_hb = now + .05
            msg = peer.recv_match(blocking=False)
            if msg is not None:
                received.append(msg.get_type())
                if msg.get_type() == 'PARAM_REQUEST_READ':
                    name = msg.param_id.encode() if isinstance(msg.param_id, str) else msg.param_id
                    pending.append((now + .55, name))
            while pending and pending[0][0] <= now:
                _, name = pending.pop(0)
                peer.mav.param_value_send(name, .125,
                    mavutil.mavlink.MAV_PARAM_TYPE_REAL32, 1, 0)
            stopped.wait(.001)

    worker = threading.Thread(target=board, daemon=True)
    worker.start()
    guard = MagicMock()
    monkeypatch.setattr(cli, 'PortGuard', lambda _: guard)
    monkeypatch.setattr(cli.mavutil, 'mavlink_connection', lambda *_, **__: host)
    monkeypatch.setattr(sp, 'AUTOTUNE_PID_PARAMS', ('ATC_RAT_RLL_P',))
    try:
        assert cli.main(['--path', 'loopback-test']) == 1  # briefing, not permission to tune
        assert 'ATC_RAT_RLL_P 0.1250' in capsys.readouterr().out
        assert received.count('HEARTBEAT') >= 2
        assert not any(t.name == 'srot-standalone-link' and t.is_alive()
                       for t in threading.enumerate())
        guard.release.assert_called_once()
    finally:
        stopped.set()
        worker.join(2)
        host.close()
        peer.close()
