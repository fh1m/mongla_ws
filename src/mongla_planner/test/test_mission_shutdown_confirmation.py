"""The runner may detach its watchdog only after a confirmed disarm."""
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import pytest

from mongla_planner import mission


@pytest.mark.parametrize('reply', [False, None, 'raises'])
def test_shutdown_requires_an_explicit_disarm_result(reply):
    calls = []

    def disarm():
        calls.append('disarm')
        if reply == 'raises':
            raise RuntimeError('link unavailable')
        return None if reply is None else SimpleNamespace(success=reply)

    m = SimpleNamespace(stop=lambda: calls.append('stop'), disarm=disarm)
    assert mission._safe_shutdown(m) is False
    assert calls == ['stop', 'disarm']


def test_confirmed_disarm_can_end_cleanup_even_if_stop_raises():
    def stop():
        raise RuntimeError('stop refused')

    m = SimpleNamespace(stop=stop, disarm=lambda: SimpleNamespace(success=True))
    assert mission._safe_shutdown(m) is True


@pytest.mark.parametrize('disarmed', [False, True])
def test_keepalive_attaches_immediately_and_only_confirmed_stop_detaches(disarmed):
    node = MagicMock()
    keepalive = mission.MissionKeepAlive(node, 'fast_mission')
    keepalive._thread = MagicMock()       # no scheduler needed for this boundary
    keepalive.start()
    pub = node.create_publisher.return_value
    assert [c.args[0].data for c in pub.publish.call_args_list] == ['fast_mission']
    keepalive.stop(disarmed=disarmed)
    sent = [c.args[0].data for c in pub.publish.call_args_list]
    assert ('' in sent) is disarmed
    keepalive._thread.join.assert_called_once_with(timeout=1.0)


@pytest.mark.parametrize('reply', [False, None, 'raises', True])
@pytest.mark.parametrize('ending', ['return', 'raise', 'interrupt'])
def test_runner_exit_and_detach_match_the_actual_cleanup(monkeypatch, reply, ending):
    beats, calls = [], []
    log = MagicMock()
    node = MagicMock()
    node.get_logger.return_value = log
    node.create_publisher.return_value.publish.side_effect = lambda m: beats.append(m.data)
    client = MagicMock()
    vehicle = MagicMock()

    def disarm():
        calls.append('disarm')
        if reply == 'raises':
            raise RuntimeError('disarm not confirmed')
        return None if reply is None else SimpleNamespace(success=reply)

    def run(*_):
        if ending == 'raise':
            raise RuntimeError('mission failed')
        if ending == 'interrupt':
            raise KeyboardInterrupt

    vehicle.disarm.side_effect = disarm
    vehicle.stop.return_value = SimpleNamespace(success=True)
    monkeypatch.setattr(mission, 'discover', lambda: {'probe': run})
    monkeypatch.setattr(mission, 'Node', lambda *_: node)
    monkeypatch.setattr(mission, 'MonglaClient', lambda *_: client)
    monkeypatch.setattr(mission, 'MonglaMission', lambda *_: vehicle)
    monkeypatch.setattr(mission, 'MissionText', lambda *_: SimpleNamespace(on_send=lambda *_: None))
    monkeypatch.setattr(mission.rclpy, 'init', lambda **_: None)
    monkeypatch.setattr(mission.rclpy, 'ok', lambda: False)
    preflight = ModuleType('mongla_planner.preflight')
    preflight.run = lambda *_, **__: None
    monkeypatch.setitem(sys.modules, 'mongla_planner.preflight', preflight)
    monkeypatch.setattr(sys.modules['mongla_planner'], 'preflight', preflight, raising=False)

    with pytest.raises(SystemExit) as exit_info:
        mission.main(['probe'])
    expected = 130 if ending == 'interrupt' else (0 if ending == 'return' and reply is True else 1)
    assert exit_info.value.code == expected
    assert calls == ['disarm']
    assert 'probe' in beats, 'even a mission shorter than 0.5 s must attach'
    assert ('' in beats) is (reply is True)
    node.destroy_node.assert_called_once()
    if reply is not True:
        assert not any('complete OK' in str(c) for c in log.info.call_args_list)
