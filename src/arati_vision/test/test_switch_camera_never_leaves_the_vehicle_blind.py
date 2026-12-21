"""switch_camera refuses a camera whose detector is not running BEFORE
pausing anything, so a typo cannot leave the vehicle with no detector."""
import types

from arati_vision.utils import switch_camera as sc


def test_a_missing_target_pauses_nothing(monkeypatch):
    calls = []
    monkeypatch.setattr(sc.rclpy, 'init', lambda: None)
    monkeypatch.setattr(sc.rclpy, 'ok', lambda: False)
    monkeypatch.setattr(sc, 'Node', lambda name: types.SimpleNamespace(
        get_node_names=lambda: ['arati_detector_forward', 'arati_detector_downward'],
        destroy_node=lambda: None))
    monkeypatch.setattr(sc, '_set_paused',
                        lambda node, det, paused, t: calls.append((det, paused)) or True)
    assert sc.main(['fowrard']) == 2
    assert calls == []
    assert sc.main(['downward']) == 0
    assert calls == [('/arati_detector_forward', True),
                     ('/arati_detector_downward', False)]
