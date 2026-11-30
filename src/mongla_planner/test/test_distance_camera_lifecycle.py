"""Distance brackets temporarily pause vision and restore actual detector state."""
from types import SimpleNamespace as N

import pytest

from mongla_planner.dsl_cameras import CameraMixin


class Mission(CameraMixin):
    _KNOWN_CAMERAS = ('forward', 'downward')
    _CAM_SWITCH_SETTLE_S = 0.
    _DISCOVERY_SETTLE_S = 0.

    def __init__(self, both=False):
        self.camera = self._live_camera = 'forward'
        self._both_live = both
        self.paused = dict(forward=False, downward=not both)
        self.calls = []
        self.fail_phase = None
        self.fail_resume = False
        self.log = N(info=lambda m: None, warning=lambda m: None, debug=lambda m: None)

    def _detector_present(self, *a, **kw): return True
    def _subscribe_detections(self, name): pass
    def _publish_active_camera(self, name): pass
    def pause_detector(self, name): self.paused[name] = True
    def resume_detector(self, name):
        self.calls.append(name)
        if self.fail_resume:
            raise RuntimeError('detector unavailable')
        self.paused[name] = False

    def _send(self, command, *, phase):
        if phase == self.fail_phase:
            raise RuntimeError('distance unavailable')
        return N(final_value=1.25)


def test_successful_distance_bracket_really_resumes_prior_camera():
    m = Mission()
    m.calc_distance('start')
    assert all(m.paused.values())
    assert m.calc_distance('stop') == 1.25
    assert m.paused == {'forward': False, 'downward': True}
    assert m._live_camera == m.camera == 'forward'


@pytest.mark.parametrize('phase', ['start', 'stop'])
def test_distance_failure_restores_camera_before_propagating_failure(phase):
    m = Mission()
    m.fail_phase = phase
    if phase == 'stop':
        m.calc_distance('start')
    with pytest.raises(RuntimeError, match='distance unavailable'):
        m.calc_distance(phase)
    assert m.paused == {'forward': False, 'downward': True}


def test_distance_bracket_preserves_explicit_both_camera_mode():
    m = Mission(both=True)
    m.calc_distance('start')
    assert all(m.paused.values())
    m.calc_distance('stop')
    assert not any(m.paused.values()) and m._both_live


def test_failed_activation_is_not_cached_as_a_live_detector():
    m = Mission()
    m._live_camera = None
    m.fail_resume = True
    m._activate_camera('forward')
    assert m._live_camera is None
    m.fail_resume = False
    m._activate_camera('forward')
    assert m.calls == ['forward', 'forward']
    assert m._live_camera == 'forward'
