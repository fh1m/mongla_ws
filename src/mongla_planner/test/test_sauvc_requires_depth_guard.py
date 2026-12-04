"""Competition motion cannot start on optical-flow scale alone."""
from types import SimpleNamespace as NS

import pytest

from mongla_planner import preflight


@pytest.mark.parametrize('value', [None, 0.0, -1.0, float('inf'), float('nan')])
def test_sauvc_requires_finite_positive_readback_even_with_flow_override(monkeypatch, value):
    monkeypatch.setattr(preflight, '_manager_param', lambda *_: value)
    with pytest.raises(RuntimeError, match='active finite positive shield_max_depth_m'):
        preflight.run(None, None, None, None, allow_no_height=True, require_depth_guard=True)


def test_active_limit_and_flow_scale_are_separate(monkeypatch):
    monkeypatch.setattr(preflight, '_manager_param', lambda *_: 0.9)
    monkeypatch.setattr(preflight, 'course_for', lambda _: None)
    monkeypatch.setattr(preflight, '_latched_string', lambda *_, **__: 'pool_depth')
    log = NS(info=lambda _: None, warning=lambda _: None, error=lambda _: None)
    preflight.run(None, None, log, None, allow_no_height=False, require_depth_guard=True)
    monkeypatch.setattr(preflight, '_latched_string', lambda *_, **__: None)
    preflight.run(None, None, log, None, allow_no_height=False, require_depth_guard=True)
    monkeypatch.setattr(preflight, '_latched_string', lambda *_, **__: 'no height')
    with pytest.raises(RuntimeError, match='flow has no floor'):
        preflight.run(None, None, log, None, allow_no_height=False, require_depth_guard=True)
