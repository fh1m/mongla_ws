"""Competition motion cannot start on optical-flow scale alone."""
from types import SimpleNamespace as NS

import pytest

from arati_planner import preflight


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


# A limit set is not a limit that fits (#605): a floor surveyed for a deeper
# pool passes the finite-positive check and still lets the hull past the
# qualification lane's shallowest water.

def _run_with(monkeypatch, limit, bound, logs=None):
    import sys
    import types
    mod = types.ModuleType('fake_mission')
    if bound is not None:
        mod.MAX_DEPTH_M = bound
    sys.modules['fake_mission'] = mod

    def mission(*_):
        pass
    mission.__module__ = 'fake_mission'
    monkeypatch.setattr(preflight, '_manager_param', lambda *_: limit)
    monkeypatch.setattr(preflight, 'course_for', lambda _: None)
    monkeypatch.setattr(preflight, '_latched_string', lambda *_, **__: 'pool_depth')
    out = [] if logs is None else logs
    log = NS(info=out.append, warning=out.append, error=out.append)
    preflight.run(None, None, log, mission, allow_no_height=False, require_depth_guard=True)
    return out


def test_a_floor_deeper_than_the_missions_water_is_refused(monkeypatch):
    with pytest.raises(RuntimeError, match='deeper than this mission allows'):
        _run_with(monkeypatch, 3.0, 1.0)


def test_a_floor_inside_the_missions_water_is_accepted_and_reported(monkeypatch):
    logs = _run_with(monkeypatch, 0.9, 1.0)
    assert any('0.90 m' in m and 'shield_max_depth_m' in m for m in logs)


def test_a_mission_with_no_bound_is_judged_on_the_limit_alone(monkeypatch):
    _run_with(monkeypatch, 3.0, None)


def test_qualification_declares_its_lane_bound():
    from arati_planner.missions import competition_config as CFG
    from arati_planner.missions import sauvc_qualification as Q
    assert Q.MAX_DEPTH_M == -CFG.SAUVC_QUAL_MAX_DEPTH_M


@pytest.mark.parametrize('limit, ok', [(1.0, False), (1.11, False), (1.12, True), (1.3, True)])
def test_a_floor_the_dive_itself_would_reach_is_refused(monkeypatch, limit, ok):
    """The gate is passed at 1.0 m, and the README's example floor was 1.0 m."""
    monkeypatch.setattr(preflight, 'mission_const',
                        lambda fn, n: 1.0 if n == 'DIVES_TO_M' else None)
    if ok:
        _run_with(monkeypatch, limit, None)
    else:
        with pytest.raises(RuntimeError, match='dives to 1.00 m'):
            _run_with(monkeypatch, limit, None)


@pytest.mark.parametrize('name', ['sauvc_navigation', 'sauvc_target_acquisition',
                                  'sauvc_qualification', 'sauvc_full'])
def test_a_sauvc_mission_says_the_deepest_it_really_dives(name, monkeypatch):
    import importlib
    from sauvc_pool import Pool
    from arati_planner.missions import competition_config as CFG
    m = importlib.import_module(f'arati_planner.missions.{name}')
    from arati_planner.missions import sauvc_target_acquisition
    monkeypatch.setattr(sauvc_target_acquisition, 'SAUVC_DROPPER_CHANNEL', 9)
    if hasattr(m, 'hold_place'):
        monkeypatch.setattr(m, 'hold_place', lambda _a: None)
    d = Pool({})
    m.run(d)
    dives = [-c[1][0] for c in d.calls if c[0] == 'set_depth']
    assert dives and max(dives) == m.DIVES_TO_M <= -CFG.SAUVC_MAX_DEPTH_M
