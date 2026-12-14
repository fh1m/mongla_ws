"""Every control-only water stage gives the tether a window before it arms.

The water test runs untethered: the operator starts a stage in tmux on Kutum
and pulls the cable. A stage that arms at once dives with the tether on.
wet_depth and wet_verbs did, while out_and_back counted down (2026-12-10).
"""
import importlib

import pytest

STAGES = ('wet_depth', 'wet_verbs', 'out_and_back', 'pool_route')


class _Recorder:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        def _call(*a, **k):
            self.calls.append(name)
            return type('R', (), {'success': True, 'message': 'ok', 'final_value': 0.0})()
        return _call


@pytest.mark.parametrize('stage', STAGES)
def test_the_countdown_comes_before_arm(stage):
    mission = importlib.import_module(f'mongla_planner.missions.{stage}')
    rec = _Recorder()
    mission.run(rec)
    assert 'countdown' in rec.calls and 'arm' in rec.calls, rec.calls
    assert rec.calls.index('countdown') < rec.calls.index('arm'), rec.calls
    assert mission.TETHER_S >= 10, 'too short to pull a tether and step back'
