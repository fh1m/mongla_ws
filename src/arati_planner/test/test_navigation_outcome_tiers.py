"""The gate result keeps its evidence tier from the vision verb to the scoreboard (#518).

The vision verb already tells an ESTIMATED_CROSSING (the gate ran off the frame
around the camera axis) from a COMMIT_UNVERIFIED (the commit leg ran, nothing
says the hull crossed). `navigate()` used to return `bool(passed)`, so the
scoreboard could only say "estimated" or "unconfirmed" and a blind transit
read the same as a lost gate. Only an estimated crossing admits later tasks,
and the name it was earned under reaches the note.
"""
import contextlib
import logging
from types import SimpleNamespace as NS

import pytest

from arati_planner.missions import sauvc_full, sauvc_navigation as nav
from arati_planner.run_budget import RunBudget


class _VisionResult:
    """The fields `navigate` reads from `vision_dsl.VisionResult`."""

    def __init__(self, reason, ok=False, committed=False):
        self.reason, self.ok, self.committed = reason, ok, committed

    def __bool__(self):
        return self.ok


_vision_result = _VisionResult


class _Hull:
    def __init__(self, moved):
        self.calls, self.notes, self.log = [], {}, logging.getLogger('t')
        hull = self

        class _V:
            def through(self, *a, **k):
                hull.calls.append('vision_through')
                return moved
        self.vision = _V()

    @contextlib.contextmanager
    def task(self, name, deadline_s=None):
        self.calls.append('task:' + name)
        yield

    def note(self, name, msg, success=True):
        self.notes.setdefault(name, []).append((msg, success))

    def use_budget(self, total_s, reserve_s=45.0):
        return RunBudget(total_s, reserve_s=reserve_s)

    def travel(self):
        return None

    def around_now(self):
        return {}

    def around(self, name='', **k):
        return []

    def held_heading(self):
        return 0.0

    def __getattr__(self, name):
        def call(*a, **k):
            self.calls.append(name)
            return NS(attempt=True, mode='full')
        return call


CROSSED = _vision_result('ESTIMATED_CROSSING', ok=True, committed=True)
COMMITTED = _vision_result('COMMIT_UNVERIFIED', committed=True)
LOST = _vision_result('LOST')


@pytest.mark.parametrize('moved, blind, tier, admits', [
    (CROSSED, True, 'ESTIMATED_CROSSING', True),
    (COMMITTED, True, 'COMMIT_UNVERIFIED', False),
    (LOST, True, 'BLIND_TRANSIT', False),
    (LOST, False, 'LOST', False),
])
def test_navigate_names_its_evidence_tier(monkeypatch, moved, blind, tier, admits):
    monkeypatch.setattr(nav, 'SAUVC_BLIND_TRANSIT_ENABLED', blind)
    hull = _Hull(moved)
    out = nav.navigate(hull)
    assert out.tier == tier
    assert bool(out) is admits
    assert ('move_distance' in hull.calls) is (tier == 'BLIND_TRANSIT')


def test_a_commit_is_never_followed_by_a_blind_leg(monkeypatch):
    monkeypatch.setattr(nav, 'SAUVC_BLIND_TRANSIT_ENABLED', True)
    hull = _Hull(COMMITTED)
    nav.navigate(hull)
    assert 'move_distance' not in hull.calls and 'move_forward' not in hull.calls


@pytest.mark.parametrize('tier', ['ESTIMATED_CROSSING', 'COMMIT_UNVERIFIED',
                                  'BLIND_TRANSIT', 'LOST'])
def test_the_scoreboard_carries_the_tier_and_only_an_estimate_admits(monkeypatch, tier):
    monkeypatch.setattr(sauvc_full.sauvc_navigation, 'navigate',
                        lambda m, log=None: nav.NavOutcome(tier))
    monkeypatch.setattr(sauvc_full, 'bump', lambda *a: None)       # who is let in, not how it flies
    hull = _Hull(CROSSED)
    hull.flare_order = lambda timeout: None
    sauvc_full.run(hull)
    msg, ok = hull.notes['navigation'][-1]
    assert tier in msg
    assert ok is (tier == 'ESTIMATED_CROSSING')
    assert ('task:target_acquisition' in hull.calls) is ok
    assert ('task:flares' in hull.calls) is ok
    assert 'confirmed' not in msg.replace('unconfirmed', '')
    assert hull.calls[-2:] == ['surface', 'disarm']


@pytest.mark.parametrize('claim', ['CROSSED', 'CONFIRMED', 'ALIGNED', '', None])
def test_a_tier_nothing_here_produces_is_refused(claim):
    """No name stronger than an estimate can be constructed by mistake."""
    with pytest.raises(ValueError):
        nav.NavOutcome(claim)


def test_every_failure_name_the_vision_verb_returns_is_accepted():
    """A name refused here would raise inside a run, mid-pool."""
    from arati_control.motion_vision import _CODE_NAME
    for name in set(_CODE_NAME.values()) - {'ALIGNED', 'ESTIMATED_CROSSING'}:
        nav.NavOutcome(name)
    nav.NavOutcome('FAILED')


@pytest.mark.parametrize('blind', [False])
def test_an_unknown_vision_name_is_recorded_failed_not_raised(monkeypatch, blind):
    monkeypatch.setattr(nav, 'SAUVC_BLIND_TRANSIT_ENABLED', blind)
    said = []
    out = nav.navigate(_Hull(_VisionResult('7')), said.append)
    assert out.tier == 'FAILED' and not out
    assert any("'7'" in s for s in said)
