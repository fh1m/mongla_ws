"""Guards for SAUVC Target Acquisition -- and for the one class we must never use.

The point of this file is the first test. `drum_red_pinger` is worth 50 against
30 for blue and 10 for any other red, which makes it the biggest single lever on
the SAUVC card and the most expensive thing to get wrong. It is identified
ACOUSTICALLY -- "Drum Pinger: RJE International Pinger Model No. ULB-362B/45 kHz"
-- and the rulebook describes no visual marking whatsoever. The class is
separable in simulator-rendered training data only because the retired
simulator painted a yellow emissive band on that drum. No hydrophone is fitted.

So a mission that steers on it does not score 50; it drops into a random 10-point
drum while the log says it found the pinger. That is a plausible number standing
in for an absent measurement, which is this repo's recurring defect, and it is
worth a guard that sweeps every SAUVC mission rather than a comment.

Nothing here proves the mission FLIES.
"""

import ast

import pytest
import yaml

import mission_ast as MA
from arati_planner.missions import competition_config as CFG

_NAME = 'sauvc_target_acquisition'


def _steered_classes(mission):
    """Every class string a mission actually steers on, from call arguments."""
    node = MA.tree(mission)
    consts = MA.module_consts(node)
    pool = MA.literal_pool(node)
    out = set()

    def _value(arg):
        # A variable argument could be any literal the module holds; with no
        # literals to draw from it stays unresolvable and the guard fails loudly.
        if isinstance(arg, ast.Name) and arg.id not in consts and pool \
                and not hasattr(MA.CFG, arg.id):
            return set(pool)
        return set(str(MA.resolve(arg, consts)).split(','))

    for call in MA.calls(node, 'set_classes'):
        out |= _value(call.args[0])
    for attr in ('align', 'move', 'through', 'touch', 'over'):
        for call in MA.calls(node, attr):
            if call.args:
                out |= _value(call.args[0])
    return out


# ── 1. the guard this file exists for ─────────────────────────────────────────

def test_no_sauvc_mission_steers_on_the_acoustic_pinger_drum():
    missions = MA.sauvc_mission_names()
    assert missions, 'the sweep found no SAUVC missions -- it would pass vacuously'
    offenders = {m for m in missions if 'drum_red_pinger' in _steered_classes(m)}
    assert not offenders, (
        f'{sorted(offenders)} steer on drum_red_pinger. The pinger is ACOUSTIC '
        '(45 kHz) and no hydrophone is fitted; the class is separable only '
        'because the retired simulator painted a yellow band on that drum. Steering on it '
        'drops into a 10-point drum while reporting 50.')


def test_the_geometry_table_still_records_why():
    """The finding must outlive this test file."""
    path = MA.SRC_ROOT / 'arati_vision' / 'config' / 'target_geometry.yaml'
    text = path.read_text()
    assert 'ULB-362B' in text, \
        'the acoustic-pinger finding was deleted from the geometry table'
    assert 'NO visual marking' in text, \
        'the no-visual-marking explanation was deleted from the geometry table'
    # And the entry itself must still exist and match plain red, since the two
    # drums are geometrically identical.
    data = yaml.safe_load(text)['sauvc']
    assert data['drum_red_pinger'] == data['drum_red']


# ── 2. the class we DO steer on has to exist ──────────────────────────────────

def test_the_targeted_drum_is_blue_and_is_in_the_shipped_model():
    steered = _steered_classes(_NAME)
    assert steered == {'drum_blue'}, \
        f'expected to steer only on drum_blue, got {sorted(steered)}'
    side = MA.sidecar(CFG.SAUVC_MODEL)
    if side is None:
        pytest.skip(f'{CFG.SAUVC_MODEL}.yaml sidecar is not on this host')
    names = set(yaml.safe_load(side.read_text())['names'].values())
    assert 'drum_blue' in names, f'drum_blue is not a class in {side}'


# ── 3. rulebook arithmetic ────────────────────────────────────────────────────

def test_the_hover_depth_cannot_ground_the_hull():
    """Bottom or wall contact is -5 per occurrence, the harshest penalty."""
    assert CFG.SAUVC_DRUM_HOVER_DEPTH_M < 0.0
    assert CFG.SAUVC_DRUM_HOVER_DEPTH_M >= CFG.SAUVC_MAX_DEPTH_M, (
        f'hover depth {CFG.SAUVC_DRUM_HOVER_DEPTH_M} is deeper than the SAUVC '
        f'floor guard {CFG.SAUVC_MAX_DEPTH_M}')
    # The drum is 0.30 m deep and stands on the floor, so its mouth is 0.30 m up.
    # Even at the shallow 1.2 m end the hull must stay above the mouth.
    mouth_depth = 1.2 - 0.30
    assert -CFG.SAUVC_DRUM_HOVER_DEPTH_M < mouth_depth, \
        'hover depth is below the drum mouth at the shallow end of the pool'


# ── 4. the shape ──────────────────────────────────────────────────────────────

def test_the_ball_is_never_dropped_blind():
    """Unlike the gate, an off-target release scores nothing and spends the ball.

    `fire()` must sit under a branch on the align result, not at statement level.
    """
    node = MA.tree(_NAME)
    fires = MA.calls(node, 'fire')
    assert fires, 'the mission never releases the ball'
    guarded = set()
    for branch in ast.walk(node):
        if isinstance(branch, ast.If):
            for f in MA.calls(branch, 'fire'):
                guarded.add(id(f))
    assert all(id(f) in guarded for f in fires), \
        'fire() is not gated on the alignment result -- that is a blind drop'


def test_the_mission_restores_the_forward_camera():
    node = MA.tree(_NAME)
    fn = MA.func(node, 'acquire')
    tries = [n for n in ast.walk(fn) if isinstance(n, ast.Try) and n.finalbody]
    assert tries, 'the downward switch is not wrapped in try/finally'

    def _restores(block):
        return any(
            isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)
            and c.func.attr == 'use_camera'
            and c.args and getattr(c.args[0], 'value', None) == 'forward'
            for stmt in block for c in ast.walk(stmt))

    assert any(_restores(t.finalbody) for t in tries), (
        'the forward camera is not restored in finally -- a later forward task '
        'would run against a live downward detector')


def test_the_mission_is_discoverable_by_the_runner():
    from arati_planner.missions import discover
    assert _NAME in discover()


# ── 2. the release: dropper present, drum still under us, outcome kept (#604) ──

from types import SimpleNamespace as _NS                                # noqa: E402

from arati_planner.missions import sauvc_target_acquisition as TA     # noqa: E402
from arati_planner.arati_dsl import FireOutcome                      # noqa: E402


class _Drum:
    def __init__(self, aligns, fire=None):
        self.calls, self.notes, self._aligns = [], [], list(aligns)
        self._fire = fire if fire is not None else FireOutcome(True, 3, 'ok')
        rec = self
        self.vision = _NS(align=lambda *a, **k: (rec.calls.append('align'),
                                                 rec._aligns.pop(0))[1],
                          over=lambda *a, **k: (rec.calls.append('over'), rec.found)[1])
        self.found = _NS(committed=True, reason='ESTIMATED_CROSSING')

    def travel(self):
        return None

    def around(self, name='', **k):
        return []

    def move_distance(self, target, speed_mps, timeout, target_name='surge'):
        self.calls.append((target_name, round(target, 2)))

    def note(self, name, msg, success=True):
        self.notes.append((name, msg, success))

    def fire(self, ch):
        self.calls.append('fire')
        return self._fire

    def camera_usable(self, *a, **k):
        return True

    def __getattr__(self, name):
        def _call(*a, **k):
            self.calls.append(name)
        return _call


def _acquire(monkeypatch, aligns, *, channel=3, fire=None):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', channel)
    d = _Drum(aligns, fire)
    TA.acquire(d)
    return d


@pytest.mark.parametrize('channel', [0, None, 17])
def test_no_dropper_assigned_skips_before_any_motion(monkeypatch, channel):
    d = _acquire(monkeypatch, [], channel=channel)
    assert 'set_depth' not in d.calls and 'fire' not in d.calls
    assert d.notes and not d.notes[-1][2] and 'dropper' in d.notes[-1][1]


def test_a_drum_lost_while_settling_holds_the_ball(monkeypatch):
    d = _acquire(monkeypatch, [True, False])
    assert 'fire' not in d.calls
    assert 'held' in d.notes[-1][1] and not d.notes[-1][2]


def test_a_refused_release_is_recorded_as_refused(monkeypatch):
    d = _acquire(monkeypatch, [True, True], fire=FireOutcome(False, 3, 'not a SWITCH'))
    assert 'refused' in d.notes[-1][1] and 'not a SWITCH' in d.notes[-1][1]
    assert d.calls.count('fire') == 1


def test_an_uncertain_release_is_never_retried_and_says_so(monkeypatch):
    d = _acquire(monkeypatch, [True, True], fire=FireOutcome(False, 3, 'no ACK', uncertain=True))
    assert d.calls.count('fire') == 1
    assert 'UNCERTAIN' in d.notes[-1][1]


def test_an_electrical_release_is_not_a_scored_drop(monkeypatch):
    d = _acquire(monkeypatch, [True, True])
    name, msg, ok = d.notes[-1]
    assert ok and 'released' in msg and 'not observed' in msg


# ── 3. finding it: the forward camera, for the row lies metres off the gate's line ──

def _legs(d):
    return [c for c in d.calls if isinstance(c, tuple)]


def test_a_drum_found_ahead_is_swum_over_before_the_downward_look(monkeypatch):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    d = _Drum([True, True])
    TA.acquire(d)
    assert [c for c in d.calls if c in ('over', 'align', 'fire')] == ['over', 'align', 'align', 'fire']
    assert not _legs(d), 'no blind leg after it was found'


@pytest.mark.parametrize('sees_ahead', [True, False])
def test_never_seen_ahead_it_still_goes_to_the_mat_and_looks_down(monkeypatch, sees_ahead):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    d = _Drum([True, True])
    d.found = _NS(committed=False, reason='TIMEOUT')
    d.camera_usable = lambda cam, **k: sees_ahead or cam == 'downward'
    TA.acquire(d)
    assert _legs(d) == [('surge', CFG.SAUVC_DRUM_AHEAD_M)]
    assert d.calls.index(_legs(d)[0]) < d.calls.index('align') and 'fire' in d.calls
    assert ('over' in d.calls) is sees_ahead
    assert 'not found ahead' in d.notes[0][1] and d.notes[0][2] is False


def test_a_surveyed_mat_is_swum_to_sideways_first(monkeypatch):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    monkeypatch.setattr(TA, 'SAUVC_DRUM_RIGHT_M', -3.0)
    d = _Drum([True, True])
    TA.acquire(d)
    assert _legs(d) == [('sway', -3.0)] and d.calls.index(('sway', -3.0)) < d.calls.index('over')


def test_the_search_ends_short_of_the_far_wall():
    """The figure's gate is 13 m from the far wall and the hull leaves it 1 m on. The search,
    the hops and the downward look together must stop before the wall: -5 a touch."""
    from arati_planner.vision_dsl import _VisionDSL
    far = 1.0 + CFG.SAUVC_DRUM_AHEAD_M + CFG.SAUVC_DRUM_SEARCH_M + _VisionDSL.HEADWAY_S * 0.2
    assert far + 0.35 < 13.0 - 1.0
