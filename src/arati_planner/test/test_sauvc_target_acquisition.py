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


def _steered_classes(mission, asked=True):
    """Every class string a mission actually steers on, from call arguments; with `asked` also those the detector is asked for."""
    node = MA.tree(mission)
    consts = MA.module_consts(node)
    pool = MA.literal_pool(node)
    out = set()

    def _value(arg):
        if isinstance(arg, (ast.List, ast.Tuple)):
            return set().union(*(_value(a) for a in arg.elts))
        if isinstance(arg, ast.Starred):                    # `*SAUVC_KEEP_CLEAR`: the names in it
            return set(getattr(MA.CFG, arg.value.id))
        # A variable argument could be any literal the module holds; with no
        # literals to draw from it stays unresolvable and the guard fails loudly.
        # Or a class the detector was asked for: a mission steers on nothing else.
        if isinstance(arg, ast.Name) and arg.id not in consts and (pool or out) \
                and not hasattr(MA.CFG, arg.id):
            return set(pool) | out
        return set(str(MA.resolve(arg, consts)).split(','))

    for call in MA.calls(node, 'set_classes') if asked else ():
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
    steered = _steered_classes(_NAME, asked=False)
    assert steered == {'drum_blue'}, \
        f'expected to steer only on drum_blue, got {sorted(steered)}'
    assert _steered_classes(_NAME) == {'drum_blue', 'drum_red', 'drum_set'}, 'the others only show where the blue one is'
    side = MA.sidecar(CFG.SAUVC_MODEL)
    if side is None:
        pytest.skip(f'{CFG.SAUVC_MODEL}.yaml sidecar is not on this host')
    names = MA.emits(yaml.safe_load(side.read_text()))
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

from arati_planner.missions import sauvc_target_acquisition as TA     # noqa: E402
from arati_planner.arati_dsl import FireOutcome                      # noqa: E402
from sauvc_pool import Pool                                          # noqa: E402


def _acquire(monkeypatch, aligns, *, channel=3, fire=None, sees=1):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', channel)
    monkeypatch.setattr(TA, 'go_on', lambda a, metres: a.calls.append(('blind', metres)))
    monkeypatch.setattr(TA, 'swim', lambda a, metres, axis='surge': a.calls.append((axis, metres)))
    d, aligns = Pool({'drum_blue': sees}), list(aligns)
    d.align = lambda *a, **k: (d.calls.append(('align', a, k)), aligns.pop(0))[1]
    d.fire = lambda ch: (d.calls.append(('fire', (ch,), {})), FireOutcome(True, 3, 'ok') if fire is None else fire)[1]
    TA.acquire(d)
    return d


@pytest.mark.parametrize('channel', [0, None, 17])
def test_no_dropper_assigned_skips_before_any_motion(monkeypatch, channel):
    d = _acquire(monkeypatch, [], channel=channel)
    assert 'set_depth' not in d.sent and 'fire' not in d.sent
    assert d.notes and not d.notes[-1][2] and 'dropper' in d.notes[-1][1]


def test_the_ball_goes_the_moment_the_hull_stands_over_the_drum(monkeypatch):
    """Nothing between the two: a wait and a second look held it at 5 cm off the middle."""
    d = _acquire(monkeypatch, [True])
    assert d.sent[d.sent.index('align') + 1] == 'fire' and d.sent.count('align') == 1


def test_never_centred_it_is_held(monkeypatch):
    d = _acquire(monkeypatch, [False, False])
    assert 'fire' not in d.sent and 'ball held' in d.notes[-1][1]


def test_a_refused_release_is_recorded_as_refused(monkeypatch):
    d = _acquire(monkeypatch, [True], fire=FireOutcome(False, 3, 'not a SWITCH'))
    assert 'refused' in d.notes[-1][1] and 'not a SWITCH' in d.notes[-1][1]
    assert d.sent.count('fire') == 1


def test_an_uncertain_release_is_never_retried_and_says_so(monkeypatch):
    d = _acquire(monkeypatch, [True], fire=FireOutcome(False, 3, 'no ACK', uncertain=True))
    assert d.sent.count('fire') == 1
    assert 'UNCERTAIN' in d.notes[-1][1]


def test_an_electrical_release_is_not_a_scored_drop(monkeypatch):
    d = _acquire(monkeypatch, [True])
    name, msg, ok = d.notes[-1]
    assert ok and 'released' in msg and 'not observed' in msg


# ── 3. finding it: the forward camera, for the row lies metres off the gate's line ──

def test_a_drum_found_ahead_is_swum_over_before_the_downward_look(monkeypatch):
    d = _acquire(monkeypatch, [True])
    assert [c for c in d.sent if c in ('over', 'align', 'fire', 'blind')] == ['over', 'align', 'fire']


def test_never_seen_ahead_it_still_goes_to_the_mat_and_looks_down(monkeypatch):
    monkeypatch.setattr(TA, 'SAUVC_DRUM_RIGHT_M', -3.0)
    d = _acquire(monkeypatch, [True], sees=None)
    assert [c for c in d.calls if c[0] in ('sway', 'blind')] == [('sway', -3.0), ('blind', CFG.SAUVC_DRUM_AHEAD_M)]
    assert d.sent.index('blind') < d.sent.index('align') and 'over' not in d.sent
    assert 'not found ahead' in d.notes[0][1] and d.notes[0][2] is False


def test_it_looks_and_swims_along_the_course_and_not_the_way_the_last_flare_left_it(monkeypatch):
    """38 degrees off the course, 9 m to the right were 5.5 m ahead: into the wall."""
    from types import SimpleNamespace
    monkeypatch.setattr(TA, 'SAUVC_DRUM_RIGHT_M', -3.0)
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    monkeypatch.setattr(TA, 'gone_from', lambda _a, _g: (5.0, 0.0))
    d, bows = Pool({}), []
    d.heading, d.align = -38.0, lambda *a, **k: False
    look = d.search
    d.search = lambda *a, **k: (bows.append(('look', round(d.heading))), look(*a, **k))[1]
    monkeypatch.setattr(TA, 'swim', lambda a, m, axis='surge', *r: (bows.append((axis, round(d.heading))), (0.0, False))[1])
    monkeypatch.setattr(TA, 'go_on', lambda a, m: bows.append(('on', m, round(d.heading))))
    TA.acquire(d, gate=SimpleNamespace(heading_deg=0.0))
    assert bows[0] == ('look', 0) and ('sway', 0) in bows and ('on', CFG.SAUVC_DRUM_AHEAD_M - 5.0, 0) in bows


def test_the_red_drums_lead_to_the_blue_one_that_was_not_known_from_afar(monkeypatch):
    """The whole set on its mat is seen long before the colour of one of them can be read (the owner's plan)."""
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    monkeypatch.setattr(TA, 'go_on', lambda a, m: a.calls.append(('on', m)))
    d, where = Pool({'drum_blue': 4}), Pool.where           # not in the first three looks

    def stands(name, **_k):
        at = where(d, name)
        if name == 'drum_red':
            at.known, at.range_m, at.bearing_deg = True, 9.5, -20.0
        return at
    d.where, d.align = stands, lambda *a, **k: True
    TA.acquire(d)
    assert [c for c in d.calls if c[0] in ('yaw_left', 'on', 'over', 'fire')][:3] == [('yaw_left', (20.0,), {}), ('on', 6.0), ('over', ('drum_blue',), {})]
    assert d.sent.count('on') == 1 and 'fire' in d.sent, 'nearer to the red ones, and nothing blind after it'
    assert ('set_classes', (['drum_blue', 'drum_red'],), {}) in d.calls


@pytest.mark.parametrize('loaded', [True, False])
def test_with_no_drum_known_the_whole_set_is_looked_for_and_gone_to(monkeypatch, loaded):
    monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', 3)
    monkeypatch.setattr(TA, 'go_on', lambda a, m: a.calls.append(('on', m)))
    monkeypatch.setattr(TA, 'swim', lambda a, m, axis='surge', *r: (a.calls.append((axis, m)), (0.0, False))[1])
    d = Pool({'drum_blue': 4 if loaded else None, 'drum_set': 1})
    where, model = d.where, []

    def stands(name, **_k):
        at = where(name)
        if name == 'drum_set':
            at.known, at.range_m, at.bearing_deg = True, 11.5, 30.0
        return at

    def load(name, **k):
        if name == CFG.SAUVC_SET_MODEL and not loaded:
            raise RuntimeError('not in the registry')
        if not k.get('node'):
            model.append(name)
    d.where, d.align, d.set_model = stands, lambda *a, **k: True, load
    TA.acquire(d)
    if loaded:
        assert [c for c in d.calls if c[0] in ('yaw_right', 'on', 'over')][:3] == [('yaw_right', (30.0,), {}), ('on', 8.0), ('over', ('drum_blue',), {})]
        assert model[-1] == CFG.SAUVC_MODEL, 'the detector of the drums is back before one is looked for'
        assert model.count(CFG.SAUVC_SET_MODEL) == 1
    else:
        assert ('on', CFG.SAUVC_DRUM_AHEAD_M) in d.calls and CFG.SAUVC_SET_MODEL not in model      # as before


def test_with_the_blue_one_in_sight_no_red_one_is_gone_to(monkeypatch):
    d = _acquire(monkeypatch, [True])
    assert 'blind' not in d.sent and not d.did('yaw_left')
