"""SAUVC combinator: sequencing, budget/task use, and the two silent traps.

Executed against a recorder that plays the DSL. Nothing here flies.
"""
import logging
import contextlib
from types import SimpleNamespace

import pytest

import mission_ast as MA
from arati_planner.missions import competition_config as CFG
from arati_control.motion_vision import ESTIMATED_CROSSING
from arati_interfaces.action import Move
from arati_planner.client import MoveFailed, TaskAbandoned
from arati_planner.missions import sauvc_full
from arati_planner.run_budget import RunBudget
from arati_planner.vision_dsl import VisionResult



class _Rec:
    def __init__(self, vision_ok=True, order=None, abandon=()):
        self.calls = []          # (name, args, kwargs)
        self.log = logging.getLogger('t')
        self.notes = {}
        self._order = order
        self._abandon = set(abandon)
        rec = self

        class _V:
            def align(self, *a, **k):
                rec.calls.append(('vision_align', a, k))
                return vision_ok

            def move(self, *a, **k):
                rec.calls.append(('vision_move', a, k))
                return vision_ok

            def over(self, *a, **k):
                rec.calls.append(('vision_over', a, k))
                return VisionResult(vision_ok, 'ESTIMATED_CROSSING' if vision_ok else 'TIMEOUT')

            def touch(self, *a, **k):
                rec.calls.append(('vision_touch', a, k))
                return VisionResult(vision_ok, *(('ESTIMATED_CROSSING', ESTIMATED_CROSSING) if vision_ok else ('TIMEOUT',)))

            def through(self, *a, **k):
                rec.calls.append(('vision_through', a, k))
                return VisionResult(vision_ok, 'ESTIMATED_CROSSING' if vision_ok else 'TIMEOUT')
        self.vision = _V()

    @property
    def sent(self):
        return [c[0] for c in self.calls]

    @contextlib.contextmanager
    def task(self, name, deadline_s=None):
        self.calls.append(('task:' + name, (), {}))
        if name in self._abandon:
            raise TaskAbandoned(name)
        yield

    def use_budget(self, total_s, reserve_s=45.0):
        self.calls.append(('use_budget', (total_s,), {'reserve_s': reserve_s}))
        return RunBudget(total_s, reserve_s=reserve_s)

    def worth_attempting(self, name, **_k):
        return SimpleNamespace(attempt=True, mode='full')

    def note(self, name, msg, success=True):
        self.notes.setdefault(name, []).append((msg, success))

    def flare_order(self, **_k):
        return self._order

    def travel(self):
        return None

    def around(self, name='', **k):
        return []                       # nothing on the map: every task searches

    def around_now(self):
        return {}

    def held_heading(self):
        self.calls.append(('held_heading', (), {}))
        return 0.0

    def __getattr__(self, name):
        def _call(*a, **k):
            self.calls.append((name, a, k))
            return True
        return _call


def _classes(rec):
    given = [c[1][0] for c in rec.calls if c[0] == 'set_classes']
    return [name for g in given for name in ([g] if isinstance(g, str) else g)]


def _run(**kw):
    d = _Rec(**kw)
    sauvc_full.run(d)
    return d


def test_mission_reset_runs_once_before_arm_never_at_depth():
    """Each chunk's run() starts with mission_reset, which re-zeroes the baro;
    the combinator must call navigate()/acquire(), not run()."""
    s = _run().sent
    assert s.count('mission_reset') == 1
    assert s.index('mission_reset') < s.index('arm')


def test_a_blind_or_failed_gate_is_recorded_unconfirmed():
    d = _run(vision_ok=False)
    msg, ok = d.notes['navigation'][-1]
    assert not ok and msg.startswith('unconfirmed')
    msg, ok = _run().notes['navigation'][-1]
    assert ok and msg.startswith('ESTIMATED_CROSSING')
    assert 'not independently verified' in msg


def _no_later_tasks(d):
    assert 'task:target_acquisition' not in d.sent
    assert 'task:flares' not in d.sent
    assert 'fire' not in d.sent


@pytest.mark.parametrize('kw', [{'vision_ok': False}, {'abandon': {'navigation'}}])
def test_unconfirmed_navigation_blocks_acquisition_and_enabled_flares(monkeypatch, kw):
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    d = _run(**kw)
    _no_later_tasks(d)
    assert d.sent[-2:] == ['surface', 'disarm']
    assert d.notes['navigation'][-1][1] is False


def test_a_reported_vision_pass_admits_acquisition_once():
    d = _run()
    assert d.sent.count('task:target_acquisition') == 1
    assert d.sent.index('task:navigation') < d.sent.index('task:target_acquisition')
    assert d.sent[-2:] == ['surface', 'disarm']


def test_navigation_deadline_inside_the_task_blocks_later_tasks(monkeypatch):
    d = _Rec()

    def expired(*_args):
        raise TaskAbandoned('navigation deadline during transit')

    monkeypatch.setattr(sauvc_full.sauvc_navigation, 'navigate', expired)
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    sauvc_full.run(d)
    _no_later_tasks(d)
    assert d.notes['navigation'][-1][1] is False
    assert d.sent[-2:] == ['surface', 'disarm']


def test_task_abandoned_after_a_reported_pass_does_not_authorize_later_tasks(monkeypatch):
    d = _Rec()

    @contextlib.contextmanager
    def late_abandon(name, deadline_s=None):
        d.calls.append(('task:' + name, (), {}))
        yield
        if name == 'navigation':
            raise TaskAbandoned('navigation deadline at task exit')

    d.task = late_abandon
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    sauvc_full.run(d)
    _no_later_tasks(d)
    assert d.notes['navigation'][-1][1] is False
    assert d.sent[-2:] == ['surface', 'disarm']


@pytest.mark.parametrize('failure', [
    MoveFailed('navigation cancelled', code=Move.Result.ABORTED),
    KeyboardInterrupt(),
    RuntimeError('navigation unavailable'),
])
def test_navigation_cancel_or_error_propagates_after_cleanup(monkeypatch, failure):
    d = _Rec()

    def interrupted(*_args):
        raise failure

    monkeypatch.setattr(sauvc_full.sauvc_navigation, 'navigate', interrupted)
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    with pytest.raises(type(failure)) as caught:
        sauvc_full.run(d)
    assert caught.value is failure
    _no_later_tasks(d)
    assert d.sent[-2:] == ['surface', 'disarm']


def test_failed_navigation_still_disarms_if_surface_raises():
    d = _Rec(vision_ok=False)

    def failed_surface():
        d.calls.append(('surface', (), {}))
        raise RuntimeError('surface failed')

    d.surface = failed_surface
    with pytest.raises(RuntimeError, match='surface failed'):
        sauvc_full.run(d)
    _no_later_tasks(d)
    assert d.sent[-2:] == ['surface', 'disarm']


def test_flares_follow_the_lora_order_else_bump_all(monkeypatch):
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    ordered = _run(order=('blue', 'red', 'yellow'))
    flare = [c for c in _classes(ordered) if c.startswith('flare_')]
    every = list(sauvc_full._FLARE_CLASS.values())          # looked round for once, before the first
    assert flare == every + ['flare_blue', 'flare_red', 'flare_yellow']
    default = _run(order=None)
    assert [c for c in _classes(default) if c.startswith('flare_')] == \
        every + ['flare_red', 'flare_yellow', 'flare_blue']
    assert any('no LoRa order' in m for m, _ in default.notes['flares'])


def test_flares_are_flown_by_default():
    assert sauvc_full.SAUVC_FLARES_ENABLED is True
    assert 'task:flares' in _run().sent


def test_flares_switched_off_say_so(monkeypatch):
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', False)
    d = _run()
    assert 'task:flares' not in d.sent
    assert any('skipped' in m for m, _ in d.notes['flares'])


def test_every_flare_class_exists_in_the_shipped_model():
    import yaml
    sidecar = MA.sidecar(CFG.SAUVC_MODEL)
    if sidecar is None:
        pytest.skip(f'{CFG.SAUVC_MODEL}.yaml sidecar is not on this host')
    names = set(yaml.safe_load(sidecar.read_text())['names'].values())
    assert set(sauvc_full._FLARE_CLASS.values()) <= names
    assert {c for c in sauvc_full.SAUVC_FLARE_DEFAULT_ORDER} <= set(sauvc_full._FLARE_CLASS)


def test_the_run_opens_with_the_budget_s_plan_on_the_scoreboard():
    """`RunBudget.plan()` had no caller but a word in a YAML comment. The run
    now notes, before arming, what the clock allows each task at its worst
    case, so a skip later in the run can be read against the plan."""
    d = _run()
    plans = {k: v for k, v in d.notes.items() if k.startswith('plan:')}
    assert list(plans) == ['plan:navigation', 'plan:flares', 'plan:target_acquisition'], plans
    assert all(ok for (_msg, ok), in plans.values())
    assert plans['plan:navigation'][0][0].startswith(('full', 'fallback', 'skip'))
    s = d.sent
    assert s.index('use_budget') < s.index('arm')


def test_the_plan_and_the_verdicts_ask_about_the_same_tasks(monkeypatch):
    """One table of points and worst cases: the verdict a task is asked for
    mid-run carries the same numbers the opening plan used."""
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    asked = {}
    d = _Rec()
    d.worth_attempting = lambda name, **k: (asked.__setitem__(name, k),
                                            SimpleNamespace(attempt=False, mode='skip'))[1]
    sauvc_full.run(d)
    for name, k in asked.items():
        assert (k['points'], k['worst_case_s']) == sauvc_full._TASKS[name]
    assert set(asked) == {'target_acquisition', 'flares'}
    assert 'plan:flares' in d.notes



# --------------------------------------------------------------------------- #
#  A flare: touched by a measured leg, never pushed at when it was lost (#607) #
# --------------------------------------------------------------------------- #

def _bump(res):
    d = _Rec()
    d.vision.touch = lambda *a, **k: (d.calls.append(('vision_touch', a, k)), res)[1]
    sauvc_full.bump(d, 'flare_yellow')
    return d


@pytest.mark.parametrize('reason', ['LOST', 'TIMEOUT', 'DRIFTED', 'NO_CAMERA', 'FAILED'])
def test_a_flare_not_reached_is_noted_and_nothing_moves_after(reason):
    d = _bump(VisionResult(ok=False, reason=reason))
    after = d.sent[d.sent.index('vision_touch') + 1:]
    assert not [v for v in after if v not in ('head', 'held_heading')], after
    msg, ok = d.notes['flare_yellow'][-1]
    assert not ok and reason in msg and 'not pushed' in msg


@pytest.mark.parametrize('ok', [True, False])
def test_the_hull_faces_down_the_lane_again_after_each_flare(monkeypatch, ok):
    order = []
    monkeypatch.setattr(sauvc_full, 'Ahead', lambda *a, **k: SimpleNamespace(
        face_on=lambda: order.append('faces the lane')))
    d = _Rec()
    d.vision.touch = lambda *a, **k: (order.append('touch'), VisionResult(ok, 'LOST'))[1]
    sauvc_full.bump(d, 'flare_yellow')
    assert order == ['touch', 'faces the lane']


def test_a_push_is_reported_as_contact_attempted_not_knocked_off():
    d = _bump(VisionResult(True, 'ESTIMATED_CROSSING', code=ESTIMATED_CROSSING))
    msg, _ok = d.notes['flare_yellow'][-1]
    assert 'contact attempted' in msg and 'not confirmed' in msg


def test_the_flares_are_met_under_their_tops_and_inside_the_finals_floor(monkeypatch):
    """From the drum's hover the camera passes over a pole and the bow with it."""
    from arati_planner.missions import competition_config as CFG
    from arati_planner.preflight import SHIELD_MARGIN_M
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    d = _run()
    names = d.sent
    dive = [k for k, c in enumerate(d.calls) if c[0] == 'set_depth'][-1]
    assert d.calls[dive][1] == (CFG.SAUVC_FLARE_DEPTH_M,)
    assert names.index('task:flares') < dive < names.index('vision_touch')
    half_hull_m = 0.171 / 2
    for floor_m in (1.9, 2.0):
        assert -CFG.SAUVC_FLARE_DEPTH_M + half_hull_m > floor_m - 0.8 + 0.05, 'under the top'
    assert -CFG.SAUVC_FLARE_DEPTH_M + SHIELD_MARGIN_M <= -CFG.SAUVC_MAX_DEPTH_M + 1e-9


# ── the order in the water, and metres counted from the gate ──

class _Travel:
    def __init__(self, forward=0.0, right=0.0):
        self.at, self.x_m, self.y_m, self.heading_deg = (forward, right), forward, right, 0.0

    def since(self, mark):
        return SimpleNamespace(forward_m=self.at[0] - mark.at[0], right_m=self.at[1] - mark.at[1])


def test_the_flares_come_before_the_drums_that_stand_behind_them(monkeypatch):
    monkeypatch.setattr(sauvc_full, 'SAUVC_FLARES_ENABLED', True)
    s = _run().sent
    assert s.index('task:navigation') < s.index('task:flares') < s.index('task:target_acquisition')
    assert list(sauvc_full._TASKS) == ['navigation', 'flares', 'target_acquisition']


def test_a_flare_is_not_looked_for_past_the_band(monkeypatch):
    asked = []
    monkeypatch.setattr(sauvc_full, 'Ahead', lambda arati, metres, look_deg: (
        asked.append(metres), SimpleNamespace(face_on=lambda: None))[1])
    d = _Rec(order=['red'])
    for swum in (0.0, 3.5, 6.0):
        d.travel = lambda swum=swum: _Travel(swum)
        sauvc_full._flares(d, None, _Travel())
    assert asked == [4.0, 1.5, -1.0], 'and a negative limit is no search at all'


def test_the_drum_search_counts_from_the_gate_not_from_the_last_flare(monkeypatch):
    from arati_planner.missions import sauvc_target_acquisition as TA
    asked, legs = [], []
    monkeypatch.setattr(TA, 'Ahead', lambda arati, metres: (
        asked.append(metres), SimpleNamespace(finish=lambda: None))[1])
    monkeypatch.setattr(TA, 'swim', lambda arati, metres, axis: legs.append((axis, metres)))
    monkeypatch.setattr(TA, 'SAUVC_DRUM_RIGHT_M', -2.0)
    d = _Rec()
    d.travel = lambda: _Travel(3.0, 0.5)
    TA._go_above(d, _Travel())
    assert asked == [TA.SAUVC_DRUM_AHEAD_M - 3.0] and legs == [('sway', -2.5)]
    d.travel = lambda: None             # no camera counts: the whole way, as before
    TA._go_above(d, None)
    assert asked[-1] == TA.SAUVC_DRUM_AHEAD_M and legs[-1] == ('sway', -2.0)


# ── the map of the run: gone to, not searched for ──

def _stands(name, ahead, right, number=1):
    from arati_planner.dsl_around import Stands
    return Stands(name, ahead, right, 0.1, 5.0, 40, '', number, ahead, right)


def test_a_flare_on_the_map_is_gone_to_and_marked(monkeypatch):
    legs, asked = [], []
    monkeypatch.setattr('arati_planner.swim.swim', lambda a, m, *r, **k: (legs.append(m), (0.0, False))[1])
    d = _Rec(order=['blue'])
    def around(name='', **_k):
        at = (9.49 - sum(legs), 0.0) if asked else (3.0, 9.0)      # turned to after the first look
        asked.append(name)
        return [_stands('flare_blue', *at, 7)._replace(x_m=3.0, y_m=9.0)] if name == 'flare_blue' else []
    d.around = around
    d.held_heading = lambda: 0.0
    d.vision.touch = lambda *a, **k: (d.calls.append(('vision_touch', a, k)),
                                      VisionResult(True, 'ESTIMATED_CROSSING', code=ESTIMATED_CROSSING))[1]
    d.mark = lambda thing, what: d.calls.append(('mark', (thing.number, what), {}))
    d.travel = _Travel
    sauvc_full._flares(d, None, _Travel())
    names = [c[0] for c in d.calls]
    assert 7.1 < sum(legs) < 7.6 and len(legs) < 5, '9.5 m off, two short of it'
    k = names.index('vision_touch')
    turn = [c for c in d.calls[:k] if c[0] == 'yaw_right'][-1]
    assert turn[1][0] == pytest.approx(71.6, abs=0.1)
    assert ('mark', (7, 'done'), {}) in d.calls[k:]


@pytest.mark.parametrize('ahead, right', [(12.0, 0.0), (3.0, 14.0), (-1.2, 0.8)])
def test_a_place_on_a_wall_or_behind_the_gate_is_not_gone_to(ahead, right):
    assert not sauvc_full.in_the_band(_Travel())(_stands('flare_red', ahead, right))
    assert sauvc_full.in_the_band(_Travel())(_stands('flare_red', 4.0, 9.0))


def test_a_look_round_covers_both_sides_and_ends_ahead():
    from arati_planner.swim import look_round
    held, stood = [0.0], []
    d = SimpleNamespace(held_heading=lambda: held[0] % 360.0, pause=lambda s: stood.append(held[0]),
                        yaw_right=lambda deg: held.__setitem__(0, held[0] + deg),
                        yaw_left=lambda deg: held.__setitem__(0, held[0] - deg))
    look_round(d, 80.0)
    assert held[0] == pytest.approx(0.0) and max(stood) + 29.0 >= 80.0 and min(stood) - 29.0 <= -80.0
    gaps = [b - a for a, b in zip(sorted([0.0, *stood]), sorted([0.0, *stood])[1:])]
    assert max(gaps) < 2 * 29.0, 'nothing falls between two looks'


class _Misses(_Rec):
    """Its first look at each colour of `blind` comes to nothing; the clock says what `left_s` leaves."""

    def __init__(self, blind=(), left_s=900.0, **kw):
        super().__init__(**kw)
        self.blind, self.touched, self.asked = list(blind), [], []
        self.budget, self.clock = None, 0.0
        self.budget = RunBudget(left_s, reserve_s=0.0, now=lambda: self.clock)
        self.budget.start()
        rec, was = self, self.vision.touch

        def touch(cls, **k):
            rec.touched.append(cls)
            good = was(cls, **k)
            if cls in rec.blind:
                rec.blind.remove(cls)
                return VisionResult(False, 'TIMEOUT')
            return good
        self.vision.touch = touch

    def worth_attempting(self, name, *, points, worst_case_s, keep_s=0.0, **_k):
        from arati_planner.run_budget import Task
        v = self.budget.verdict(Task(name, points, worst_case_s), keep_s=keep_s)
        self.asked.append((name, v.attempt))
        return v


def test_a_missed_flare_is_tried_again_before_the_next_one():
    """In order they are worth 60 more, so the second try cannot wait for the end."""
    d = _Misses(blind=['flare_yellow'], order=('red', 'yellow', 'blue'))
    sauvc_full._flares(d, None)
    assert d.touched == ['flare_red', 'flare_yellow', 'flare_yellow', 'flare_blue']


def test_a_flare_missed_twice_is_let_go():
    d = _Misses(blind=['flare_red', 'flare_red'], order=('red', 'yellow', 'blue'))
    sauvc_full._flares(d, None)
    assert d.touched == ['flare_red', 'flare_red', 'flare_yellow', 'flare_blue']


def test_a_second_try_never_takes_the_drums_time(monkeypatch):
    """Room for the flares and the drum, and not for one more flare."""
    from arati_planner.missions import sauvc_target_acquisition as TA
    left = CFG.SAUVC_FLARES_WORST_S + CFG.SAUVC_DRUM_WORST_S
    for channel, tries in ((3, 1), (None, 2)):      # and where no dropper is fitted, none is kept for it
        monkeypatch.setattr(TA, 'SAUVC_DROPPER_CHANNEL', channel)
        d = _Misses(blind=['flare_red'], left_s=left, order=('red', 'yellow', 'blue'))
        sauvc_full._flares(d, None)
        assert d.touched == ['flare_red'] * tries + ['flare_yellow', 'flare_blue'], channel
        assert ('flare_red again', tries == 2) in d.asked


def test_a_place_where_no_flare_was_is_not_gone_to_again(monkeypatch):
    from types import SimpleNamespace as N
    d, marked = _Misses(blind=['flare_red', 'flare_red'], order=('red',)), []
    place = N(number=4)
    monkeypatch.setattr(sauvc_full, 'go_near', lambda *a, **k: None if marked else place)
    d.mark = lambda thing, what: marked.append((thing.number, what))
    sauvc_full._flares(d, None)
    assert marked == [(4, 'tried')]
