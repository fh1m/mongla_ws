"""The SAUVC missions, step by step, in a pool that shows them everything, something or nothing."""
import pytest

from arati_planner.missions import competition_config as CFG
from arati_planner.missions import sauvc_full, sauvc_navigation, sauvc_qualification, sauvc_target_acquisition
from arati_planner.vision_dsl import VisionResult
from sauvc_pool import Pool

FLARES = {'flare_red': 1, 'flare_yellow': 1, 'flare_blue': 1}
ALL = {'final_gate': 1, 'qual_gate': 1, **FLARES}
RUNS = [sauvc_full.run, sauvc_navigation.run, sauvc_qualification.run]


@pytest.fixture(autouse=True)
def swum(monkeypatch):
    """What is swum on without seeing: `(mission, metres)`."""
    gone = []
    for m in (sauvc_full, sauvc_navigation, sauvc_qualification):
        monkeypatch.setattr(m, 'go_on', lambda _a, metres, m=m: gone.append((m.__name__.split('.')[-1], metres)))
    for m in (sauvc_navigation, sauvc_qualification):
        monkeypatch.setattr(m, 'hold_place', lambda a: a.calls.append(('hold_place', (), {})))
    return gone


@pytest.mark.parametrize('run', RUNS)
@pytest.mark.parametrize('sees', [ALL, {}])
@pytest.mark.parametrize('breaks', [None, 'arm', 'set_depth', 'pause', 'surface', 'set_classes'])
def test_it_always_ends_up_and_disarmed(run, sees, breaks):
    pool = Pool(sees, breaks=breaks)
    try:
        run(pool)
    except RuntimeError:
        assert breaks
    assert pool.sent[-1] == 'disarm' and pool.sent.count('surface') == 1
    assert pool.sent.count('mission_reset') == 1 and ('arm' not in pool.sent or pool.sent.index('mission_reset') < pool.sent.index('arm'))
    if 'arm' in pool.sent:
        assert pool.sent.index('countdown') < pool.sent.index('arm')          # the tether comes off before a thruster can turn


def test_the_whole_run_when_everything_is_there():
    pool = Pool(ALL)
    sauvc_full.run(pool)
    steps = [c[0] if c[0] != 'touch' else c[1][0] for c in pool.calls if c[0] in ('set_depth', 'through', 'touch', 'surface')]
    assert steps == ['set_depth', 'through', 'set_depth', 'flare_red', 'flare_yellow', 'flare_blue', 'surface']
    assert ('gate', 'passed', True) in pool.notes and all(ok for _, _, ok in pool.notes)


def test_all_three_flares_are_found_before_the_first_is_touched():
    pool = Pool({**ALL, 'flare_blue': 2})
    sauvc_full.run(pool)
    first = pool.sent.index('touch')
    assert {c[1][0] for c in pool.calls[:first] if c[0] == 'search'} >= set(FLARES) and pool.known >= set(FLARES)


def test_the_shore_says_the_order():
    pool = Pool(ALL, order=('blue', 'red', 'yellow'))
    sauvc_full.run(pool)
    assert [c[1][0] for c in pool.did('touch')] == ['flare_blue', 'flare_red', 'flare_yellow']


def test_a_flare_that_was_missed_is_gone_to_again_before_the_next_for_the_order():
    pool = Pool(ALL, misses={'flare_yellow': 1})
    sauvc_full.run(pool)
    assert [c[1][0] for c in pool.did('touch')] == ['flare_red', 'flare_yellow', 'flare_yellow', 'flare_blue']
    assert pool.notes[-1][0] == 'flare_blue' and pool.notes[-1][2]


def test_once_the_order_is_lost_the_others_go_first():
    pool = Pool(ALL, misses={'flare_red': 2, 'flare_yellow': 1})
    sauvc_full.run(pool)
    assert [c[1][0] for c in pool.did('touch')] == ['flare_red', 'flare_red', 'flare_yellow', 'flare_blue', 'flare_red', 'flare_yellow']


def test_a_flare_nobody_sees_costs_no_other(swum):
    pool = Pool({**ALL, 'flare_yellow': None})
    sauvc_full.run(pool)
    done = {n for n, _, ok in pool.notes if ok}
    assert done == {'gate', 'flare_red', 'flare_blue'} and swum == [('sauvc_full', 3), ('sauvc_full', 3)]


def test_flares_out_of_time_still_surface():
    pool = Pool(ALL, abandon={'flares'})
    sauvc_full.run(pool)
    assert 'touch' not in pool.sent and pool.sent[-2:] == ['surface', 'disarm']


def test_a_gate_is_looked_for_on_the_side_it_is_known_to_be(monkeypatch):
    monkeypatch.setattr(sauvc_navigation, 'SAUVC_GATE_SIDE', 'left')
    pool = Pool(ALL)
    sauvc_navigation.run(pool)
    assert [c[2]['how'] for c in pool.did('search')] == ['left']


def test_a_gate_never_seen_is_swum_through_blind_and_said_to_be(swum):
    pool = Pool({**FLARES})
    sauvc_full.run(pool)
    assert swum[0] == ('sauvc_navigation', sauvc_navigation.REACH_M)
    assert [ok for n, _, ok in pool.notes if n == 'gate'] == [False]
    assert len(pool.did('touch')) == 3                                       # it may well have gone through


def test_the_gate_is_met_square(monkeypatch):
    pool = Pool(ALL)
    look = pool.search

    def turned(name, **k):
        pool.heading += 50.0
        return look(name, **k)
    pool.search = turned
    sauvc_navigation.run(pool)
    before = pool.calls[:pool.sent.index('through')]
    assert ('yaw_left', (50.0,), {}) in before


def test_what_must_not_be_touched_is_known_before_anything_moves():
    pool = Pool(ALL)
    sauvc_navigation.run(pool)
    assert pool.clear is not None and set(pool.clear.widths) == set(CFG.SAUVC_KEEP_CLEAR)
    assert any('orange_flare' in c[1][0] for c in pool.did('set_classes'))


def test_qualification_goes_out_turns_clockwise_and_comes_back():
    pool = Pool({'qual_gate': 1})
    assert sauvc_qualification.run(pool) == 2
    assert [c for c in pool.sent if c in ('through', 'yaw_right')] == ['through', 'yaw_right', 'through']
    assert pool.did('yaw_right')[0][1] == (180,)


def test_qualification_without_a_gate_in_sight_goes_both_ways_and_claims_nothing(swum):
    pool = Pool({})
    assert sauvc_qualification.run(pool) == 0
    assert len(swum) == 2 and pool.did('yaw_right')


def test_no_setpoint_is_deeper_than_the_water_allows():
    for run, floor in ((sauvc_full.run, CFG.SAUVC_MAX_DEPTH_M), (sauvc_navigation.run, CFG.SAUVC_MAX_DEPTH_M),
                       (sauvc_qualification.run, CFG.SAUVC_QUAL_MAX_DEPTH_M)):
        pool = Pool(ALL)
        run(pool)
        assert all(floor <= c[1][0] < 0 for c in pool.did('set_depth'))


def test_the_drum_waits_for_a_dropper(monkeypatch):
    pool = Pool({**ALL, 'drum_blue': 1})
    sauvc_full.run(pool)
    assert 'fire' not in pool.sent and 'over' not in pool.sent
    monkeypatch.setattr(sauvc_target_acquisition, 'SAUVC_DROPPER_CHANNEL', 9)
    pool = Pool({**ALL, 'drum_blue': 1})
    pool.align = lambda *a, **k: True
    sauvc_full.run(pool)
    assert pool.sent.index('over') < pool.sent.index('fire') < pool.sent.index('surface')


def test_every_search_and_every_task_has_an_end():
    pool = Pool({})
    sauvc_full.run(pool)
    assert sum(c[2]['seconds'] for c in pool.did('search')) < CFG.SAUVC_RUN_BUDGET_S and pool.did('task') and pool.did('use_budget')


def _found_at(monkeypatch, places):
    """A pool whose gate is, look after look, `(range, bearing)` off; every leg is written down."""
    pool, legs, places = Pool(ALL), [], list(places)
    pool.known.add('final_gate')
    where = pool.where

    def stands(name, **k):
        at = where(name, **k)
        if name == 'final_gate':
            at.range_m, at.bearing_deg = places[0] if len(places) == 1 else places.pop(0)
        return at
    pool.where = stands
    monkeypatch.setattr(sauvc_navigation, 'swim', lambda _a, m, speed=0.4, axis='surge': (legs.append((axis, round(m, 1))), (0.0, False))[1])
    return pool, legs


def test_a_gate_found_from_the_side_is_got_in_front_of_first(monkeypatch):
    pool, legs = _found_at(monkeypatch, [(5.0, -70.0), (5.0, -70.0), (3.6, 10.0)])         # asked for the map's place first
    sauvc_navigation.run(pool)
    assert legs == [('surge', -1.3), ('sway', -4.7)] and pool.sent.count('through') == 1
    assert pool.sent.index('through') > len(pool.sent) - 6 and ('gate', 'passed', True) in pool.notes


def test_a_gate_ahead_is_gone_through_from_where_it_was_found(monkeypatch):
    pool, legs = _found_at(monkeypatch, [(9.0, 28.0)])
    sauvc_navigation.run(pool)
    assert legs == [] and pool.sent.count('through') == 1


@pytest.mark.parametrize('sure_m, seen, goes', [(0.3, True, True), (0.3, False, True), (1.5, False, False)])
def test_a_surveyed_gate_is_gone_to_by_the_map_and_said_to_be_seen_only_when_it_was(sure_m, seen, goes):
    """In murky water it came into sight too late to be gone through, and nothing else counts without it (simulated, 2026-12-26)."""
    pool = Pool({})
    where, through = pool.where, pool.through

    def told(name, **k):
        at = where(name, **k)
        if name == 'final_gate' and not at.known:
            at.told, at.sure_m, at.range_m, at.bearing_deg = True, sure_m, 11.0, 12.0
        return at

    def swims(name, **k):
        if seen:
            pool.known.add(name)
        pool.calls.append(('through', (name,), k))
        return VisionResult(True, 'ESTIMATED_CROSSING')
    pool.where, pool.through = told, swims if goes else through
    sauvc_navigation.run(pool)
    assert ('through' in pool.sent, 'search' in pool.sent) == (goes, not goes)
    assert [ok for n, _, ok in pool.notes if n == 'gate'] == [seen and goes]


@pytest.mark.parametrize('told, sure_m, misses, does', [
    (False, 0.3, 0, []), (True, 1.5, 0, []),                                        # not on the map, or put there by hand: no way for it
    (True, 0.3, 0, ['over']), (True, 0.3, 1, ['over', ('yaw_left', 40.0), ('on', 3.8)])])
def test_the_square_is_gone_to_by_the_map_to_its_end(monkeypatch, told, sure_m, misses, does):
    """The board gave it up 3.8 m short, as nothing sees it: coming up there is worth nothing, the rest of the way 20 points."""
    pool = Pool(ALL, misses={'surfacing_square': misses})
    where = pool.where

    def stands(name, **k):
        at = where(name, **k)
        if name == 'surfacing_square':
            pool.known.add(name) if told else None           # so that the pool's `over` finds it
            at.told, at.sure_m, at.range_m, at.bearing_deg = told, sure_m, 3.8, -40.0
        return at
    pool.where = stands
    monkeypatch.setattr(sauvc_full, 'go_on', lambda _a, m: pool.calls.append(('on', (m,), {})))
    sauvc_full.to_the_square(pool)
    assert [c[0] if c[0] == 'over' else (c[0], round(c[1][0], 1)) for c in pool.calls if c[0] in ('over', 'yaw_left', 'yaw_right', 'on')] == does
    assert [ok for n, _, ok in pool.notes if n == 'surfacing_square'] == [True] * bool(does)
