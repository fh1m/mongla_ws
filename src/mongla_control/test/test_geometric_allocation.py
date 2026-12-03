"""The geometric allocator, against the hull it claims to describe.

These are TRUTH tests. The matrix is not compared against another matrix we
wrote; each case asserts something physical about a vehicle whose seven
thruster hubs were read off Mongla.step on 2026-12-03 -- that pushing two
tunnels together makes no yaw, that pushing them apart makes yaw with the
measured lever arms, that the roll pair makes roll, and that a geometry with
its thrusters dead says what it can no longer do.

Units are signed fractions of one thruster's output, never newtons. There is
no `k_n_per_rpm2` in this tree and the CAD has no material, so nothing here
converts to force or predicts motion.
"""
import json
import math
from pathlib import Path

import pytest

from mongla_control.geometric_allocation import (
    AXES, B, THRUSTERS, UNACTUATED, GeometricAllocator, build_b)

IDX = {name: i for i, name in enumerate(AXES)}
COL = {t[0]: j for j, t in enumerate(THRUSTERS)}
CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'hull_geometry.yaml'


@pytest.fixture()
def alloc():
    return GeometricAllocator()


# ── the constant must not drift from the CAD it mirrors ─────────────────────

def test_the_mirrored_geometry_matches_the_yaml_it_came_from():
    """`mongla_control` depends on pyserial and nothing else, so the yaml is
    not parsed at runtime and the geometry lives as a module constant. That is
    one truth in two copies -- the same risk `MIXER` carries against
    `mixer.cpp`, handled the same way: by comparing them rather than trusting."""
    yaml = pytest.importorskip('yaml')
    spec = yaml.safe_load(CONFIG.read_text())['thrusters']
    assert len(spec) == len(THRUSTERS) == 7, 'thruster COUNT drifted from the CAD'
    for entry, (name, pos, axis) in zip(spec, THRUSTERS):
        assert entry['name'] == name
        assert entry['position_m'] == pytest.approx(list(pos), abs=1e-9)
        assert [float(v) for v in entry['axis']] == pytest.approx(list(axis))


def test_the_seven_agree_with_the_independent_reading_of_the_same_step():
    """PR #534 read the same file (same sha256) by another route: action lines
    through a datum 1 mm further along z. Moved to that datum, every column
    here must be one of its columns. Hubs read off the wrong part, an axis
    swapped, or a sign flipped in transcription all fail this."""
    yaml = pytest.importorskip('yaml')
    data = json.loads((Path(__file__).parent / 'data/final7_geometry.json').read_text())
    ours = yaml.safe_load(CONFIG.read_text())['frame']['origin_in_step_mm']
    shift = [(a - b) / 1000.0 for a, b in zip(ours, data['datum_origin_mm'])]
    moved = tuple((n, tuple(p + s for p, s in zip(pos, shift)), ax)
                  for n, pos, ax in THRUSTERS)
    b = build_b(moved)
    theirs = [list(col) for col in zip(*data['B_cad_SI'])]
    assert data['input_sha256'] in CONFIG.read_text()
    for j, (name, _, _) in enumerate(THRUSTERS):
        col = [b[i][j] for i in range(6)]
        best = min(max(abs(x - y) for x, y in zip(col, t)) for t in theirs)
        assert best < 1e-5, f'{name} matches no independently read action line'


def test_the_moment_reference_is_the_yaml_s_centre_of_mass_or_the_origin():
    """Issue #9: every arm is referenced to a point, and the right point is the
    CoM. While the yaml says it is unknown the reference stays at the
    construction origin; once it is measured, the constant must follow it."""
    from mongla_control.geometric_allocation import REFERENCE_M
    yaml = pytest.importorskip('yaml')
    com = yaml.safe_load(CONFIG.read_text())['unknown']['centre_of_mass_m']
    expected = (0.0, 0.0, 0.0) if com is None else tuple(com)
    assert REFERENCE_M == pytest.approx(expected, abs=1e-9)


def test_a_com_below_the_thrust_lines_ties_roll_to_sway():
    """What setting the CoM will change, pinned before anyone sets it: with the
    CoM h below the origin (-y), every thruster's roll entry changes by -h times
    its sway entry, so pure sway rolls the hull. The sign is this CAD frame's;
    the proportionality is the physics."""
    h = 0.011
    base = build_b()
    b = build_b(reference=(0.0, -h, 0.0))
    for j in range(len(THRUSTERS)):
        assert b[IDX['roll']][j] - base[IDX['roll']][j] == pytest.approx(
            -h * b[IDX['sway']][j], abs=1e-12)


# ── what the geometry says about the vehicle ────────────────────────────────

def test_every_axis_is_actuated_and_that_is_derived_not_declared():
    """The roll pair is what changed: the five-thruster hull could not roll.
    Computed from the positions, so a thruster that moves or dies changes
    this list instead of leaving it lying."""
    assert UNACTUATED == ()
    assert GeometricAllocator().rank == 6
    assert GeometricAllocator().nullity == 1     # four verticals, three rows


def test_the_yaw_lever_arms_are_the_measured_ones():
    """0.1774 m fore and 0.1757 m aft, read off the CAD -- not a sign, and not
    symmetric. This is the number a +-1 mixer throws away."""
    assert B[IDX['yaw']][COL['lateral_a']] == pytest.approx(0.177358, abs=1e-9)
    assert B[IDX['yaw']][COL['lateral_b']] == pytest.approx(-0.175699, abs=1e-9)


def test_the_pitch_lever_arms_are_the_measured_ones():
    assert B[IDX['pitch']][COL['vertical_a']] == pytest.approx(-0.2585, abs=1e-9)
    assert B[IDX['pitch']][COL['vertical_b']] == pytest.approx(0.2605, abs=1e-9)


def test_the_roll_lever_arms_are_the_measured_ones():
    assert B[IDX['roll']][COL['roll_a']] == pytest.approx(-0.115941, abs=1e-9)
    assert B[IDX['roll']][COL['roll_b']] == pytest.approx(0.115571, abs=1e-9)


def test_the_axial_thrust_line_is_the_prop_hub_on_the_hull_axis():
    """Issue #9: a motor's box is not its thrust line. The axial hub sits on
    the hull axis, so it makes no moment at all -- pure surge."""
    j = COL['axial']
    assert [B[i][j] for i in range(6)] == pytest.approx([0, 0, 1, 0, 0, 0], abs=1e-12)


# ── the physics, stated as behaviour ────────────────────────────────────────

def test_two_lateral_tunnels_together_make_sway_and_no_yaw(alloc):
    """Their arms differ by 1.659 mm, so EQUAL thrusts would yaw the hull; the
    solver splits them in the ratio of the arms and the yaw cancels exactly."""
    got = alloc.allocate(sway=0.5)

    assert got.achieved[IDX['sway']] == pytest.approx(0.5, abs=1e-9)
    assert got.achieved[IDX['yaw']] == pytest.approx(0.0, abs=1e-9)
    a, b = got.thrusts[COL['lateral_a']], got.thrusts[COL['lateral_b']]
    assert a * 0.177358 == pytest.approx(b * 0.175699, abs=1e-9)
    assert a != pytest.approx(b, abs=1e-4), 'the asymmetry must be in the solve'


def test_the_lateral_pair_s_drop_is_trimmed_by_the_roll_pair(alloc):
    """The lateral tunnels sit 1.061 mm below the hull axis, so sway rolls the
    hull a little. Asked for sway with roll = 0, the roll pair cancels it --
    a correction a +-1 mixer has no way to know it needs."""
    got = alloc.allocate(sway=0.5)

    uncorrected = sum(B[IDX['roll']][COL[n]] * got.thrusts[COL[n]]
                      for n in ('lateral_a', 'lateral_b'))
    assert uncorrected == pytest.approx(0.001061 * 0.5, abs=1e-9)
    assert got.achieved[IDX['roll']] == pytest.approx(0.0, abs=1e-12)
    assert got.thrusts[COL['roll_a']] == pytest.approx(-got.thrusts[COL['roll_b']], rel=0.01)
    assert abs(got.thrusts[COL['roll_a']]) > 1e-3


def test_two_lateral_tunnels_opposed_make_yaw_and_no_sway(alloc):
    got = alloc.allocate(yaw=0.05)

    assert got.achieved[IDX['yaw']] == pytest.approx(0.05, abs=1e-9)
    assert got.achieved[IDX['sway']] == pytest.approx(0.0, abs=1e-9)
    assert got.thrusts[COL['lateral_a']] * got.thrusts[COL['lateral_b']] < 0


def test_roll_comes_from_the_roll_pair(alloc):
    got = alloc.allocate(roll=0.05)

    assert got.achieved[IDX['roll']] == pytest.approx(0.05, abs=1e-9)
    assert got.thrusts[COL['roll_a']] < 0 < got.thrusts[COL['roll_b']]
    for n in ('lateral_a', 'lateral_b', 'axial'):
        assert got.thrusts[COL[n]] == pytest.approx(0.0, abs=1e-9)


def test_heave_uses_all_four_vertical_thrusters_and_nothing_else(alloc):
    got = alloc.allocate(heave=0.4)

    for n in ('lateral_a', 'lateral_b', 'axial'):
        assert got.thrusts[COL[n]] == pytest.approx(0.0, abs=1e-9)
    for n in ('vertical_a', 'vertical_b', 'roll_a', 'roll_b'):
        assert got.thrusts[COL[n]] > 0.05
    assert got.achieved[IDX['heave']] == pytest.approx(0.4, abs=1e-9)


def test_surge_comes_from_the_axial_unit(alloc):
    """It is the ONLY source of forward thrust on this hull."""
    got = alloc.allocate(surge=0.6)

    assert got.thrusts[COL['axial']] == pytest.approx(0.6, abs=1e-9)
    assert got.achieved[IDX['surge']] == pytest.approx(0.6, abs=1e-9)
    for n in THRUSTERS:
        if n[0] != 'axial':
            assert got.thrusts[COL[n[0]]] == pytest.approx(0.0, abs=1e-9)


def _offset_axial(y_m):
    """The hull with its axial unit moved off the axis -- the case a re-mounted
    motor, or a CoM that turns out not to sit on the thrust line, would create."""
    moved = list(THRUSTERS)
    j = COL['axial']
    name, pos, axis = moved[j]
    moved[j] = (name, (pos[0], y_m, pos[2]), axis)
    return GeometricAllocator(thrusters=tuple(moved))


def test_the_vertical_pair_TRIMS_OUT_an_off_axis_thruster():
    """The capability a +-1 mixer cannot have, on a CONSTRUCTED 8.1 mm offset
    (the figure an A2212's bracket once put into the matrix, issue #9).

    0.6 of surge alone would make a pitch of +0.00486. Asked for surge with
    pitch = 0, the solver fires the vertical pair and cancels it EXACTLY. A +-1
    mixer carries no moment arms, so it cannot know a thruster pitches the
    hull at all: the vehicle would nose over whenever it accelerated."""
    alloc = _offset_axial(0.0081)
    got = alloc.allocate(surge=0.6)

    uncorrected = alloc.b[IDX['pitch']][COL['axial']] * 0.6
    assert uncorrected == pytest.approx(0.00486, abs=1e-5)

    assert got.achieved[IDX['pitch']] == pytest.approx(0.0, abs=1e-12)
    va, vb = got.thrusts[COL['vertical_a']], got.thrusts[COL['vertical_b']]
    assert va * vb < 0
    assert abs(va) > 1e-4, 'the verticals must actually work here'


def test_letting_pitch_float_is_not_the_same_as_demanding_zero():
    """The trim above is not a side effect -- it happens because pitch=0 was
    REQUESTED. This pins that the solver is answering the whole wrench, not
    patching one axis."""
    alloc = _offset_axial(0.0081)
    demanded = alloc.allocate(surge=0.6, pitch=0.0)
    tilted = alloc.allocate(surge=0.6, pitch=0.05)

    j = COL['vertical_a']
    assert demanded.achieved[IDX['pitch']] == pytest.approx(0.0, abs=1e-12)
    assert tilted.achieved[IDX['pitch']] == pytest.approx(0.05, abs=1e-9)
    assert tilted.thrusts[j] != pytest.approx(demanded.thrusts[j], abs=1e-6)


# ── refusal, which is the point ─────────────────────────────────────────────

NO_YAW = ('lateral_a', 'lateral_b')


def test_a_demand_on_a_dead_axis_is_REFUSED_not_quietly_dropped():
    """The failure this guards. Rounding an impossible request to zero lets a
    controller integrate against an axis with no actuator behind it, forever.
    With both lateral tunnels dead, yaw has nothing behind it."""
    got = GeometricAllocator(disabled=NO_YAW).allocate(yaw=0.5)

    assert 'yaw' in got.refused
    assert got.residual[IDX['yaw']] == pytest.approx(0.5, abs=1e-9)
    assert all(t == pytest.approx(0.0, abs=1e-9) for t in got.thrusts)


def test_a_refused_demand_does_not_corrupt_the_achievable_axes():
    """Asking for something impossible must not degrade what IS possible."""
    a = GeometricAllocator(disabled=NO_YAW)
    clean = a.allocate(surge=0.3, roll=0.04)
    dirty = a.allocate(surge=0.3, roll=0.04, yaw=0.9)

    assert dirty.thrusts == pytest.approx(clean.thrusts, abs=1e-9)
    assert 'yaw' in dirty.refused


def test_nothing_asked_of_a_live_axis_is_refused(alloc):
    assert alloc.allocate(surge=0.2, heave=0.2, roll=0.1, yaw=0.1).refused == ()


def test_without_the_roll_pair_roll_is_only_a_by_product_of_sway():
    """Honest about a coupling a list cannot show. The lateral pair's 1 mm drop
    keeps roll formally in the span, so it is not refused -- but it can only
    come with 940 times as much sway, and the least-squares fit leaves the
    demand in `span_residual` instead of rolling the hull by strafing."""
    a = GeometricAllocator(disabled=('roll_a', 'roll_b'))
    got = a.allocate(roll=0.01)

    assert a.rank == 5
    assert 'roll' not in a.unactuated
    assert got.span_residual[IDX['roll']] == pytest.approx(0.01, rel=1e-4)


# ── a dead thruster is a limit, not a rewrite ───────────────────────────────

def test_killing_a_lateral_tunnel_costs_yaw_but_keeps_the_vehicle_flying(alloc):
    """The single strongest argument for allocating over geometry: a +-1
    mixer cannot express a dead thruster AT ALL. Here it is one call, and the
    remaining six re-solve."""
    alloc.disable('lateral_a')

    got = alloc.allocate(surge=0.5, heave=0.3)

    assert got.achieved[IDX['surge']] == pytest.approx(0.5, abs=1e-9)
    assert got.achieved[IDX['heave']] == pytest.approx(0.3, abs=1e-9)
    assert got.thrusts[COL['lateral_a']] == 0.0
    assert got.disabled == ('lateral_a',)


def test_re_enabling_restores_exactly_the_healthy_solution(alloc):
    """A thruster brought back must leave no trace of its outage: the same
    factorization, rank and outputs as an allocator that never lost it (#495
    names disable and re-enable; a cached pseudo-inverse from the degraded
    geometry would keep steering around a thruster that works again)."""
    demand = dict(surge=0.3, sway=0.2, heave=-0.1, roll=0.02, pitch=0.01, yaw=0.03)
    healthy = GeometricAllocator().allocate(**demand)
    alloc.disable('roll_a', 'lateral_b')
    degraded = alloc.allocate(**demand)
    assert degraded.thrusts != healthy.thrusts
    got = alloc.enable_all().allocate(**demand)
    assert got.thrusts == healthy.thrusts
    assert got.achieved == healthy.achieved
    assert got.disabled == () and got.refused == healthy.refused


def test_killing_a_lateral_tunnel_makes_sway_and_yaw_inseparable(alloc):
    """With one lateral tunnel left, sway and yaw share a single actuator: you
    cannot have one without the other. The allocator must SHOW that rather than
    pretending it delivered both."""
    alloc.disable('lateral_a')

    got = alloc.allocate(sway=0.4, yaw=0.0)

    assert abs(got.achieved[IDX['yaw']]) > 1e-3, (
        'a single lateral tunnel must induce yaw')


def test_killing_both_lateral_tunnels_makes_yaw_and_sway_unactuated(alloc):
    """`unactuated` is recomputed from the LIVE geometry, so a fault grows the
    list. That is what makes it useful as a health signal."""
    alloc.disable(*NO_YAW)

    assert set(alloc.unactuated) == {'yaw', 'sway'}
    assert 'yaw' in alloc.allocate(yaw=0.1).refused


def test_disabling_an_unknown_thruster_raises(alloc):
    with pytest.raises(KeyError):
        alloc.disable('nonexistent')


def test_every_thruster_dead_produces_nothing_and_says_so(alloc):
    alloc.disable(*[t[0] for t in THRUSTERS])

    got = alloc.allocate(surge=1.0)

    assert all(t == 0.0 for t in got.thrusts)
    assert got.residual[IDX['surge']] == pytest.approx(1.0)


# ── saturation preserves direction ──────────────────────────────────────────

def test_an_over_large_demand_is_scaled_not_clipped(alloc):
    """A clipped mix points somewhere nobody asked for. Uniform scale-down
    keeps the wrench's direction and loses only magnitude -- the same choice
    the firmware makes per group."""
    got = alloc.allocate(heave=4.0)

    assert got.saturated
    assert max(abs(t) for t in got.thrusts) == pytest.approx(1.0, abs=1e-9)
    assert got.achieved[IDX['heave']] > 0


def test_uniform_scaling_keeps_the_ratio_between_axes(alloc):
    """This is a property of the scaling fallback, not of the allocator.

    It held for every saturating demand until saturation handling was added,
    and the test was written as if it were universal. It is not: the priority
    fit deliberately gives up direction-preservation to rank the axes, and this
    test failed the moment the default changed -- correctly. The contract is
    per-mode, so the test is now per-mode."""
    small = alloc.allocate(surge=0.2, heave=0.1, prioritise=False)
    huge = alloc.allocate(surge=4.0, heave=2.0, prioritise=False)

    r_small = small.achieved[IDX['surge']] / small.achieved[IDX['heave']]
    r_huge = huge.achieved[IDX['surge']] / huge.achieved[IDX['heave']]
    assert r_huge == pytest.approx(r_small, rel=1e-6)


def test_priority_does_NOT_preserve_direction_and_that_is_the_point(alloc):
    """The trade it makes, stated as a test so it cannot be mistaken for a bug.
    The priority fit bends the wrench's direction so the higher-ranked axis is
    delivered whole; uniform scaling keeps the direction and shorts both."""
    want = {'surge': 4.0, 'heave': 2.0}
    scaled = alloc.allocate(**want, prioritise=False)
    ranked = alloc.allocate(**want)

    r_scaled = scaled.achieved[IDX['surge']] / scaled.achieved[IDX['heave']]
    r_ranked = ranked.achieved[IDX['surge']] / ranked.achieved[IDX['heave']]
    assert r_ranked != pytest.approx(r_scaled, rel=1e-3)
    assert ranked.achieved[IDX['heave']] > scaled.achieved[IDX['heave']]


def test_a_feasible_demand_is_not_reported_saturated(alloc):
    assert not alloc.allocate(surge=0.3).saturated


# ── the quantitative claim about the +-1 mixer ──────────────────────────────

def test_the_geometric_columns_are_unit_vectors_not_signs():
    """The whole argument for this module. A +-1 entry used as a force sum
    overstates a 45-degree contribution by 1/cos(45) = 1.414; every force column
    here has unit norm by construction, so there is nothing to overstate."""
    for j in range(len(THRUSTERS)):
        norm = math.sqrt(sum(B[i][j] ** 2 for i in range(3)))
        assert norm == pytest.approx(1.0, abs=1e-9)

    assert 1.0 / math.cos(math.radians(45)) == pytest.approx(1.4142, abs=1e-4)


def test_build_b_is_a_pure_function_of_the_geometry():
    """Position and axis in, matrix out -- so a CAD change is a data change."""
    moved = (('only', (0.0, 0.0, 0.5), (1.0, 0.0, 0.0)),)

    b = build_b(moved)

    assert b[IDX['sway']][0] == pytest.approx(1.0)
    assert b[IDX['yaw']][0] == pytest.approx(0.5)    # r x axis, arm 0.5 m


# ── priority: who comes up short when the thrusters run out (#44) ─────────

def test_the_ladder_is_the_boards_ladder_renamed():
    """One law, two vocabularies. The order is `allocation.py`'s; this module
    restates it only because the bench loads it without the package. If either
    table moves alone, this fails."""
    from mongla_control import allocation
    from mongla_control.geometric_allocation import (
        BOARD_AXIS, HORIZONTAL_PRIORITY, VERTICAL_PRIORITY)
    assert tuple(BOARD_AXIS[a] for a in HORIZONTAL_PRIORITY) == allocation.HORIZONTAL_PRIORITY
    assert tuple(BOARD_AXIS[a] for a in VERTICAL_PRIORITY) == allocation.VERTICAL_PRIORITY


def test_an_unactuated_axis_holds_no_rank():
    """Issue #9: roll heads the vertical ladder. With the roll pair live it
    ranks second; with it dead it is dropped before ranking, so pitch moves up
    instead of sitting behind a rank nothing can fill."""
    from mongla_control.geometric_allocation import priority_order
    assert priority_order() == ('yaw', 'roll', 'sway', 'pitch', 'surge', 'heave')
    assert priority_order(('roll',)) == ('yaw', 'pitch', 'sway', 'heave', 'surge')


L_FORE, L_AFT = 0.177358, 0.175699


@pytest.mark.parametrize('sway,yaw', [(1.5, 0.10), (1.5, 0.15), (1.9, 0.20)])
def test_yaw_is_delivered_whole_and_sway_gets_what_is_left(alloc, sway, yaw):
    """The falsifier from #44, and the closed form it must equal.

    The lateral pair is a 2x2 block. With yaw held exactly, sway grows until
    the fore tunnel reaches its limit, and the aft one is then fixed by the yaw
    balance: sway = 1 + (L_fore - yaw) / L_aft, the arms being unequal. Total-error least squares delivered 88 %,
    60 % and 11 % of these yaws -- the last worse than the uniform scale it was
    written to beat -- because a unit of yaw error weighs 1/33 of a unit of
    sway error in mixed units."""
    got = alloc.allocate(sway=sway, yaw=yaw)

    assert got.achieved[IDX['yaw']] == pytest.approx(yaw, abs=1e-9)
    assert got.achieved[IDX['sway']] == pytest.approx(1.0 + (L_FORE - yaw) / L_AFT, abs=1e-9)


def test_pitch_is_delivered_whole_before_heave(alloc):
    """The vertical half: attitude before throttle. Least squares gave up 29 %
    of this pitch to keep heave."""
    got = alloc.allocate(heave=2.5, pitch=0.50)

    assert got.achieved[IDX['pitch']] == pytest.approx(0.50, abs=1e-9)
    assert got.achieved[IDX['heave']] < 2.5


def test_a_saturating_surge_no_longer_steals_heave_authority(alloc):
    """The failure the firmware's own comment describes, one layer up. Its
    mixer note records that a global scale meant "a hard forward burst silently
    cost a third of the vehicle's roll/pitch authority, in the manoeuvre where
    you want it most". Heave outranks surge, so it stays whole."""
    want = {'surge': 1.4, 'heave': 0.9}
    scaled = alloc.allocate(**want, prioritise=False)
    ranked = alloc.allocate(**want)

    assert scaled.achieved[IDX['heave']] < 0.7        # authority thrown away
    assert ranked.achieved[IDX['heave']] == pytest.approx(0.9, abs=1e-6)
    assert 'axial' in ranked.clamped


HULLS = [(), ('lateral_b',), ('vertical_a',), ('roll_a', 'roll_b'),
         ('lateral_b', 'vertical_a', 'vertical_b')]


@pytest.mark.parametrize('disabled', HULLS)
def test_no_axis_is_shorted_while_its_thrusters_have_room(disabled):
    """The property that makes it a fit and not a cut: an axis comes up short
    only because some thruster it needs is AT its stop. Also the #60 guard --
    a thruster pinned and then scaled off its stop is exactly room left on the
    table. Seeded, 2000 demands per hull, live and dead thrusters alike."""
    import random
    from mongla_control.geometric_allocation import priority_order
    rng = random.Random(44)
    a = GeometricAllocator(disabled=disabled)
    order = priority_order(a.unactuated)

    for _ in range(2000):
        req = {k: rng.uniform(-3.0, 3.0) for k in order}
        got = a.allocate(**req)
        assert max(abs(t) for t in got.thrusts) <= 1.0 + 1e-9, req
        if any(abs(got.residual[IDX[k]]) > 1e-6 for k in order):
            if a.allocate(**req, prioritise=False).scale < 1.0:
                assert got.clamped, req


@pytest.mark.parametrize('disabled', [(), ('vertical_a',)])
def test_the_top_axis_never_does_worse_than_uniform_scaling(disabled):
    """Lexicographic, not total: the FIRST-ranked axis gets at least what the
    uniform scale would have given it. Total error in mixed units is not a
    metric this allocator answers to (#44).

    Only on hulls where yaw has a column of its own. With a lateral tunnel
    dead, yaw and sway come from ONE thruster and are a single direction
    (`test_killing_a_lateral_tunnel_makes_sway_and_yaw_inseparable`); ranking
    two halves of one column has no meaning, and the bound does not hold."""
    import random
    from mongla_control.geometric_allocation import priority_order
    rng = random.Random(4444)
    a = GeometricAllocator(disabled=disabled)
    order = priority_order(a.unactuated)

    for _ in range(2000):
        req = {k: rng.uniform(-3.0, 3.0) for k in order}
        top = order[0]
        ranked = a.allocate(**req)
        scaled = a.allocate(**req, prioritise=False)
        assert (abs(ranked.residual[IDX[top]])
                <= abs(scaled.residual[IDX[top]]) + 1e-9), req


def test_a_clamped_thruster_sits_exactly_at_its_limit(alloc):
    got = alloc.allocate(heave=1.9, pitch=0.45)

    assert got.clamped
    for name in got.clamped:
        assert abs(got.thrusts[got.names.index(name)]) == pytest.approx(1.0, abs=1e-9)


def test_nothing_is_clamped_when_the_demand_fits(alloc):
    got = alloc.allocate(heave=0.3, pitch=0.05)

    assert got.clamped == ()
    assert not got.saturated


def test_no_thruster_ever_exceeds_its_limit(alloc):
    """The invariant the whole routine exists to keep. Redistribution must never
    hand back a command the actuator cannot execute."""
    for req in ({'heave': 5.0}, {'sway': 3.0, 'yaw': 0.4},
                {'surge': 9.0, 'heave': 9.0, 'pitch': 1.0}):
        got = alloc.allocate(**req)
        assert max(abs(t) for t in got.thrusts) <= 1.0 + 1e-9, req


def test_priority_still_refuses_an_unactuated_axis():
    """Saturation handling must not quietly re-admit an impossible request."""
    got = GeometricAllocator(disabled=NO_YAW).allocate(heave=4.5, yaw=0.8)

    assert got.saturated
    assert 'yaw' in got.refused
    assert got.residual[IDX['yaw']] == pytest.approx(0.8, abs=1e-9)


def test_a_single_thruster_left_is_still_bounded(alloc):
    """With a single thruster left the fit has one axis to grant, and the
    output must still sit at the limit, not past it."""
    alloc.disable(*(t[0] for t in THRUSTERS if t[0] != 'axial'))

    got = alloc.allocate(surge=5.0)

    assert abs(got.thrusts[COL['axial']]) == pytest.approx(1.0, abs=1e-9)
    assert got.saturated
