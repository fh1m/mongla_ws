"""Final-CAD algebra in its original coordinates, never an installed channel map.

Fixture provenance: PR534 at 5a4d5533, STEP SHA recorded inside the fixture.
The fixture's frame is the STEP's, which is now the allocator's own, so its axis
names label these rows physically; no motor polarity, thrust calibration or
vehicle qualification follows.
"""
import itertools
import json
import math
from pathlib import Path

import numpy as np
import pytest

from mongla_control.geometric_allocation import AXES, GeometricAllocator, build_b

DATA = json.loads((Path(__file__).parent / 'data/final7_geometry.json').read_text())
THRUSTERS = tuple((t['motor_instance'], tuple(t['lever_arm_from_datum_m']),
                  tuple(t['unit_direction_cad'])) for t in DATA['thrusters'])
MATRIX = np.asarray(DATA['B_cad_SI'])


def request(vector):
    return dict(zip(AXES, vector))


def test_final_cad_columns_and_rank_have_independent_geometry_evidence():
    a = GeometricAllocator(THRUSTERS, characteristic_length_m=0.25)
    assert np.asarray(a.b) == pytest.approx(MATRIX, abs=1e-14)
    assert a.rank == 6
    assert a.nullity == 1
    assert a.singular_values == pytest.approx(DATA['scaled_singular_values'], abs=1e-12)


@pytest.mark.parametrize('mask', range(128))
def test_every_availability_mask_reports_span_and_bounds(mask):
    disabled = [t[0] for i, t in enumerate(THRUSTERS) if not mask & (1 << i)]
    live = [i for i in range(7) if mask & (1 << i)]
    a = GeometricAllocator(THRUSTERS, disabled, characteristic_length_m=0.25)
    # Independent block geometry: axial, transverse pair, and four verticals.
    # Any three vertical action lines span their three-row plane; the fourth
    # is the only redundant station in this fixture.
    expected_rank = (int(0 in live) + sum(i in live for i in (3, 4))
                     + min(3, sum(i in live for i in (1, 2, 5, 6))))
    assert a.rank == expected_rank
    assert a.nullity <= 1
    demand = np.asarray((0.07, -0.08, 0.04, 0.006, -0.003, 0.002))
    out = a.allocate(**request(demand), prioritise=False)
    assert out.rank == expected_rank
    assert all(math.isfinite(x) and abs(x) <= 1.0 for x in out.thrusts)
    assert all(out.thrusts[i] == 0 for i in range(7) if i not in live)
    assert out.names == tuple(t[0] for t in THRUSTERS)
    assert out.achieved == pytest.approx(MATRIX @ out.thrusts, abs=1e-12)
    assert out.residual == pytest.approx(demand - MATRIX @ out.thrusts, abs=1e-12)
    # LS projection residual is perpendicular to every retained column in
    # the explicitly declared force/moment metric, including coupled loss.
    metric = np.asarray((1, 1, 1, 16, 16, 16))
    assert MATRIX[:, live].T @ (metric * out.span_residual) == pytest.approx(
        np.zeros(len(live)), abs=1e-11)


@pytest.mark.parametrize('corner', list(itertools.product((-1.0, 1.0), repeat=7)))
def test_every_feasible_final7_box_corner_keeps_full_wrench(corner):
    a = GeometricAllocator(THRUSTERS)
    demand = MATRIX @ corner
    for prioritise in (False, True):
        out = a.allocate(**request(demand), prioritise=prioritise)
        assert out.scale == pytest.approx(1.0, abs=1e-10)
        assert out.achieved == pytest.approx(demand, abs=1e-10)
        assert max(abs(x) for x in out.thrusts) <= 1.0
        assert 'degenerate' not in out.refused


@pytest.mark.parametrize('lost,rank', [(x['removed_motor_instance'], x['rank'])
                                     for x in DATA['single_thruster_failures']])
def test_single_station_rank_matches_recorded_cad(lost, rank):
    a = GeometricAllocator(THRUSTERS, (lost,))
    assert a.rank == rank
    if lost in ('part_07', 'part_53'):
        # All six rows have entries, yet two requested axes are inseparable.
        assert a.unactuated == ()
        out = a.allocate(sway=0.1)
        assert max(abs(x) for x in out.span_residual) > 1e-4


def test_duplicate_action_lines_share_output_instead_of_refusing_geometry():
    geometry = (('a', (0, 0, 0), (1, 0, 0)), ('b', (0, 0, 0), (1, 0, 0)))
    a = GeometricAllocator(geometry)
    out = a.allocate(sway=1.0)
    assert a.rank == 1
    assert out.thrusts == pytest.approx((0.5, 0.5))
    assert out.refused == ()


def test_factorization_is_cached_until_failure_configuration_changes(monkeypatch):
    a = GeometricAllocator(THRUSTERS)
    def no_svd(*args, **kwargs):
        raise AssertionError('decomposition in the allocation loop')
    monkeypatch.setattr(np.linalg, 'svd', no_svd)
    for x in (-20.0, -0.3, 0.0, 0.3, 20.0):
        a.allocate(sway=x, surge=x, heave=x, yaw=x)


@pytest.mark.parametrize('value', (float('nan'), float('inf'), -float('inf')))
def test_nonfinite_demands_never_return_actuator_commands(value):
    with pytest.raises(ValueError, match='finite'):
        GeometricAllocator(THRUSTERS).allocate(surge=value)


@pytest.mark.parametrize('limit', (-1.0, 1.1, float('nan'), float('inf')))
def test_invalid_limits_never_return_actuator_commands(limit):
    with pytest.raises(ValueError, match='limit'):
        GeometricAllocator(THRUSTERS).allocate(surge=0.1, limit=limit)


def test_zero_limit_and_all_disabled_produce_only_zero_commands():
    a = GeometricAllocator(THRUSTERS)
    assert a.allocate(sway=1, surge=1, limit=0).thrusts == (0.0,) * 7
    a.disable(*(t[0] for t in THRUSTERS))
    out = a.allocate(surge=1)
    assert out.thrusts == (0.0,) * 7
    assert out.rank == 0
    assert out.span_residual == tuple(float(a == 'surge') for a in AXES)


@pytest.mark.parametrize('geometry', [
    (('a', (0, 0, 0), (0, 0, 0)),),
    (('a', (float('nan'), 0, 0), (1, 0, 0)),),
    (('a', (0, 0, 0), (1, 0)),),
])
def test_invalid_geometry_fails_before_factorization(geometry):
    with pytest.raises(ValueError):
        build_b(geometry)


def test_empty_geometry_does_not_report_historical_station_names():
    out = GeometricAllocator(()).allocate(surge=0.1)
    assert out.names == ()
    assert out.thrusts == ()
    assert out.rank == 0


def test_failed_disable_does_not_poison_current_mask():
    a = GeometricAllocator(THRUSTERS)
    with pytest.raises(KeyError):
        a.disable('not-a-station')
    assert a.allocate(surge=0.1).disabled == ()
