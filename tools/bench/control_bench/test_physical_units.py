"""Dimensional invariants, independent of any controller performance verdict."""
import math
import pytest
from indi import IndiRate
from plant import Inertia, hy


@pytest.mark.parametrize('scale', [1., 10., 20., 40.])
def test_indi_increment_has_same_physical_torque_at_every_normalization(scale):
    r = IndiRate(inertia=2., k_rate=1., torque_per_unit_nm=scale)
    demand = r.update(omega=0., omega_des=.2, tau_applied=0., dt=.01)
    assert demand * scale == pytest.approx(.4)


def test_added_fluid_inertia_does_not_change_with_ballast_mass():
    a, b = Inertia(mass_kg=10.), Inertia(mass_kg=20.)
    ixx, iyy = hy.uniform_inertia_per_kg()
    for i, shape in enumerate((1., 1., 1., ixx, iyy, iyy)):
        assert b.mass_matrix()[i] - a.mass_matrix()[i] == pytest.approx(10. * shape)


def test_rotational_added_term_uses_displaced_fluid_moment():
    a = Inertia()
    shape = hy.uniform_inertia_per_kg()[1]
    expected = hy.hull_added_mass().kp * a.displaced_mass_kg() * shape
    assert a.mass_matrix()[4] - a.mass_kg * shape == pytest.approx(expected)


@pytest.mark.parametrize('scale', [0., -1., math.nan, math.inf])
def test_invalid_actuator_scale_is_refused(scale):
    with pytest.raises(ValueError):
        IndiRate(inertia=1., k_rate=1., torque_per_unit_nm=scale)
