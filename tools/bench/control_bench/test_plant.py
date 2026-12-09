"""The Fossen plant, checked where truth is KNOWN.

A plant cannot be validated against the vehicle -- the vehicle has never been
wet. So it is validated against the exact analytic properties the equations of
motion are REQUIRED to have, every one of which is a closed form:

    passivity        nu' C(nu) nu == 0 EXACTLY, for all nu (skew-symmetry)
    terminal speed   constant force against quadratic drag -> sqrt(F/q)
    roll period      small-angle restoring pendulum -> 2 pi sqrt(I / (BG W))
    free rotation    no damping, no restoring -> a principal-axis spin is held

And one that earns its keep twice. `test_free_decay_recovers_the_drag_we_put
_in` runs the Round 4a pool experiment against a plant whose drag we CHOSE, and
checks that the identification returns it. That validates the EXPERIMENT DESIGN
before anybody gets wet -- if the procedure cannot recover a known answer on a
noiseless plant, it will not recover an unknown one in a pool.
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

sys.path.insert(1, str(Path(__file__).resolve().parents[2]))  # tools/: shared libraries
from plant import (Damping, Inertia, Plant, cad_hull_thrusters,  # noqa: E402
                   wrench_matrix)

FREE = Damping(quad=(0.0,) * 6, provenance='none -- an ideal-fluid test case')


def _plant(damping=FREE, bg=0.0) -> Plant:
    return Plant(Inertia(bg_m=bg), damping)


# ═══════════════════════════════════════════════════════════════════════════ #
#  Exact properties of the equations of motion
# ═══════════════════════════════════════════════════════════════════════════ #

@pytest.mark.parametrize('nu', [
    (1.0, 0.5, -0.3, 0.2, -0.1, 0.4),
    (-2.0, 1.5, 0.7, -0.9, 0.3, -0.6),
    (0.1, 0.1, 0.1, 0.1, 0.1, 0.1),
])
def test_coriolis_does_no_work(nu):
    """The strongest test in this file. C(nu) is skew-symmetric, so
    nu' C(nu) nu is identically zero: Coriolis moves energy BETWEEN axes and
    can neither create nor destroy it. It is an algebraic identity, so any
    sign slip or transposed index in `coriolis` breaks it -- and a Coriolis
    error is otherwise invisible, because it looks like plausible coupling."""
    c = _plant().coriolis(list(nu))
    assert sum(n * ci for n, ci in zip(nu, c)) == pytest.approx(0.0, abs=1e-12)


def test_an_undamped_spin_about_a_principal_axis_is_held():
    """No damping, no restoring, no torque: a body spinning about a principal
    axis keeps spinning at exactly that rate. Euler's equations demand it."""
    p = _plant()
    p.nu[5] = 1.2                       # yaw rate
    for _ in range(2000):               # 4 s at 2 ms
        p.step([0.0] * 6, 0.002)
    assert p.nu[5] == pytest.approx(1.2, rel=1e-9)
    assert all(abs(v) < 1e-9 for v in p.nu[:5]), 'no other axis may wake up'


def test_terminal_speed_matches_the_closed_form():
    """Constant thrust against quadratic drag settles at sqrt(F/q) -- exact,
    and independent of mass, which is what makes it a clean check of the
    damping path rather than of the inertia."""
    q = 3.0
    d = Damping(quad=(q, 0, 0, 0, 0, 0), provenance='chosen for a truth test')
    p = Plant(Inertia(bg_m=0.0), d)
    F = 12.0
    for _ in range(200000):
        p.step([F, 0, 0, 0, 0, 0], 0.002)
    assert p.nu[0] == pytest.approx(math.sqrt(F / q), rel=1e-4)


def test_the_roll_restoring_moment_is_a_pendulum():
    """The one that decides whether roll can stay unactuated. With no roll
    thruster the only thing righting this hull is BG, and a small-angle release
    must oscillate at 2 pi sqrt(I / (BG W)). If the period the bench reports is
    not that, the restoring term is wrong and every claim about passive roll
    stability built on it is wrong too."""
    bg = 0.010
    p = _plant(bg=bg)
    ixx = p.M[3]
    want = 2 * math.pi * math.sqrt(ixx / (bg * p.inertia.mass_kg * 9.80665))

    p.eta[3] = math.radians(3.0)        # small angle, so sin(phi) ~ phi
    dt, prev, crossings, t = 0.0005, p.eta[3], [], 0.0
    for _ in range(int(60 / dt)):
        p.step([0.0] * 6, dt)
        t += dt
        if prev > 0.0 >= p.eta[3]:
            crossings.append(t)
        prev = p.eta[3]
        if len(crossings) >= 3:
            break
    assert len(crossings) >= 2, 'the hull did not oscillate at all'
    period = crossings[1] - crossings[0]
    assert period == pytest.approx(want, rel=0.02)


def test_an_undamped_pendulum_conserves_energy():
    """Released from rest and left alone, the roll oscillation must return to
    its starting angle. An integrator that leaks energy would fake damping, and
    a damping estimate is exactly what this bench is meant to produce."""
    p = _plant(bg=0.010)
    p.eta[3] = math.radians(5.0)
    start = p.eta[3]
    peak = start
    for _ in range(200000):             # 100 s at 0.5 ms
        p.step([0.0] * 6, 0.0005)
        peak = max(peak, p.eta[3])
    assert peak == pytest.approx(start, rel=1e-3)


# ═══════════════════════════════════════════════════════════════════════════ #
#  Validating the POOL EXPERIMENT before the pool
# ═══════════════════════════════════════════════════════════════════════════ #

def test_free_decay_recovers_the_drag_we_put_in():
    """Round 4a, rehearsed against a known answer.

    The planned experiment is: spin the hull about an axis, cut the command,
    fit the decay, and call the result `ATC_DRAG_YAW`. Here the drag is CHOSEN,
    so the fit has a truth to be scored against.

    For pure quadratic damping with no restoring term the decay has a closed
    form -- 1/w is linear in time with slope q/I -- so the fit is a straight
    line and the slope IS the coefficient.

    If this failed, the pool day would be wasted and nobody would know: the
    experiment would return a number, it would look reasonable, and it would be
    wrong. That is the failure mode this whole codebase is arranged against.
    """
    q_true = 0.25
    d = Damping(quad=(0, 0, 0, 0, 0, q_true), provenance='chosen for a truth test')
    p = Plant(Inertia(bg_m=0.0), d)
    izz = p.M[5]

    p.nu[5] = 2.0
    dt, ts, ws = 0.002, [], []
    for i in range(int(20 / dt)):
        p.step([0.0] * 6, dt)
        if p.nu[5] > 0.15:              # stop before the signal is noise-sized
            ts.append(i * dt)
            ws.append(p.nu[5])

    # 1/w(t) = 1/w0 + (q/I) t  -- least squares on the straight line
    n = len(ts)
    inv = [1.0 / w for w in ws]
    mt, mi = sum(ts) / n, sum(inv) / n
    slope = (sum((t - mt) * (y - mi) for t, y in zip(ts, inv))
             / sum((t - mt) ** 2 for t in ts))
    assert slope * izz == pytest.approx(q_true, rel=0.01)


def test_the_fit_needs_the_inertia_and_that_is_the_catch():
    """What the pool experiment cannot do alone. The fit above recovers q/I,
    a RATIO. Turning it into a drag coefficient needs I, and our I is a uniform
    -body guess -- a real hull is a shell with its battery placed somewhere.

    So free decay identifies the ratio that the CONTROLLER actually needs (the
    plant's time constant) and does NOT independently identify drag. That is
    fine, and it is worth writing down, because the two get conflated and the
    gains only ever depend on the ratio."""
    p = _plant()
    assert p.M[5] > 0.0
    assert p.M[5] == pytest.approx(p.M[4], rel=1e-9), (
        'pitch and yaw inertia are equal for a body of revolution, so one '
        'free-decay axis informs the other')


# ═══════════════════════════════════════════════════════════════════════════ #
#  The hull's own geometry, reached through a second code path
# ═══════════════════════════════════════════════════════════════════════════ #

def test_the_wrench_matrix_says_every_axis_is_actuated():
    """An independent confirmation, not a restatement. `geometric_allocation`
    finds rank 6 with one redundant vertical. This builds B from the same CAD
    file through completely different code (and in Fossen axes) and reaches
    the same conclusion. Two derivations agreeing is worth more than one
    asserted twice."""
    import numpy as np
    b = wrench_matrix(cad_hull_thrusters(20.0))
    assert np.linalg.matrix_rank(np.asarray(b), tol=1e-6) == 6
    t = [x.name for x in cad_hull_thrusters(20.0)]
    roll = dict(zip(t, b[3]))
    assert abs(roll['roll_a']) > 0.1 and abs(roll['roll_b']) > 0.1, 'the roll pair rolls'


def test_the_axial_thrust_line_is_on_the_axis():
    """The axial unit's PROP HUB is on the hull axis; an 8.1 mm once recorded
    on the old hull was its motor's bounding box, pulled sideways by the mount
    bracket (issue #9). Pure surge therefore makes no moment at all."""
    b = wrench_matrix(cad_hull_thrusters(20.0))
    axial = [x.name for x in cad_hull_thrusters(20.0)].index('axial')
    assert abs(b[0][axial]) == pytest.approx(1.0), 'axial must be pure surge in force'
    assert [b[i][axial] for i in (3, 4, 5)] == pytest.approx([0, 0, 0], abs=1e-12)


def test_the_frame_remap_puts_the_long_axis_on_surge():
    """The CAD long axis is Z AND FOSSEN'S IS X. A remap error here would be
    invisible until the vehicle drove sideways on a surge command."""
    t = {x.name: x for x in cad_hull_thrusters(20.0)}
    assert abs(t['axial'].axis[0]) == pytest.approx(1.0)       # its line; polarity is MOT_n's
    assert t['axial'].position_m[0] == pytest.approx(-0.32355)  # a pusher at the stern
    assert t['lateral_a'].axis[1] == pytest.approx(1.0)       # cad +x is starboard
    assert t['vertical_a'].axis[2] == pytest.approx(-1.0)     # cad +y is up
    # the vertical pair straddles the bow-stern axis, the lateral pair too;
    # the "_a" of each sits on the axial unit's side, aft (frame 4's M4 and M3)
    assert t['vertical_a'].position_m[0] == pytest.approx(-0.2585)
    assert t['lateral_a'].position_m[0] == pytest.approx(-0.177358)
    assert t['roll_a'].position_m[1] == pytest.approx(-0.115941)  # port: frame 4's M7


# ═══════════════════════════════════════════════════════════════════════════ #
#  The guards that keep a guess from becoming a fact
# ═══════════════════════════════════════════════════════════════════════════ #

def test_damping_cannot_be_constructed_without_saying_where_it_came_from():
    """The point of the whole file. Drag is the one term that is NOT
    computable from geometry, and 'a plausible number standing in for an absent
    measurement' is this project's named recurring defect. There is no default
    and there is no anonymous constructor."""
    with pytest.raises(ValueError):
        Damping(quad=(1,) * 6)
    with pytest.raises(ValueError):
        Damping(quad=(1,) * 6, provenance='')


def test_damping_needs_all_six_axes():
    with pytest.raises(ValueError):
        Damping(quad=(1.0, 2.0), provenance='short')


def test_the_added_mass_ratio_survives_into_the_mass_matrix():
    """The plant must carry Lamb's result, not quietly re-derive it: sway
    inertia over surge inertia is the 1.723 the hull's shape dictates."""
    m = Inertia().mass_matrix()
    assert m[1] / m[0] == pytest.approx(1.723, abs=0.01)
    assert m[1] == pytest.approx(m[2]), 'sway and heave are the same axis class'
    assert m[4] == pytest.approx(m[5]), 'pitch and yaw likewise'


def test_depth_is_negative_below_the_surface():
    """Matches the board's own `VFR_HUD` convention. Fossen's z is positive
    DOWN, so this is a deliberate flip, and the two conventions meeting in the
    wrong place is a classic source of an inverted depth loop."""
    p = _plant()
    p.eta[2] = 1.5                      # 1.5 m down in Fossen axes
    assert p.depth_m == pytest.approx(-1.5)
