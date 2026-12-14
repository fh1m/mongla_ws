"""The closed loop: firmware cascade + our allocator + the Fossen plant.

The test this file exists for is the frame seam. The allocator reads
`hull_geometry.yaml` and therefore works in the CAD frame; the plant is Fossen.
The first version of `flight.py` wired them together without converting, the
yaw loop had POSITIVE feedback, and the hull ran to -1988 degrees in six
seconds.

And a runaway was the LUCKY outcome. Had the loop gain been lower the same
sign error would have produced slow convergence that looked like a tuning
problem -- and someone would have spent a pool day retuning a sign.
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

sys.path.insert(1, str(Path(__file__).resolve().parents[2]))  # tools/: shared libraries
from flight import Vehicle, body_to_cad, cad_to_body      # noqa: E402
from plant import Damping, Inertia                        # noqa: E402

BAND = Damping.from_cd(cd_axial=0.25, cd_transverse=1.00,
                       provenance='band midpoint, UNMEASURED -- tests only')


# ═══════════════════════════════════════════════════════════════════════════ #
#  The frame seam
# ═══════════════════════════════════════════════════════════════════════════ #

def test_surge_heave_roll_and_yaw_flip_between_the_frames():
    """body = (-cad.z, cad.x, -cad.y): the bow at -z with the axial pusher at
    the stern (frame 4). A PROPER rotation, so moments follow forces -- and the
    four axes referenced to cad z and cad y come back negated."""
    got = body_to_cad(surge=1.0, sway=1.0, heave=1.0,
                      roll=1.0, pitch=1.0, yaw=1.0)
    assert got['sway'] == 1.0 and got['pitch'] == 1.0, 'body y is cad x'
    assert got['surge'] == -1.0 and got['roll'] == -1.0, 'body x is -cad z'
    assert got['heave'] == -1.0, 'body z is DOWN, cad y is up'
    assert got['yaw'] == -1.0, 'the sign that caused the -1988 degree runaway'


def test_the_flips_agree_with_the_plant_s_own_remap():
    """Two code paths, one truth. The allocator builds its matrix in the CAD
    frame; the plant remaps every thruster into Fossen axes and builds its own.
    For each thruster, each body row must be the allocator's row of the same
    name, negated exactly when `body_to_cad` negates it. A seam fixed in one
    place and not the other fails here before it can run away in a loop."""
    from flight import ga
    from plant import cad_hull_thrusters, wrench_matrix
    body = wrench_matrix(cad_hull_thrusters(1.0))
    cad = ga.B
    sign = body_to_cad(surge=1.0, sway=1.0, heave=1.0, roll=1.0, pitch=1.0, yaw=1.0)
    for i, name in enumerate(('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')):
        for j in range(len(ga.THRUSTERS)):
            assert body[i][j] == pytest.approx(
                sign[name] * cad[ga.AXES.index(name)][j], abs=1e-12), (name, j)


def test_the_conversion_is_its_own_inverse():
    """An involution, so there is no 'which way round' to get wrong."""
    orig = dict(surge=0.3, sway=-0.2, heave=0.7, roll=-0.1, pitch=0.4, yaw=-0.6)
    assert cad_to_body(**body_to_cad(**orig)) == pytest.approx(orig)


def test_yaw_feedback_is_NEGATIVE():
    """The regression test. Drop the frame conversion and this is the one
    that screams: the hull must approach the commanded heading, not flee it."""
    v = Vehicle(damping=BAND)
    tr = v.fly(seconds=4.0, hold_yaw=math.radians(20.0))
    assert math.degrees(tr.yaw[-1]) == pytest.approx(20.0, abs=1.0)
    assert abs(math.degrees(tr.yaw[-1])) < 180.0, 'a runaway, not a controller'


# ═══════════════════════════════════════════════════════════════════════════ #
#  The loop behaves like a controller
# ═══════════════════════════════════════════════════════════════════════════ #

@pytest.mark.parametrize('step_deg', [5.0, 20.0, 45.0])
def test_a_yaw_step_converges(step_deg):
    v = Vehicle(damping=BAND)
    tr = v.fly(seconds=8.0, hold_yaw=math.radians(step_deg))
    assert math.degrees(tr.yaw[-1]) == pytest.approx(step_deg, abs=0.5)


def test_the_roll_pair_takes_a_roll_stick():
    """The five-thruster hull refused every roll demand. With the roll pair it
    is an ordinary axis: nothing is refused and the hull rolls toward the
    stick."""
    v = Vehicle(damping=BAND)
    tr = v.fly(seconds=2.0, hold_yaw=0.0,
               stick=lambda t: (0.6, 0.0, 0.0))      # hard roll stick
    assert not any(tr.refused)
    assert math.degrees(tr.roll[-1]) > 10.0


def _knocked_over(disabled):
    from flight import ga
    v = Vehicle(damping=BAND)
    v.alloc = ga.GeometricAllocator(disabled=disabled)
    tr = v.fly(seconds=12.0, hold_yaw=0.0,
               initial_eta=(0, 0, 0, math.radians(20.0), 0, 0))
    assert math.degrees(tr.roll[0]) == pytest.approx(20.0), 'the run must start tilted'
    return tr


def test_the_hull_rights_itself_in_roll_without_the_roll_pair():
    """The question for a dead roll pair. Knocked over and left alone, does BG
    bring it back? Nothing else acts on roll, so the answer is entirely the
    restoring moment's -- at the plant's ASSUMED BG, which nobody has measured."""
    tr = _knocked_over(('roll_a', 'roll_b'))
    late = [abs(math.degrees(r)) for r, t in zip(tr.roll, tr.t) if t > 4.0]
    assert max(late) < 10.0, 'roll must decay, not grow'


def test_the_roll_pair_levels_the_hull_before_bg_could():
    """What the roll pair buys over BG alone, at the same assumed BG."""
    def at_one_second(tr):
        return abs(math.degrees(next(r for r, t in zip(tr.roll, tr.t) if t >= 1.0)))
    active = at_one_second(_knocked_over(()))
    passive = at_one_second(_knocked_over(('roll_a', 'roll_b')))
    assert active < 1.0 < 5.0 < passive


# ═══════════════════════════════════════════════════════════════════════════ #
#  What MOT_SPIN_MIN costs, and what it does NOT cost
# ═══════════════════════════════════════════════════════════════════════════ #

def _limit_cycle_pp_deg(quantise: bool, **kw) -> float:
    v = Vehicle(damping=BAND, **kw)
    tr = v.fly(seconds=10.0, hold_yaw=math.radians(10.0), quantise=quantise)
    tail = [math.degrees(y) for y, t in zip(tr.yaw, tr.t) if t > 8.0]
    return max(tail) - min(tail)


def test_the_spin_min_floor_no_longer_makes_the_yaw_hold_hunt():
    """On firmware up to rev 16 the actuator floor made the hold hunt: 0.129 deg
    peak-to-peak with the quantiser, 0.0002 without, the quantiser identified as
    the cause. On rev 20 (4ec820c) the same flight measures 0.0026 deg; which
    change between them removed it is not yet identified. Held here so a return
    of the hunt fails."""
    assert _limit_cycle_pp_deg(True) < 0.02


def test_the_limit_cycle_is_a_TENTH_OF_A_DEGREE_and_that_matters():
    """A correction to our own upstream argument, and it belongs in a test so
    it is not quietly forgotten. Asks I and M lean on MOT_SPIN_MIN hurting
    precision alignment. Measured in closed loop, the steady-state cost is of
    order a TENTH OF A DEGREE peak-to-peak on firmware to rev 16 (about 3.5 mm
    at 2 m range, far below the vision servo's pixel tolerances), and a few
    thousandths of a degree on rev 20 (measured-bars section 15).

    So the floor's real cost is NOT steady-state pointing jitter. It is the
    16.22 % LURCH when a small correction finally crosses the gate. The asks
    should argue the lurch, and this test is the reason why."""
    pp = _limit_cycle_pp_deg(True)
    assert 0.001 < pp < 0.5, f'{pp} deg -- outside the order of magnitude seen'


@pytest.mark.skip(reason='Historical numeric verdict withdrawn after unit corrections #469/#470; unmeasured plant needs new qualification')
def test_drag_does_not_change_the_limit_cycle():
    """The uncertainty that does not matter here. Drag is the plant's
    largest unknown, and the limit cycle is a small oscillation about zero
    velocity where quadratic damping vanishes -- so this conclusion survives
    the whole plausible drag band unchanged. Worth pinning: it is the reason
    the result is quotable at all."""
    out = []
    for cd_a, cd_t in ((0.15, 0.80), (0.30, 1.20)):
        d = Damping.from_cd(cd_axial=cd_a, cd_transverse=cd_t,
                            provenance='sweep endpoint')
        v = Vehicle(damping=d)
        tr = v.fly(seconds=10.0, hold_yaw=math.radians(10.0))
        tail = [math.degrees(y) for y, t in zip(tr.yaw, tr.t) if t > 8.0]
        out.append(max(tail) - min(tail))
    assert out[0] == pytest.approx(out[1], rel=1e-6)


@pytest.mark.skip(reason='Historical numeric verdict withdrawn after unit corrections #469/#470; unmeasured plant needs new qualification')
def test_the_limit_cycle_DOES_depend_on_unmeasured_thrust_and_mass():
    """The uncertainty that does. Across the plausible thrust and mass band
    the amplitude moves by more than an order of magnitude, so the number is an
    Order of magnitude and not a measurement. Recorded so nobody quotes three
    significant figures off this bench."""
    lo = _limit_cycle_pp_deg(True, max_thrust_n=40.0,
                             inertia=Inertia(mass_kg=8.0))
    hi = _limit_cycle_pp_deg(True, max_thrust_n=8.0,
                             inertia=Inertia(mass_kg=13.6))
    assert hi / max(lo, 1e-9) > 5.0


def test_each_run_starts_from_rest():
    """A bench that carries state between runs is worse than no bench,
    because its output is plausible. `fly` once reset the controller and not the
    plant, so a reused Vehicle began each run from the previous run's attitude
    -- and the artefact read as a feedforward effect."""
    v = Vehicle(damping=BAND)
    v.fly(seconds=3.0, hold_yaw=math.radians(90.0))
    assert abs(math.degrees(v.plant.attitude[2])) > 45.0, 'setup: it did slew'
    tr = v.fly(seconds=3.0, hold_yaw=math.radians(10.0))
    assert abs(math.degrees(tr.yaw[0])) < 1e-6, 'run two began mid-air'
    assert math.degrees(tr.yaw[-1]) == pytest.approx(10.0, abs=0.5)


# ═══════════════════════════════════════════════════════════════════════════ #
#  Round 3a -- the feedforward gains, and the row the bench KILLED
# ═══════════════════════════════════════════════════════════════════════════ #

def test_the_drag_model_follows_the_COMMANDED_rate_never_the_measured_one():
    """What srot-control-board afc213d fixed (upstream #73, our review finding
    32). The old layer added ATC_DRAG x omega x |omega| with omega the MEASURED
    gyro rate: a push in the direction of motion, which is positive feedback
    that cancels the hull's own damping. The model torque now lives inside the
    rate loop and follows the commanded rate, K x r x |r|: linear in the gain,
    odd in the command, and nothing at all for a hull that spins with nothing
    commanded. The stick-to-rate shaping is the firmware's and is not assumed."""
    from control_bench import Board

    def yaw_torque(drag, stick, gz):
        b = Board().from_board()
        b.reset()
        b.set_feedforward(drag_yaw=drag, drag_rll=0.0, drag_pit=0.0)
        return b.acro(stick_yaw=stick, gz=gz)[2]

    model = yaw_torque(0.01, 0.5, 0.0) - yaw_torque(0.0, 0.5, 0.0)
    assert model > 0.0, 'a commanded yaw rate must gain model torque'
    assert yaw_torque(0.02, 0.5, 0.0) - yaw_torque(0.0, 0.5, 0.0) == pytest.approx(2 * model, rel=1e-4)
    assert yaw_torque(0.01, -0.5, 0.0) - yaw_torque(0.0, -0.5, 0.0) == pytest.approx(-model, rel=1e-4)
    spinning = yaw_torque(0.01, 0.0, 2.0) - yaw_torque(0.0, 0.0, 2.0)
    assert spinning == 0.0, 'the drag model must not feed back the measured rate'


def test_the_cob_trim_leaves_manual_untouched():
    """MANUAL is raw passthrough: the centre-of-buoyancy trim, all that remains
    of the old feedforward layer, must not touch it."""
    from control_bench import Board
    b = Board().from_board()
    assert b.feedforward(roll=0.3, pitch=-0.2, yaw=0.1, throttle=0.4, mode=19) == \
        pytest.approx((0.3, -0.2, 0.1, 0.4))


def test_a_drag_gain_far_above_ideal_only_costs_response():
    """The safety margin, measured on firmware 4c8fd61 (90 deg yaw hold, band
    midpoint). With the model on the commanded rate, more gain only adds
    overshoot, smoothly: off 0.11 deg / 0.77 s to 2 deg, ideal 0.50 deg /
    0.69 s, 4x 3.05 deg / 0.87 s, 8x 6.47 deg / 0.89 s. Nothing goes unstable,
    but 4x is still worse than leaving the gain at zero."""
    v = Vehicle(damping=BAND)
    tgt = math.radians(90.0)
    runs = {k: v.fly(seconds=12.0, hold_yaw=tgt, drag_gain_scale=k)
            for k in (None, 1.0, 2.0, 4.0, 8.0)}
    over = [runs[k].overshoot(tgt) for k in (1.0, 2.0, 4.0, 8.0)]
    assert over == sorted(over), 'overshoot must grow with the gain'
    assert runs[8.0].overshoot(tgt) < math.radians(10.0), 'and stay bounded'
    two = math.radians(2)
    assert runs[4.0].settle_time(tgt, two) > runs[None].settle_time(tgt, two)
    assert runs[4.0].overshoot(tgt) > runs[None].overshoot(tgt)


def test_the_yaw_axis_is_RATE_limited_not_drag_limited():
    """The result that kills round 3a's yaw row.

    A 90 deg slew peaks at 98.7 % of `PILOT_YAW_RATE`, so the axis spends the
    manoeuvre against its own rate CAP -- a parameter -- rather than against
    drag. Feedforward cancels drag, and there is no drag to cancel while the
    rate command is saturated."""
    v = Vehicle(damping=BAND)
    tr = v.fly(seconds=12.0, hold_yaw=math.radians(90.0))
    cap = math.radians(v.board.get_param('PILOT_YAW_RATE'))
    assert max(abs(g) for g in tr.gz) / cap > 0.95


def test_there_is_no_regime_where_drag_feedforward_matters():
    """And the reason it is a clean kill rather than a small effect.

        max_yaw_rate / ATC_ANG_YAW_P = 2.793 / 6.0 = 0.4655 rad = 26.7 deg

    Above that heading error the cascade commands the rate cap and stays there,
    so drag feedforward has no room. Below it the rate is small, and drag is
    quadratic in rate, so there is nothing to cancel. The two regimes meet with
    no gap between them."""
    v = Vehicle(damping=BAND)
    cap = math.radians(v.board.get_param('PILOT_YAW_RATE'))
    crossover = cap / v.board.get_param('ATC_ANG_YAW_P')
    assert math.degrees(crossover) == pytest.approx(26.7, abs=0.5)

    small = v.fly(seconds=8.0, hold_yaw=crossover * 0.5)
    assert max(abs(g) for g in small.gz) < cap, 'below crossover: not capped'
    # and at that rate the drag torque is a rounding error next to the peak
    q = v.plant.damping.quad[5]
    w = max(abs(g) for g in small.gz)
    assert q * w * w < 0.05 * v.max_thrust_n


def test_the_hull_can_sustain_more_yaw_rate_than_the_cap_allows():
    """Robust ACROSS every unmeasured term, which is what makes it sayable.
    Steady state is allocator-max torque against quadratic drag. At every
    corner of the plausible drag and thrust band the hull sustains MORE than
    PILOT_YAW_RATE = 160 deg/s -- worst case 1.10x, best 3.69x. The cap is a
    choice, not a limit."""
    worst = None
    for cd_rot in (0.4, 0.9):
        for thrust in (8.0, 40.0):
            d = Damping.from_cd(cd_axial=0.25, cd_transverse=1.0,
                                cd_rot=cd_rot, provenance='sweep corner')
            v = Vehicle(damping=d, max_thrust_n=thrust)
            a = v.alloc.allocate(yaw=10.0)          # ask past saturation
            mz = abs(sum(v.B[5][j] * a.thrusts[j] for j in range(5))) * thrust
            w = math.sqrt(mz / d.quad[5])
            worst = w if worst is None else min(worst, w)
    assert math.degrees(worst) > 160.0, (
        f'worst-corner sustainable yaw {math.degrees(worst):.0f} deg/s')


# ═══════════════════════════════════════════════════════════════════════════ #
#  Round 6 / B-13 -- is 500 Hz justified?
# ═══════════════════════════════════════════════════════════════════════════ #

def _burst(t):
    """A 1.5 N.m yaw kick, 0.2 s wide -- a wake, or a wall push."""
    return (0, 0, 0, 0, 0, 1.5 if 2.0 <= t < 2.2 else 0.0)


def _peak_dev_deg(hz, tau=0.0):
    v = Vehicle(damping=BAND, thruster_tau_s=tau)
    tr = v.fly(seconds=8.0, hold_yaw=0.0, control_hz=hz, disturbance=_burst)
    return max(abs(math.degrees(y)) for y in tr.yaw)


def test_decimation_holds_the_controller_output_rather_than_stretching_dt():
    """The two are different experiments. The plant always integrates at the
    full rate; only the controller runs less often, and its output is HELD
    between updates. Passing a bigger dt to the plant would measure the
    integrator, and would flatter the slow rates by deleting the zero-order
    hold whose lag is the entire effect under test."""
    v = Vehicle(damping=BAND)
    slow = v.fly(seconds=1.0, dt=0.002, control_hz=50.0, hold_yaw=0.0,
                 stick=lambda t: (0.0, 0.0, 0.3))
    assert len(slow.t) == 500, 'the plant must still tick at 2 ms'
    # the held command shows up as runs of identical torque
    runs = sum(1 for a, b in zip(slow.torque_yaw, slow.torque_yaw[1:]) if a == b)
    assert runs > 400, 'a 50 Hz controller on a 500 Hz plant must hold output'


def test_a_quiet_slew_does_not_care_about_loop_rate_at_all():
    """Part one of the B-13 answer. Settle time on a 90 deg slew is flat
    from 500 Hz to 10 Hz, because the axis is rate-limited: it spends the
    manoeuvre against PILOT_YAW_RATE, and a cap does not care how often you
    recompute it."""
    v = Vehicle(damping=BAND)
    tgt = math.radians(90.0)
    times = [v.fly(seconds=14.0, hold_yaw=tgt, control_hz=hz)
             .settle_time(tgt, math.radians(2.0)) for hz in (500, 100, 50)]
    assert max(times) / min(times) < 1.10


def test_disturbance_rejection_is_where_loop_rate_shows_up():
    """PART TWO, and the number the field does not have. Measured against a
    torque burst, with no actuator lag:

        500 -> 250 Hz   +2 %
        500 -> 100 Hz   +8 %
        500 ->  50 Hz  +21 %
        500 ->  25 Hz  +66 %

    So the knee is between 100 and 50 Hz, and 500 Hz buys about 8 % over
    100 Hz -- on THIS model, which has no sensor noise and no unmodelled
    dynamics, both of which punish slow loops harder."""
    base = _peak_dev_deg(500)
    assert _peak_dev_deg(250) / base < 1.05
    assert _peak_dev_deg(100) / base < 1.15
    assert _peak_dev_deg(50) / base < 1.35
    assert _peak_dev_deg(25) / base > 1.4, 'it must degrade eventually'


def test_actuator_lag_dominates_loop_rate_by_two_orders_of_magnitude():
    """The result that reframes the whole question, and it refutes our own
    upstream ask M section 3.

    Against the same burst, at 500 Hz throughout, thruster first-order lag:

        tau 0.00 s    0.394 deg
        tau 0.10 s    2.030 deg      5x worse
        tau 0.59 s   51.487 deg    131x worse

    while dropping the loop from 500 Hz to 50 Hz costs 21 % at worst. Actuator
    response time is worth one to two ORDERS OF MAGNITUDE more than control
    rate, and ask M section 3 explicitly said a faster thruster was not where
    the win is. It is."""
    no_lag = _peak_dev_deg(500, tau=0.0)
    lag = _peak_dev_deg(500, tau=0.59)
    rate_cost = _peak_dev_deg(50, tau=0.0) / no_lag
    lag_cost = lag / no_lag
    assert lag_cost > 50.0, f'lag cost only {lag_cost:.1f}x'
    assert rate_cost < 1.35
    assert lag_cost / rate_cost > 40.0


def test_halving_thruster_lag_beats_a_tenfold_loop_rate_increase():
    """The comparison stated as a decision rule, at a realistic operating
    point: from tau = 0.10 s, halving the lag is worth more than going from
    50 Hz to 500 Hz -- by about two to one."""
    from_rate = _peak_dev_deg(50, tau=0.10) - _peak_dev_deg(500, tau=0.10)
    from_lag = _peak_dev_deg(500, tau=0.10) - _peak_dev_deg(500, tau=0.05)
    assert from_lag > 1.5 * from_rate
