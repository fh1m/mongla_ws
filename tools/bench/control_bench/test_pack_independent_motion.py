"""The same demand is the same thrust, and the same leg, on a full pack and a low one.

The board's own `oneToDshot` turns each demand into a duty. This file puts a
motor behind it that the firmware does not contain: the winding sees duty
times pack voltage, and thrust follows the board's curve of that. If the
compensation is right, the thrust that comes out equals the demand that went
in at every pack voltage. Switched off, it does not, by an amount this file
states, so a pass cannot come from a test that cannot fail.

What this does not show: that our thrusters follow the board's curve. That is
a thrust-stand measurement (srot-control-board#143, "Not shown").
"""
import math

import pytest

from control_bench import Board
from flight import dshot_to_fraction

V_MAX = 16.8
PACKS = (16.8, 14.8, 13.2)


def _board(volts):
    b = Board().from_board()
    b.reset()
    b.set_battery(0.0, 0.1)              # the pack state is the mixer's; clear it
    for _ in range(40):
        b.set_battery(volts, 0.1)
    return b


def _thrust(board, demand, pack_volts):
    """Thrust fraction of a full pack's maximum, from the duty the board sends."""
    duty = dshot_to_fraction(board, demand)
    s, e = board.spin_min, board.thst_expo
    x = max(0.0, (abs(duty) - s) / (1.0 - s)) * (pack_volts / V_MAX)   # what the winding sees
    return math.copysign((1.0 - e) * x + e * x * x, duty)


def _reachable(board, pack_volts):
    v, e = pack_volts / V_MAX, board.thst_expo
    return (1.0 - e) * v + e * v * v


@pytest.mark.parametrize('pack', PACKS)
def test_thrust_equals_demand_at_every_pack_voltage(pack):
    b = _board(pack)
    top = _reachable(b, pack)
    for demand in (0.05, 0.1, 0.2, 0.35, 0.5, 0.6):
        if demand > top:
            continue
        for sign in (1, -1):
            got = _thrust(b, sign * demand, pack)
            assert abs(got - sign * demand) < 0.004, (pack, demand, got)


def test_without_compensation_a_low_pack_gives_less_and_this_file_can_tell():
    b = _board(0.0)                                    # no pack voltage: uncompensated
    assert abs(_thrust(b, 0.5, 16.8) - 0.5) < 0.004    # a full pack is the reference
    low = _thrust(b, 0.5, 13.2)
    assert low < 0.5 - 0.10, f'0.5 demand made {low:.3f} at 13.2 V with compensation off'


def _trapezoid(t, total, ramp, peak):
    if t < ramp:
        return peak * t / ramp
    if t > total - ramp:
        return peak * max(0.0, total - t) / ramp
    return peak


def _s_curve(t, total, ramp, peak):
    u = min(1.0, t / ramp, max(0.0, total - t) / ramp)
    return peak * u * u * (3.0 - 2.0 * u)


def _leg(board, pack, profile, *, total=6.0, ramp=1.5, peak=0.5, dt=0.01):
    """Distance of one surge leg: thrust against quadratic drag, 12 kg, 20 N full."""
    mass, full_n, drag = 12.0, 20.0, 30.0
    x = v = 0.0
    for i in range(int(total / dt)):
        f = full_n * _thrust(board, profile(i * dt, total, ramp, peak), pack)
        v += (f - drag * v * abs(v)) / mass * dt
        x += v * dt
    return x


@pytest.mark.parametrize('profile', [_trapezoid, _s_curve])
def test_a_shaped_leg_travels_the_same_distance_on_any_pack(profile):
    full = _leg(_board(16.8), 16.8, profile)
    assert full > 1.0
    for pack in PACKS[1:]:
        assert abs(_leg(_board(pack), pack, profile) - full) < 0.01 * full, (profile.__name__, pack)
    # Uncompensated, the same leg on a low pack falls short by more than a tenth.
    assert _leg(_board(0.0), 13.2, profile) < 0.9 * full
