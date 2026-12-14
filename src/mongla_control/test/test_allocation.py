"""What the host predicts of a cut demand, and how it fits one.

The numbers are held against the firmware's compiled allocator in
`tools/bench/control_bench/test_frame4_allocation.py`; here is the behaviour a
vision loop relies on.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest                                              # noqa: E402

from mongla_control.allocation import allocate, prioritise  # noqa: E402


@pytest.mark.parametrize('axis', ['roll', 'pitch', 'yaw', 'throttle', 'forward', 'lateral'])
def test_full_demand_on_one_axis_fits(axis):
    got = allocate(**{axis: 1.0})
    assert not got.saturated
    assert got.delivered[axis] == pytest.approx(1.0)


def test_surge_competes_with_nothing():
    """The stern unit works alone, so full ahead leaves sway and yaw whole. The
    eight-thruster matrix this replaced put all three on the same motors, and
    cut this demand's forward from 1.0 to 0.1."""
    ask = {'forward': 1.0, 'lateral': 0.6, 'yaw': 0.3}
    assert not allocate(**ask).saturated
    got = prioritise(ask)
    assert {k: got[k] for k in ask} == ask


def test_sway_and_yaw_share_the_tunnels():
    got = allocate(lateral=0.9, yaw=0.3)
    assert got.scale == pytest.approx(1 / 1.2, abs=0.01)
    assert got.delivered['yaw'] < 0.26


def test_an_overfull_tunnel_also_costs_depth_and_level():
    got = allocate(lateral=1.0, yaw=1.0, throttle=0.4, roll=0.2)
    assert got.delivered['throttle'] == pytest.approx(0.2, abs=0.01)
    assert got.delivered['roll'] == pytest.approx(0.1, abs=0.01)


def test_the_fit_keeps_yaw_and_gives_up_sway():
    got = prioritise({'forward': 0.9, 'lateral': 0.9, 'yaw': 0.3})
    assert got['yaw'] == pytest.approx(0.3)
    assert got['forward'] == pytest.approx(0.9)
    assert got['lateral'] == pytest.approx(0.7, abs=0.01)
    assert not allocate(**got).saturated


def test_no_axis_is_raised_or_reversed():
    ask = {'forward': -1.0, 'lateral': -0.9, 'yaw': 0.4, 'throttle': 1.0, 'pitch': -0.8}
    got = prioritise(ask)
    for axis, want in ask.items():
        assert 0.0 <= got[axis] / want <= 1.0, axis


def test_the_input_is_not_changed_and_a_wrong_axis_is_refused():
    ask = {'lateral': 1.0, 'yaw': 0.5}
    prioritise(ask)
    assert ask == {'lateral': 1.0, 'yaw': 0.5}
    with pytest.raises(KeyError):
        prioritise({'sideways': 0.2})


def test_a_missing_number_is_refused_not_read_as_full_thrust():
    with pytest.raises(ValueError):
        prioritise({'lateral': float('nan'), 'yaw': 1.0})
