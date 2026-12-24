"""The hull's own rocking says how far the gyro correction can be trusted (turn_witness.py).

Every case has a known answer: the turn left in is put there. Falsifiers: a correction that
leaves half a turn in must never earn the calibrated share, nor may one nobody has seen work.
"""
import math
import types

import numpy as np
import pytest

from arati_vision.flow.flow_constants import FLOW_ROT_RESIDUAL_CALIBRATED as FLOOR
from arati_vision.flow.turn_witness import TurnWitness


def _rocked(share, *, seconds=20.0, rate=0.06, travel=0.0, noise=0.005, period=1.7, seed=1):
    rng, w = np.random.default_rng(seed), TurnWitness()
    for t in np.arange(0.0, seconds, 0.033):
        r = rate * math.sin(2 * math.pi * t / period)
        w.see(float(t), r, share * r + travel + noise * rng.standard_normal())
    return w


@pytest.mark.parametrize('share', [0.0, 0.05, 0.3, -0.3, 1.0, 2.0])
def test_the_share_left_in_is_found(share):
    got, sigma = _rocked(share).left()
    assert abs(got - share) <= max(3 * sigma, 0.03)


def test_a_right_correction_earns_the_calibrated_share_and_a_wrong_one_does_not():
    assert _rocked(0.02).residual(FLOOR) == FLOOR
    assert _rocked(0.2).residual(FLOOR) == FLOOR       # a hull that surges as it rocks: motion, not the gyro
    assert _rocked(0.5).residual(FLOOR) == 1.0
    assert _rocked(1.0).residual(FLOOR) == 1.0         # the camera sees no turn at all
    assert _rocked(2.0).residual(FLOOR) == 1.0         # the other sign: it doubles the turn


def test_steady_travel_says_nothing_about_the_turn():
    assert _rocked(0.0, travel=0.5).residual(FLOOR) == FLOOR


def test_nothing_is_vouched_for_by_a_still_hull_a_short_look_or_a_broken_one():
    assert TurnWitness().residual(FLOOR) == 1.0
    assert _rocked(0.0, rate=0.002).residual(FLOOR) == 1.0
    assert _rocked(0.0, seconds=4.0).residual(FLOOR) == 1.0
    gaps = TurnWitness()
    for t in np.arange(0.0, 30.0, 0.4):                # never a second without a hole
        gaps.see(float(t), math.sin(t), 0.0)
    assert gaps.residual(FLOOR) == 1.0


def test_waves_that_push_with_the_rocking_claim_less_never_more():
    """0.03 m/s of travel in step with the rocking at 1 m: real motion, read as turn left in."""
    assert _rocked(0.5).residual(FLOOR) > 0.45


def test_the_boards_speed_is_surer_once_the_hull_has_rocked():
    """Unfitted gains, 0.05 rad/s at 1 m: 5 cm/s of doubt loses a measured leg on the board
    (5 cm of uncertainty), and the hull that rocked through a dive does not carry it."""
    from arati_vision.flow.flow_checks import FlowChecksMixin
    n = FlowChecksMixin.__new__(FlowChecksMixin)
    n.__dict__.update(_gx=-1.0, _gy=-1.0, _gains_fitted=False, _picture_sign=1.0,
                      get_logger=lambda: types.SimpleNamespace(info=lambda *_: None))
    still = types.SimpleNamespace(vx=0.0, vy=0.0)

    def sigma():
        ahead, aside = n._model_variance(still, 1.0, rates=(0.05, 0.0), tile_height=1.0)
        assert aside == 0.0, 'a pitch does not move the picture sideways'
        return math.sqrt(ahead)

    assert sigma() == pytest.approx(0.05)
    for t in np.arange(0.0, 15.0, 0.033):
        r = 0.05 * math.sin(4.0 * t)
        n._watch_turn(types.SimpleNamespace(vx=0.02 * r, vy=0.1 * r), 1.0, float(t), (r, r))
    assert sigma() == pytest.approx(0.05 * FLOOR)


def test_the_lens_below_the_gyro_is_motion_and_not_a_bad_correction():
    """119 mm below it and 0.35 m over the floor, a right correction leaves a third of every turn in."""
    from arati_vision.flow.flow_checks import FlowChecksMixin
    said = []
    n = FlowChecksMixin()
    n.__dict__.update(_gx=-1.0, _gy=-1.0, _lens_below_gyro=0.119, get_logger=lambda: types.SimpleNamespace(
        info=said.append, warning=lambda text: pytest.fail(text)))
    for t in np.arange(0.0, 15.0, 0.033):
        p, r = 0.05 * math.sin(4.0 * t), 0.05 * math.sin(3.0 * t + 1.0)
        n._watch_turn(types.SimpleNamespace(vx=0.119 * p, vy=-0.119 * r), 0.35, float(t), (p, r))
    assert n._pitch_left.residual(FLOOR) == n._roll_left.residual(FLOOR) == FLOOR
    assert said and 'it works' in said[0]
