"""The host's prediction of a cut demand, against the board's own allocator.

`mongla_control.allocation` decides what a vision frame asks for by predicting
what the board will deliver. Here the firmware's `allocator.cpp` is the truth:
compiled from the pinned commit, on FRAME_CLASS 4, the frame the vehicle flies.
"""
import itertools
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / 'src' / 'mongla_control')]

from control_bench import Board                                    # noqa: E402
from mongla_control.allocation import DEMAND_AXES, allocate, prioritise  # noqa: E402

FRAME = 4
LEVELS = (-1.0, -0.35, 0.0, 0.6, 1.0)
SWEEP = [dict(zip(DEMAND_AXES, v)) for v in itertools.product(LEVELS, repeat=6)]


@pytest.fixture(scope='module')
def board():
    return Board()


def test_the_predicted_cut_is_the_boards_cut(board):
    cut = 0
    for demand in SWEEP:
        truth = board.frame_scale(FRAME, **demand)
        cut += truth < 1.0
        assert allocate(**demand).scale == pytest.approx(truth, abs=1e-4), demand
    assert 0.2 * len(SWEEP) < cut < len(SWEEP), 'the sweep must hold both kinds'


def test_a_fitted_demand_is_one_the_board_does_not_cut(board):
    """If it still cut it, every axis would lose, yaw and depth included."""
    for demand in SWEEP:
        assert board.frame_scale(FRAME, **prioritise(demand)) == pytest.approx(
            1.0, abs=1e-4), demand


def test_the_fit_keeps_yaw_that_the_board_would_have_cut(board):
    for demand in SWEEP:
        if board.frame_scale(FRAME, **demand) < 1.0:
            assert prioritise(demand)['yaw'] == pytest.approx(demand['yaw'], abs=1e-9), demand
