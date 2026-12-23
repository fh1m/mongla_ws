"""A prop standing on the floor is not the floor, however much of the picture it fills."""
import numpy as np
import pytest

from arati_vision.flow.flow_math import solve_planar_motion
from arati_vision.flow.flow_velocity import flow_velocity
from arati_vision.flow.two_planes import floor_motion
from test_flow_runtime_contracts import _Node

C = dict(cx=320., cy=180.)
FLOOR, PROP = np.array([12., 16.]), np.array([12., 16.]) / (1 - .3 / 1.2)      # 30 cm tall, seen from 1.2 m


def _view(shares, rng=None, noise=.15, n=100):
    """Tracks over the picture, `shares` = [(how many of the n, their shift)]."""
    rng = rng or np.random.default_rng(3)
    a = rng.uniform([20, 20], [620, 340], (n, 2))
    shift = np.concatenate([np.tile(s, (k, 1)) for k, s in shares])
    return a, a + shift + rng.normal(0, noise, a.shape), np.ones(n)


@pytest.mark.parametrize('on_prop', [30, 50, 70])
def test_the_floor_is_measured_whichever_holds_more_points(on_prop):
    a, b, st = _view([(on_prop, PROP), (100 - on_prop, FLOOR)])
    got = floor_motion(a, b, st, .1, **C)
    assert (got.dx_px, got.dy_px) == pytest.approx(tuple(FLOOR), abs=.2)
    if on_prop == 70:                           # what the single fit follows, and it looks fine
        old = solve_planar_motion(a, b, st, .1, **C)
        assert old.ok and old.dy_px > 1.25 * FLOOR[1] and old.residual_px < .5


def test_it_says_nothing_about_a_view_that_is_not_two_planes():
    rng = np.random.default_rng(5)
    assert floor_motion(*_view([(100, FLOOR)]), .1, **C) is None
    # Specks on the glass do not move with the floor.
    assert floor_motion(*_view([(65, FLOOR), (35, [.3, 0.])]), .1, **C) is None
    # A shoal or a sheet of light goes its own way.
    assert floor_motion(*_view([(65, FLOOR), (35, [-9., 8.])]), .1, **C) is None
    # Rubble: every height between the two.
    a = rng.uniform([20, 20], [620, 340], (100, 2))
    b = a + FLOOR * rng.uniform(1., 1.6, (100, 1)) + rng.normal(0, .15, a.shape)
    assert floor_motion(a, b, np.ones(100), .1, **C) is None


def test_a_pitching_hull_does_not_swap_floor_and_prop():
    """Pitch shifts both alike, and can leave the floor with the longer shift in the picture."""
    turn = np.array([-30., -40.])
    a, b, st = _view([(60, PROP + turn), (40, FLOOR + turn)])
    got = floor_motion(a, b, st, .1, turn_px=turn, **C)
    assert (got.dx_px, got.dy_px) == pytest.approx(tuple(FLOOR + turn), abs=.2)
    wrong = floor_motion(a, b, st, .1, **C)
    assert wrong is None or wrong.dy_px == pytest.approx((PROP + turn)[1], abs=.2)


@pytest.mark.parametrize('top', [1., -1.])
def test_the_node_takes_out_the_same_turn_as_the_speed_does(top):
    n = _Node()
    n._intr = n._refract = None
    n._f_px, n._gx, n._gy, n._picture_sign = 700., -1.1, -1.02, top
    n._rate_buf = [(k * .02, .11, -.07) for k in range(20)]
    n._window = lambda t, dt: (t - dt, t)
    turn = n._turn_px(.3, .12)
    assert abs(turn[0]) > 3 and abs(turn[1]) > 3
    v = flow_velocity(top * turn[0], top * turn[1], .12, f_px=700., height_m=1.,
                      pitch_rate=-top * n._gy * .11, roll_rate=-top * n._gx * -.07,
                      rot_fraction_max=1e9, min_net_flow_px=0.)
    assert (v.vx, v.vy) == pytest.approx((0., 0.), abs=1e-6)
    assert n._turn_px(None, .12) is None


def test_the_node_measures_the_floor_and_counts_it():
    n = _Node()
    n._intr = n._refract = None
    n._undistort, n._use_planar, n._ransac_px, n._yaw_sign = False, True, 2., -1.
    n._f_px, n._gx, n._gy = 700., -1., -1.
    n._rate_buf = [(k * .02, 0., 0.) for k in range(20)]
    n._window = lambda t, dt: (t - dt, t)
    a, b, st = _view([(70, PROP), (30, FLOOR)])
    args = np.zeros((360, 640), np.uint8), b, st, .1, (1., 1.), 100, 0.
    flow, used, _ = n._planar_refit(*args, anchor_points=a, t=.3)
    assert flow == pytest.approx(tuple(FLOOR), abs=.2) and 25 <= used <= 32 and n._n_two_planes == 1
    n._floor_under_objects = False
    flow, _, _ = n._planar_refit(*args, anchor_points=a, t=.3)
    assert flow[1] > 1.25 * FLOOR[1]
