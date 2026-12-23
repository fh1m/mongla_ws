"""A turn says where the lens sits, on turns whose answer was chosen first."""
import math

import numpy as np

from arati_control.camera_arm import MAX_SIGMA_M, ArmFit

ARM = (0.11, -0.06)                       # ahead, right of the turning point, m


def turn(deg, current=(0.06, -0.03), sd=0.0, rng=None, stop_after=False, down=0.0, pitch=0.0):
    """(t, vx, vy, yaw, p, q, r) at 30 Hz through one turn at 45 deg/s, 0.4 s ramps."""
    T, R = abs(deg) / 45 + 0.4, math.copysign(math.radians(45), deg)
    out, yaw = [], 1.0
    for t in np.arange(-0.5, T + 0.5, 1 / 30):
        r = R * float(np.clip(min(t, T - t) / 0.4, 0, 1))
        yaw += r / 30
        n, e = (0.0, 0.0) if stop_after and not 0 <= t <= T else current
        c, s = math.cos(yaw), math.sin(yaw)
        a, b = rng.normal(0, sd, 2) if rng is not None else (0.0, 0.0)
        out.append((t, n * c + e * s - r * ARM[1] + pitch * down + a,
                    -n * s + e * c + r * ARM[0] + b, yaw, 0.0, pitch, r))
    return out


def test_turns_with_different_currents_give_the_one_offset():
    fit = ArmFit()
    for deg, cur in ((90, (0.06, -0.03)), (-120, (-0.1, 0.02)), (90, (0.0, 0.08))):
        assert fit.add_turn(turn(deg, cur))
    got = fit.result()
    assert got.sure and got.turns == 3
    assert abs(got.ahead_m - ARM[0]) < 1e-3 and abs(got.right_m - ARM[1]) < 1e-3


def test_a_noisy_short_turn_is_not_an_answer_until_enough_turns_add_up():
    rng, fit = np.random.default_rng(1), ArmFit()
    fit.add_turn(turn(90, sd=0.02, rng=rng))
    assert not fit.result().sure and 'not measured yet' in str(fit.result())
    for _ in range(24):
        fit.add_turn(turn(90, sd=0.02, rng=rng))
    got = fit.result()
    assert got.sure and got.sigma_m <= MAX_SIGMA_M
    assert math.hypot(got.ahead_m - ARM[0], got.right_m - ARM[1]) < 0.01


def test_a_board_that_holds_its_point_around_the_turn_does_not_bend_the_answer():
    fit = ArmFit()
    fit.add_turn(turn(180, (0.1, 0.0), stop_after=True))
    got = fit.result()
    assert math.hypot(got.ahead_m - ARM[0], got.right_m - ARM[1]) < 0.005


def test_a_pitch_during_the_turn_is_taken_out_with_the_height_of_the_lens():
    fit = ArmFit()
    fit.add_turn(turn(180, down=0.12, pitch=0.2), down_m=0.12)
    got = fit.result()
    assert abs(got.ahead_m - ARM[0]) < 1e-3 and abs(got.right_m - ARM[1]) < 1e-3


def test_no_turn_no_answer():
    fit = ArmFit()
    assert not fit.add_turn([])
    assert not fit.add_turn([(k / 30, 0.1, 0.0, 1.0, 0.0, 0.0, 0.0) for k in range(60)])
    assert not fit.add_turn([(k / 30, math.nan, 0.0, 1.0, 0.0, 0.0, 0.5) for k in range(60)])
    assert fit.result() is None
