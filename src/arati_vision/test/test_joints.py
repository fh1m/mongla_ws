"""The speed read from the joints between tiles, and the bend a turn puts in a picture.

The floor here is drawn through a pinhole that slides, rocks and turns by known amounts, so
every answer has a truth. measured-bars §160 has the scores over the real arena's floor.
"""
import math

import cv2
import numpy as np
import pytest

from arati_vision.flow.flow_math import solve_planar_motion, unbend
from arati_vision.flow.joints import Joints

F, C, HEIGHT, HZ = 685.0, (319.5, 179.5), 0.62, 30.0


def turned(ax, ay, yaw=0.0):
    """The camera's axes on the floor's: `ax` and `ay` are the shift of the picture, rad."""
    a = cv2.Rodrigues(np.array([0.0, -ax, 0.0]))[0] @ cv2.Rodrigues(np.array([ay, 0.0, 0.0]))[0]
    return a @ cv2.Rodrigues(np.array([0.0, 0.0, -yaw]))[0]


def floor_at(pose):
    """Where each pixel's ray meets the floor, m."""
    (x, y), r = pose
    u, v = np.meshgrid((np.arange(640) - C[0]) / F, (np.arange(360) - C[1]) / F)
    ray = np.stack([u, v, np.ones_like(u)], -1) @ r.T
    return x + HEIGHT * ray[..., 0] / ray[..., 2], y + HEIGHT * ray[..., 1] / ray[..., 2]


def tiles(pose, light=0.0, joints=0.35, noise=None, pitch=0.266, wide=0.008, plain=150.0):
    """A floor of plain 27 cm tiles with 8 mm joints, and soft patches of light at `light`."""
    x, y = floor_at(pose)
    near = np.minimum(*[np.abs((a + 0.03) % pitch - pitch / 2) for a in (x, y)])
    img = plain * (1.0 - joints * np.clip((wide / 2 + 0.0005 - near) / 0.001, 0, 1))
    img *= 1.0 + 0.25 * np.sin(23 * (x - light)) * np.sin(19 * y + 5 * (x - light))
    if noise is not None:
        img += noise.normal(0, 2.0, img.shape)
    return np.clip(cv2.GaussianBlur(img.astype(np.float32), (0, 0), 0.7), 0, 255).astype(np.uint8)


def ride(speed=(0.0, 0.0), rock=0.0, yaw=0.0, frames=24, start=(0.0, 0.0), creases=False, **floor):
    """(readings, their truth): the picture's shift at its middle over each window, px."""
    dice, where = np.random.default_rng(3), []

    def pose(t):
        return ((start[0] + speed[0] * t, start[1] + speed[1] * t),
                turned(rock * math.sin(5.0 * t), rock * math.sin(3.8 * t + 1.0), yaw * t))

    def turn_px(t0, t):
        z = pose(t)[1].T @ pose(t0)[1] @ (0.0, 0.0, 1.0)
        return F * z[0] / z[2], F * z[1] / z[2]

    reader = Joints(0.12, light=creases)
    for k in range(frames):
        t = k / HZ
        picture = tiles(pose(t), noise=dice, **{n: f(t) if callable(f) else f for n, f in floor.items()})
        got = reader.step(picture, t, (F, F), C, turn_px, lambda t0, t1: -yaw * (t1 - t0), HEIGHT)
        if got is not None:
            mid = pose((got.t0 + t) / 2)[1]
            d = mid.T @ (*(np.array(speed) * (t - got.t0)), 0.0)
            where.append((np.array(got[:2]), -F * d[:2] / HEIGHT + turn_px(got.t0, t)))
    return where


@pytest.mark.parametrize('speed, rock, yaw, least', [
    ((0.0, 0.0), 0.026, 0.0, 17), ((0.3, 0.0), 0.0, 0.0, 17), ((0.1, -0.2), 0.026, 0.0, 17),
    ((-0.2, 0.1), 0.026, 0.15, 11)])       # here the only joint across leaves the picture for a while
def test_big_plain_tiles_give_the_speed(speed, rock, yaw, least):
    got = ride(speed, rock, yaw)
    assert len(got) >= least, 'silent over the floor it is for'
    off = [np.hypot(*(said - true)) for said, true in got]
    assert np.percentile(off, 90) < 1.0, f'{np.round(off, 2)} px off'       # 0.7 cm/s


def test_one_crossing_cannot_trade_growth_for_a_shift():
    """A crossing looks the same grown round itself: 11 px wrong at a match of 0.95, before it was told the growth."""
    got = ride((0.15, 0.1), 0.026, pitch=1.0, start=(0.35, 0.38))
    assert len(got) >= 12
    assert np.percentile([np.hypot(*(said - true)) for said, true in got], 90) < 1.5


def test_the_light_creases_of_a_dark_sheet_give_the_speed():
    sheet = dict(pitch=0.6, joints=-0.10, plain=60.0, start=(0.15, 0.18))
    got = ride((0.15, 0.1), 0.02, creases=True, **sheet)
    assert len(got) >= 12
    assert np.percentile([np.hypot(*(said - true)) for said, true in got], 90) < 3.0       # 2 cm/s
    assert ride((0.15, 0.1), 0.02, **sheet) == [], 'the reader of dark joints has nothing here'


def test_it_finds_the_shift_from_a_wrong_guess():
    """The finer pass once added the first one's correction again, and gave back the guess."""
    reader, picture = Joints(0.12), tiles(((0.0, 0.0), np.eye(3)))
    reader._f, reader._c = np.array([F, F]) / 2, np.array([159.5, 89.5])
    soft, seen = reader._soft(reader.lines(picture))
    got = reader._fit(reader._prepare(soft), seen, (3.0, -2.0, 0.0, 0.0), np.zeros(2))
    assert np.abs(got[:2]).max() < 0.05


def test_moving_light_does_not_pull_it():
    off = [np.hypot(*(said - true)) for said, true in ride((0.1, 0.1), light=lambda t: 0.4 * t)]
    assert len(off) >= 17 and max(off) < 1.0


def test_light_with_no_joints_is_not_a_floor():
    assert ride((0.1, 0.1), joints=0.0, light=lambda t: 0.4 * t) == []


def test_a_fine_mosaic_is_left_to_the_others():
    """One repeat off looks the same there, and it read 37 cm/s wrong."""
    assert ride((0.3, 0.0), pitch=0.025, wide=0.003) == []


def test_one_joint_does_not_say_how_far_along_it():
    reader, said = Joints(0.12), []
    for k in range(12):
        picture = np.full((360, 640), 150, np.uint8)
        picture[:, 300 + 2 * k:306 + 2 * k] = 100
        said.append(reader.step(picture, k / HZ, (F, F), C, lambda *_: (0.0, 0.0), lambda *_: 0.0))
    assert said == [None] * 12


def test_a_turn_with_its_bend_out_is_one_shift():
    """Without `unbend` a tilt about the lens reads long, more sideways than ahead: it was taken for the mount's gain."""
    dice = np.random.default_rng(0)
    p = dice.uniform((0, 0), (640, 360), (300, 2))
    ray = np.c_[(p - C) / F, np.ones(300)] @ turned(0.04, 0.0)
    q, true = ray[:, :2] / ray[:, 2:] * F + C, F * math.tan(0.04)
    raw = solve_planar_motion(p, q, None, 0.12, cx=C[0], cy=C[1])
    flat = solve_planar_motion(p, unbend(p, q, (true, 0.0), (F, F), C), None, 0.12, cx=C[0], cy=C[1])
    assert raw.dx_px / true > 1.015
    assert flat.dx_px / true == pytest.approx(1.0, abs=0.002)
