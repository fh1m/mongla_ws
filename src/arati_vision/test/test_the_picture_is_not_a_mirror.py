"""Which way the floor moves in the picture, from a camera drawn in 3D.

The tests this replaces as the authority drew the picture with the same formula
the node inverts, so a mirrored sideways axis passed all of them (BUGS B-170).
Here a pinhole camera is placed in the hull by a proper rotation and moved, and
nothing about image axes is assumed beyond that.
"""
import math

import cv2
import numpy as np
import pytest

from arati_vision.flow.flow_constants import _GYRO_GAIN_X_DEFAULT, _GYRO_GAIN_Y_DEFAULT
from arati_vision.flow.flow_velocity import flow_velocity, picture_sign
from arati_vision.flow.pool_lines import detect
from arati_vision.flow.tile_grating import measure

F, H, DT = 500.0, 1.0, 0.1
# Camera axes in body FRD, one per column: image x, image y, the lens.
BOW_UP = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
STERN_UP = BOW_UP @ np.diag([-1., -1., 1.])


def _body(roll, pitch, yaw):
    c, s = math.cos, math.sin
    return (np.array([[c(yaw), -s(yaw), 0], [s(yaw), c(yaw), 0], [0, 0, 1.]])
            @ np.array([[c(pitch), 0, s(pitch)], [0, 1, 0], [-s(pitch), 0, c(pitch)]])
            @ np.array([[1, 0, 0], [0, c(roll), -s(roll)], [0, s(roll), c(roll)]]))


def _pixel(cam, pos=(0., 0., 0.), roll=0., pitch=0., yaw=0.):
    """Where the floor point under the start appears, from the image centre."""
    q = cam.T @ _body(roll, pitch, yaw).T @ (np.array([0., 0., H]) - pos)
    return F * q[:2] / q[2]


@pytest.mark.parametrize('cam,gain', [(BOW_UP, -1.0), (STERN_UP, 1.0)])
@pytest.mark.parametrize('v', [(.2, 0.), (-.2, 0.), (0., .2), (0., -.2), (.15, -.1)])
@pytest.mark.parametrize('turn', [(0., 0.), (.3, 0.), (0., -.25)])
def test_every_direction_reads_as_itself_in_body_axes(cam, gain, v, turn):
    assert np.linalg.det(cam) == pytest.approx(1.0)          # a camera, not a mirror
    roll, pitch = turn
    dx, dy = _pixel(cam, (v[0] * DT, v[1] * DT, 0.), roll * DT, pitch * DT) - _pixel(cam)
    top = picture_sign(gain, gain)
    r = flow_velocity(top * dx, top * dy, DT, f_px=F, height_m=H,
                      pitch_rate=-top * gain * pitch, roll_rate=-top * gain * roll,
                      rot_fraction_max=10.)
    assert r.ok, r.reason
    assert (r.vx, r.vy) == pytest.approx(v, abs=0.003)


def test_gains_that_no_mount_can_give_are_refused():
    assert picture_sign(_GYRO_GAIN_X_DEFAULT, _GYRO_GAIN_Y_DEFAULT) == 1.0
    assert picture_sign(0.0, 0.0) == 1.0
    with pytest.raises(ValueError, match='opposite signs'):
        picture_sign(1.1, -1.0)


def _floor_seen(yaw_deg, lane):
    """A tiled or lane-lined floor under a level hull at heading `yaw_deg`."""
    h, w = 480, 640
    y, x = np.mgrid[0:h, 0:w].astype(np.float64)
    rays = np.stack([(x - w / 2) / 1028., (y - h / 2) / 1028., np.ones_like(x)], -1)
    p = rays @ (_body(0., 0., math.radians(yaw_deg)) @ BOW_UP).T * 0.8     # north, east
    if lane:
        g = np.where(np.abs(p[..., 1]) < .03, 60., 200.)
    else:
        g = np.where((np.mod(p[..., 0], .05) < .004) | (np.mod(p[..., 1], .05) < .004), 120., 200.)
    g = cv2.GaussianBlur(g, (5, 5), 0) + np.random.default_rng(0).normal(0, 3, g.shape)
    return g.clip(0, 255).astype(np.uint8)


@pytest.mark.parametrize('lane,period', [(False, 90.), (True, 180.)])
def test_a_turn_to_starboard_raises_the_floor_heading(lane, period):
    def read(yaw):
        g = detect(_floor_seen(yaw, lane)) if lane else measure(_floor_seen(yaw, lane))
        assert g is not None
        return g.heading_deg()
    start = read(20.)
    for turn in (3., 8., -8.):
        got = (read(20. + turn) - start + period / 2) % period - period / 2
        assert got == pytest.approx(turn, abs=0.5)
