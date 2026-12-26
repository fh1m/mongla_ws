"""The drums on their mat, from their box: the corners of the real thing put through the lens and the port, whatever way it lies and the hull
leans, come back as where its middle is."""
import math

import cv2
import numpy as np
import pytest

from arati_vision.box_place import lying, on_the_floor
from arati_vision.optics import rectifier_for

K, D = [[851.2, 0, 675.4], [0, 858.1, 290.3], [0, 0, 1]], [-.36, .143, .0066, -.0013, -.035]
RECT, K_RECT, _ = rectifier_for(K, 'water', D)
N = 1.333


def _seen(points, height, roll, pitch):
    """Pixels of level points (ahead, right, above the floor) from a lens `height` above it."""
    p = np.array(points, float)
    level = np.column_stack([p[:, 0], p[:, 1], height - p[:, 2]])
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    body = level @ (np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    ray = body[:, 1:] / body[:, :1]
    r = np.hypot(*ray.T)
    s = N * np.sin(np.arctan(r))
    ray = ray * (s / np.sqrt(1 - s * s) / np.maximum(r, 1e-9))[:, None]
    return cv2.projectPoints(np.column_stack([ray, np.ones(len(ray))]), np.zeros(3), np.zeros(3), np.array(K), np.array(D))[0][:, 0]


@pytest.mark.parametrize('roll, pitch', [(0, 0), (4, 0), (0, 3), (-3, -4)])
def test_a_point_of_the_floor_comes_back_whatever_the_lean(roll, pitch):
    r, p = math.radians(roll), math.radians(pitch)
    (u, v), = _seen([(5., 1.2, 0.)], 1.4, r, p)
    assert on_the_floor(RECT, K_RECT, u, v, 1.4, r, p) == pytest.approx((5., 1.2), abs=.03)
    assert on_the_floor(RECT, K_RECT, 640., 40., 1.4, 0., 0.) is None          # up there is no floor


def _mat(ahead, right, turned, height=1.4, roll=0., pitch=math.radians(2)):
    """The box a detector draws round what of the mat and its drums is in the picture, and whether it is all of it."""
    c, s = math.cos(math.radians(turned)), math.sin(math.radians(turned))
    at = np.array([(ahead + c * x - s * y, right + s * x + c * y, z) for x, y, z in
                   [(i, j, 0.) for i in np.linspace(-1, 1, 5) for j in np.linspace(-4, 4, 33)]
                   + [(i, j, .3) for i in (-.3, .3) for j in (-3.3, -2.7, -1, 1, 2.7, 3.3)]])
    ahead_of = (at[:, 0] > .5) & (np.abs(at[:, 1]) < .55 * at[:, 0])         # nothing further aside is in the picture, and the lens folds there
    px = _seen(at[ahead_of], height, roll, pitch)
    px = px[(px[:, 0] > 0) & (px[:, 0] < 1280) & (px[:, 1] > 0) & (px[:, 1] < 720)]
    (x0, y0), (x1, y1) = px.min(0), px.max(0)
    return ((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0), len(px) == len(at)


@pytest.mark.parametrize('ahead, right', [(7., 0.), (9., 1.), (11., -2.), (14., 0.)])
@pytest.mark.parametrize('turned', [0, 45, 90])
def test_the_middle_of_the_mat_is_found_whichever_way_it_lies(ahead, right, turned):
    box, whole = _mat(ahead, right, turned)
    got, true = lying(RECT, K_RECT, box, 1.4, 0., math.radians(2), .3), math.hypot(ahead, right)
    assert abs(got.range_m - true) < 2 * got.sd_m and got.sd_m < .3 * true
    if whole:
        assert abs(got.range_m - true) < .15 * true and abs(got.bearing - math.atan2(right, ahead)) < .12


def test_a_degree_of_lean_nobody_knows_of_is_inside_what_it_says_of_itself():
    box, _ = _mat(11., 0., 90)
    for wrong in (-1., 1.):
        got = lying(RECT, K_RECT, box, 1.4, 0., math.radians(2 + wrong), .3)
        assert abs(got.range_m - 11.) < 2.5 * got.sd_m
