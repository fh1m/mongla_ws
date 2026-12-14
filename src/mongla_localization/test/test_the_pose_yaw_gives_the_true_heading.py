"""Which way TargetPose.yaw_deg points, settled from the pool down (bead 8uv.1).

The message said + means the prop's normal points right; the solver gives the
opposite, and a heading anchor on the wrong one is out by twice the angle.
Nothing here uses either convention: a prop faces a known compass bearing, a
hull stands at a known place and heading, and the prop's corners are projected
into its camera. The anchor must give that heading back.
"""
import math

import numpy as np
import pytest

from mongla_localization.heading_anchor import absolute_heading

pose = pytest.importorskip('mongla_vision.anchor.pose')
pytest.importorskip('cv2')

K = np.array([[800.0, 0, 640], [0, 800.0, 360], [0, 0, 1]])
HALF_W, HALF_H = 0.6, 0.3


def unit(bearing_deg):
    """Compass bearing -> (east, north)."""
    b = math.radians(bearing_deg)
    return np.array([math.sin(b), math.cos(b)])


def look(facing, heading, distance=2.5):
    """The solver's answer for a prop facing `facing`, seen from a hull at `heading`."""
    prop = np.array([0.0, 0.0])
    hull = prop - distance * unit(heading)            # it looks straight at the prop's centre
    forward, right = unit(heading), unit(heading + 90.0)
    # Seen by someone standing in front of it, the prop's own right-hand side.
    side = unit(facing - 90.0)
    obj, img = [], []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        at = prop + sx * HALF_W * side - hull
        z, x, y = at @ forward, at @ right, sy * HALF_H            # y is down
        obj.append((sx * HALF_W, sy * HALF_H, 0.0))
        img.append((K[0, 0] * x / z + K[0, 2], K[1, 1] * y / z + K[1, 2]))
    return pose.solve_pnp(obj, img, K)


@pytest.mark.parametrize('facing', [0.0, 75.0, 200.0, 330.0])
@pytest.mark.parametrize('off', [-35.0, -12.0, 12.0, 35.0])
def test_the_anchor_gives_back_the_heading_the_hull_really_has(facing, off):
    heading = (facing + 180.0 + off) % 360.0
    got = look(facing, heading)
    assert got.ok, got.reason
    err = (absolute_heading(got.yaw_deg, facing) - heading + 180.0) % 360.0 - 180.0
    assert abs(err) < 0.5, (got.yaw_deg, err)


def test_plus_means_the_face_is_turned_to_our_left():
    # We look south at a prop that faces 20 deg east of north: east is our left.
    assert look(20.0, 180.0).yaw_deg == pytest.approx(20.0, abs=0.5)
