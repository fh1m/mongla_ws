"""Boundaries on the camera and flow paths (issues #300 #384 #414 #425)."""
import math

import numpy as np
import pytest

from mongla_vision import config, optics
from mongla_vision.flow.floor_read import lane_axis
from mongla_vision.flow.flow_velocity import flow_velocity


@pytest.mark.parametrize('bad', [float('nan'), float('inf')])
def test_a_nonfinite_dispersion_is_not_coherent_flow(bad):
    kw = dict(f_px=600.0, height_m=1.0)
    assert flow_velocity(8.0, 0.0, 0.05, dispersion_px=1.0, **kw).ok      # control
    got = flow_velocity(8.0, 0.0, 0.05, dispersion_px=bad, **kw)
    assert not got.ok


def test_editing_a_returned_profile_does_not_change_the_next_lookup():
    """Issue #384: the nested `controls` mapping was shared between lookups."""
    name = next(n for n, p in config.CAMERA_PROFILES.items() if 'controls' in p)
    first = config.get_profile(name)
    before = dict(config.get_profile(name)['controls'])
    first['controls']['auto_exposure'] = -999
    assert config.get_profile(name)['controls'] == before


def _small_centre_in_full(w, h, d):
    """Where cv2.resize(fx=1/d) puts the small frame's centre, in full pixels."""
    ws, hs = int(round(w / d)), int(round(h / d))
    return (ws * 0.5 + 0.5) * d - 0.5, (hs * 0.5 + 0.5) * d - 0.5


@pytest.mark.parametrize('size', [(640, 320), (640, 480), (1280, 720), (641, 361)])
def test_the_lane_offset_uses_the_size_resize_actually_makes(size):
    """Issue #414: 320/3 rounds UP to 107 rows; integer division said 106."""
    import cv2
    w, h = size
    small = cv2.resize(np.zeros((h, w), np.uint8), None, fx=1 / 3, fy=1 / 3,
                       interpolation=cv2.INTER_AREA)
    assert small.shape == (int(round(h / 3)), int(round(w / 3)))
    # A horizontal line (normal along +y) through the small frame's centre is
    # offset 0 there; in the full frame it lies at the small centre's y.
    _, off = lane_axis(0.0, 0.0, 3, size)
    cy = _small_centre_in_full(w, h, 3)[1]
    assert off == pytest.approx(cy - h * 0.5, abs=1e-9)


def test_a_changed_water_index_reaches_the_rectifier(monkeypatch):
    """Issue #425: the rectifier must read N_WATER when built, as the FOV helpers do."""
    K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
    monkeypatch.setattr(optics, 'N_WATER', 1.34)
    rect, _, _ = optics.rectifier_for(K, 'water', D=np.zeros(5))
    assert math.isclose(rect.n, 1.34)
