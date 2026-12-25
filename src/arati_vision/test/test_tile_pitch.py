"""The height read off two or more joints of big tiles (tile_pitch.py), where the truth is drawn.

Falsifiers: a joint hidden under a lane line must not double the height, and lines that no one
spacing explains must give nothing.
"""
import math
import types

import cv2
import numpy as np
import pytest

from arati_vision.flow.flow_floor import FlowFloorMixin
from arati_vision.flow.joints import Joints

F, W, H, TILE = 740.0, 640, 360, 0.25


def _floor(height, *, turn=0.0, shift=(0.03, 0.05), lane=None, skip=(), extra=(), long=None, seed=2):
    """A tiled floor `height` m below a level camera: joints 6 mm wide at 0.25 m, square."""
    y, x = np.mgrid[:H, :W]
    x, y = (x - (W - 1) / 2) / F * height, (y - (H - 1) / 2) / F * height
    c, s = math.cos(turn), math.sin(turn)
    u, v = c * x + s * y + shift[0], -s * x + c * y + shift[1]
    im = np.full((H, W), 150.0)
    for at in (u, v):
        off = np.abs(at - np.round(at / TILE) * TILE)
        line = off < 0.003
        if at is u and long:                     # bricks `long` m long: every other row half a brick on
            row = np.floor(v / TILE) % 2 * long / 2
            line = np.abs(u + row - np.round((u + row) / long) * long) < 0.003
        elif at is u:
            for k in skip:
                line &= np.round(at / TILE) != k
            for e in extra:
                line |= np.abs(at - e) < 0.003
        im[line] = 100.0
    if lane:
        im[(v > lane[0]) & (v < lane[1])] = 80.0
    im = cv2.GaussianBlur(im, (0, 0), 1.0) + np.random.default_rng(seed).normal(0, 1.5, im.shape)
    return np.clip(im, 0, 255).astype(np.uint8)


def _read(im, height=1.0):
    return Joints().tiles(im, (F, F), ((W - 1) / 2, (H - 1) / 2), height)


@pytest.mark.parametrize('height', [0.62, 0.9, 1.2, 1.5])
@pytest.mark.parametrize('turn', [0.0, 0.3, -0.6])
def test_the_height_is_read_from_the_few_joints_in_view(height, turn):
    got = _read(_floor(height, turn=turn, shift=(0.12, 0.05)), height)      # two joints in view at the least
    assert got is not None
    assert got.height_m(F, TILE) == pytest.approx(height, rel=0.02)


def test_the_hulls_heading_is_the_grids_the_way_the_grating_says_it():
    """Turning right turns the floor left in the picture: the heading goes up."""
    for heading in (5.0, 30.0, 80.0):
        got = _read(_floor(1.0, turn=math.radians(-heading)))
        assert (got.heading_deg() - heading + 45) % 90 - 45 == pytest.approx(0.0, abs=0.3)


def test_a_joint_under_a_lane_line_does_not_double_the_height():
    got = _read(_floor(1.3, lane=(-0.05, 0.10)), 1.3)
    assert got is not None and got.height_m(F, TILE) == pytest.approx(1.3, rel=0.02)
    only = _floor(1.3, lane=(-0.05, 0.10), shift=(5.03, 0.05), skip=range(18, 23))
    assert _read(only, 1.3) is None              # the two each side of the lane are all there is


@pytest.mark.parametrize('long', [0.375, 0.5])
def test_tiles_laid_like_bricks_are_read_by_their_unbroken_joints(long):
    """The 2025 pool's floor. The joints across stop at every row, and are no spacing of the tile."""
    seen = [_read(_floor(h, long=long, turn=t, shift=(0.03 * k, 0.05 * k)), h)
            for k, (h, t) in enumerate([(1.1, 0.0), (1.3, 0.2), (1.5, 1.5), (1.5, 0.4)])]
    heights = [None if got is None else got.height_m(F, TILE) for got in seen]
    assert sum(h is not None for h in heights) >= 3
    assert all(h is None or h == pytest.approx(want, rel=0.02) for h, want in zip(heights, (1.1, 1.3, 1.5, 1.5)))


def test_lines_that_no_spacing_explains_say_nothing():
    assert _read(_floor(1.0, extra=(0.10, 0.17))) is None
    assert _read(_floor(1.3, skip=(0,)), 1.3) is None or \
        _read(_floor(1.3, skip=(0,)), 1.3).height_m(F, TILE) == pytest.approx(1.3, rel=0.02)
    bare = np.clip(np.random.default_rng(0).normal(150, 6, (H, W)), 0, 255).astype(np.uint8)
    assert _read(bare) is None


def _hull(monkeypatch, now, **more):
    monkeypatch.setattr('arati_vision.flow.flow_floor.time', types.SimpleNamespace(monotonic=lambda: now[0]))
    n = FlowFloorMixin()
    n.__dict__.update(_depth_m=-0.5, _depth_t=now[0], _lens_below_baro=0.0, _vz_down=lambda: 0.0, **more)
    return n


def test_the_depth_sensor_carries_the_height_between_reads(monkeypatch):
    """A lane line hid the joints for 25 s of a slow leg. Forgotten after ten, the floor was 1.3 to 2.0 m again,
    and the board gave nine legs up for its own doubt (simulated, measured-bars §168)."""
    now = [100.0]
    n = _hull(monkeypatch, now)
    n._moved(0.0, 100.0)
    n._keep_the_floor(1.4)
    for k in range(1, 301):                       # 30 s at 0.15 m/s
        n._moved(0.15, 100.0 + k / 10)
    now[0] = 130.0
    floor, sigma = n._floor_by_tiles()
    assert floor == pytest.approx(1.9) and 0.06 < sigma < 0.12, 'as unsure as 4.5 m of floor make it'
    n._gone += 40.0
    assert n._floor_by_tiles() is None            # another end of the pool
    n._tiles_floor, n._vz_down = None, lambda: 0.3
    n._depth_t = 130.0
    n._keep_the_floor(1.4)
    assert n._floor_by_tiles() is None            # going down, the depth is not this picture's


def test_the_way_covered_counts_every_moment_once_and_the_unseen_ones_too(monkeypatch):
    n = _hull(monkeypatch, [0.0])
    n._moved(0.2, 10.0)
    for t in (10.5, 10.5, 10.4, 11.0):            # two readers speak of the same moments
        n._moved(0.2, t)
    assert n._gone == pytest.approx(0.2)
    n._moved(0.0, 15.0)                           # nothing was said for 4 s: it may have gone anywhere
    assert n._gone >= 0.2 + 4 * 0.3


@pytest.mark.parametrize('height, good', [(1.0, True), (0.5, False), (2.4, False)])
def test_lines_that_are_not_the_tiles_do_not_move_the_floor(height, good):
    """0.5 m under a hull at 0.5 m would be a pool 1.0 m deep; this one is 1.3 to 2.0."""
    told = []
    n = FlowFloorMixin()
    n.__dict__.update(_depth_m=-0.5, _lens_below_baro=0.0, _pool_lo=1.3, _pool_hi=2.0, _tile_m=0.25,
                      get_logger=lambda: types.SimpleNamespace(warning=told.append))
    assert n._in_the_pool(height) is good and n._in_the_pool(height) is good
    assert len(told) == (not good), 'told once'
    n._pool_hi = math.nan
    assert n._in_the_pool(height), 'no range, nothing to compare with'
