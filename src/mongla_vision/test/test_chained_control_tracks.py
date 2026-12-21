"""The control flow tracks through frames, not in one jump (ChainedTracks).

A one-jump LK over the 0.12 s baseline moved the image 55 px at 0.5 m/s and
0.8 m; on a fine floor texture the pyramid settled on a coherent wrong match
that passed every gate (tools/studies/synthetic_floor.py: 95 % of pairs wrong
and accepted on a grain floor). Chained through 30 Hz frames: none.
"""
import cv2
import numpy as np
import pytest

from mongla_vision.flow.flow_constants import _LK_PARAMS
from mongla_vision.flow.flow_features import ChainedTracks, detect_corners
from mongla_vision.flow.flow_math import robust_flow


def _floor(seed=3):
    rng = np.random.default_rng(seed)
    g = cv2.GaussianBlur(rng.normal(0, 1, (900, 1400)).astype(np.float32), (0, 0), 2.0)
    return (128 + g * (6 / g.std())).astype(np.float32)


def _frame(floor, x, y):
    m = np.float32([[1, 0, x], [0, 1, y]])
    return np.clip(cv2.warpAffine(floor, m, (640, 360), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP),
                   0, 255).astype(np.uint8)


def _one_jump(a, b, pts):
    nxt, st, _ = cv2.calcOpticalFlowPyrLK(a, b, pts, None, **_LK_PARAMS)
    return robust_flow(pts, nxt, st, min_tracks=20)


@pytest.mark.parametrize('shift', [(0.0, 55.0), (-40.0, 30.0)])
def test_a_large_shift_is_measured_when_chained(shift):
    floor = _floor()
    x0, y0 = 300.0, 200.0
    steps = 4                                        # 0.12 s at 30 Hz
    frames = [_frame(floor, x0 - shift[0] * k / steps, y0 - shift[1] * k / steps)
              for k in range(steps + 1)]
    pts = detect_corners(frames[0], want=80)
    tr = ChainedTracks(frames[0], pts, 0.0)
    for f in frames[1:]:
        tr.step(f, _LK_PARAMS, 2.0)
    a, b, st = tr.pairs()
    assert tr.alive >= 20
    got = robust_flow(a, b, st, min_tracks=20)
    assert got == pytest.approx(shift, abs=0.2)


def test_the_one_jump_it_replaces_fails_here():
    """Keeps the test honest: the case above is one the old path got wrong."""
    floor = _floor()
    a, b = _frame(floor, 300, 200), _frame(floor, 300, 145)
    pts = detect_corners(a, want=80)
    got = _one_jump(a, b, pts)
    assert got is None or abs(got[1] - 55.0) > 5.0


def test_a_point_lost_once_stays_lost():
    floor = _floor()
    a = _frame(floor, 300, 200)
    pts = detect_corners(a, want=80)
    tr = ChainedTracks(a, pts, 0.0)
    tr.step(np.zeros_like(a), _LK_PARAMS, 2.0)      # a blank frame: nothing tracks
    lost = tr.alive
    tr.step(a, _LK_PARAMS, 2.0)                     # the texture back: still lost
    assert tr.alive == lost < len(pts)
