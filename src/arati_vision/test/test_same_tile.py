"""On a floor that looks the same every few centimetres, a speed is never a tile off (measured-bars §162)."""
import math

import cv2
import numpy as np

from arati_vision.flow.same_tile import KEPT_S, SameTile, repeats

PX_PER_M = 742.0
TILE = 0.025 / 0.12 * PX_PER_M          # one 25 mm tile more in a 0.12 s window, px/s


def never():
    raise AssertionError('asked for nothing')


def test_the_first_speed_is_checked_on_two_close_pictures():
    tile = SameTile()
    assert not tile.takes(0.0, (100.0 + TILE, 0.0), PX_PER_M, lambda: (100.0, 0.0), never)
    assert not tile.knows(0.0)
    assert tile.takes(0.0, (102.0, 0.0), PX_PER_M, lambda: (100.0, 0.0), never)


def test_the_next_ones_follow_from_it_and_a_jump_is_checked_again():
    tile = SameTile()
    tile.sure(0.0, (100.0, 0.0))
    assert tile.takes(0.03, (110.0, 5.0), PX_PER_M, never, never)
    assert not tile.takes(0.06, (110.0 - TILE, 0.0), PX_PER_M, lambda: (112.0, 0.0), never)
    assert tile.takes(0.09, (300.0, 0.0), PX_PER_M, lambda: (290.0, 0.0), never), 'a real change of speed'
    assert not tile.knows(0.09 + 2 * KEPT_S)


def test_with_no_close_pictures_only_a_floor_that_does_not_repeat_is_taken():
    assert not SameTile().takes(0.0, (100.0, 0.0), PX_PER_M, lambda: None, lambda: True)
    assert SameTile().takes(0.0, (100.0, 0.0), PX_PER_M, lambda: None, lambda: False)


def test_a_mosaic_repeats_and_a_grain_does_not():
    y, x = np.mgrid[:360, :640]
    mosaic = 150 - 60 * ((x % 20 < 3) | (y % 20 < 3))
    grain = cv2.GaussianBlur(np.random.default_rng(1).normal(0, 1, (360, 640)), (0, 0), 2)
    reach = 0.06 * PX_PER_M
    assert repeats(mosaic.astype(np.uint8), reach)
    assert not repeats(np.clip(150 + 60 * grain / grain.std() / 3, 0, 255).astype(np.uint8), reach)


def test_the_guess_is_the_last_speed_while_it_is_fresh():
    tile = SameTile()
    assert math.hypot(*tile.guess(0.0, 0.1)) == 0.0
    tile.sure(0.0, (50.0, -20.0))
    assert np.allclose(tile.guess(0.0, 0.1), (5.0, -2.0))
    assert math.hypot(*tile.guess(1.0, 1.1)) == 0.0
