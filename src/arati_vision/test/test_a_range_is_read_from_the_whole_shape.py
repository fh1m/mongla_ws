"""A box's range comes from the thing's width AND its height, each as good as its pixels."""
import math

import pytest

from arati_vision.box_place import EDGE_SD_PX, box_place
from arati_vision.target_geometry import height_for, width_for

F = 1134.0
K = [[F, 0.0, 640.0], [0.0, F, 360.0], [0.0, 0.0, 1.0]]


def _box(far, wide, tall, x=640.0, y=360.0):
    return x, y, F * wide / far, F * tall / far


def test_a_thin_pole_is_placed_by_its_height():
    """5 m from a bump flare one pixel of its width is 1.4 m of range, one of its height 3 cm."""
    x, y, w, h = _box(5.0, .016, .84)
    alone = box_place(None, K, (x, y, w + 1.0, h), .016)
    both = box_place(None, K, (x, y, w + 1.0, h), .016, .84, 720.0)
    assert abs(alone.range_m - 5.0) > 1.0
    assert both.range_m == pytest.approx(5.0, abs=.05)
    assert both.sd_m < .25 * alone.sd_m


def test_a_gate_turned_away_is_not_read_as_further():
    x, y, w, h = _box(6.0, 1.5 * math.cos(math.radians(35)), 1.5)
    assert box_place(None, K, (x, y, w, h), 1.5).range_m > 7.0
    assert box_place(None, K, (x, y, w, h), 1.5, 1.5, 720.0).range_m == pytest.approx(6.0, rel=.05)


@pytest.mark.parametrize('y, picture', [(80.0, 720.0), (650.0, 720.0), (360.0, 0.0)])
def test_a_height_that_is_cut_off_or_unknown_says_nothing(y, picture):
    box = (640.0, y, F * 1.5 / 5.0, 200.0)          # a height that would read 8.5 m
    assert box_place(None, K, box, 1.5, 1.5, picture).range_m == pytest.approx(5.0)


def test_what_it_says_of_itself_is_what_it_is_wrong_by():
    """Boxes with edges that err by EDGE_SD_PX: three in ten outside one sigma, not half of them."""
    import random
    rnd, out, n = random.Random(4), 0, 4000
    for _ in range(n):
        far = rnd.uniform(2.5, 14.0)
        x, y, w, h = _box(far, .60, .84)
        got = box_place(None, K, (x, y, max(1.0, w * (1 + rnd.gauss(0, .06)) + rnd.gauss(0, EDGE_SD_PX)),
                                  h * (1 + rnd.gauss(0, .03)) + rnd.gauss(0, EDGE_SD_PX)), .60, .84, 720.0)
        out += abs(got.range_m - far) > got.sd_m
    assert .25 < out / n < .40


def test_nothing_known_of_its_size_is_no_place():
    assert box_place(None, K, _box(5.0, 1.0, 1.0), math.nan) is None


def test_the_things_that_stand_upright_have_a_height():
    for name in ('final_gate', 'flare_red', 'flare_yellow', 'flare_blue', 'orange_flare'):
        assert height_for(name) >= .8 and width_for(name) > 0.0
    assert math.isnan(height_for('drum_red'))       # seen from above its rim: a box round it is no height
