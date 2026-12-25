"""The run's one map: every thing where it stands, several of a name, and no place for what is not there."""
import math

import numpy as np
import pytest

from arati_control.around import KEPT, Around, Sight

HALF = math.radians(28.0)


class _Hull:
    """Swims through a pool of things; a camera ahead sees each with an error in range and bearing."""

    def __init__(self, things, seed=0, finds=0.6):
        self.things, self.dice, self.finds = things, np.random.default_rng(seed), finds
        self.x = self.y = self.way = self.t = 0.0
        self.map, self.stream = Around(), 1
        self.map.begin(1)

    def look(self, pictures=30, yaw=0.0, extra=()):
        for _ in range(pictures):
            self.t += 0.04
            sights = list(extra)
            for name, x, y in self.things:
                dx, dy = x - self.x, y - self.y
                far, aside = math.hypot(dx, dy), math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
                if far < 0.5 or abs(aside) > HALF or self.dice.random() > self.finds:
                    continue
                sd = 0.05 * far
                r, line = far + self.dice.normal(0, sd), yaw + aside + self.dice.normal(0, 0.01)
                sights.append(Sight(name, self.x + r * math.cos(line), self.y + r * math.sin(line), sd, 0.01 * far, line, r))
            self.map.picture(self.t, sights, at=(self.x, self.y, yaw), half_view=HALF, way=self.way, blind=0.0,
                             stream=self.stream)

    def swim(self, metres, yaw=0.0):
        for _ in range(int(metres / 0.1)):
            self.x, self.y, self.way = self.x + 0.1 * math.cos(yaw), self.y + 0.1 * math.sin(yaw), self.way + 0.1
            self.look(3, yaw)

    def sure(self, name=None):
        return sorted((k.x, k.y) for k in self.map.things if k.sure and (name is None or k.name == name))


@pytest.mark.parametrize('seed', range(5))
def test_four_drums_in_a_row_are_four_places(seed):
    drums = [('drum_red', 12.0, -3.0), ('drum_red', 12.0, 1.0), ('drum_red', 12.0, 3.0), ('drum_blue', 12.0, -1.0)]
    hull = _Hull(drums, seed)
    hull.look()
    hull.swim(5.0)
    assert len(hull.sure('drum_red')) == 3 and len(hull.sure('drum_blue')) == 1
    for k in hull.map.things:
        off = min(math.hypot(k.x - a, k.y - b) for name, a, b in drums if name == k.name)
        assert not k.sure or off < min(0.6, 3.0 * k.sd), 'halfway to the next is 1 m'


def test_a_pole_whose_foot_the_box_misses_is_placed_by_the_way_swum_past_it():
    """Recorded 2026-12-25: red and yellow read 1.1 to 1.4 times too far in some views, picture after picture, and
    the map said 5 cm. From two sides the bearings alone tell where it stands."""
    x, y, hull = 4.0, 3.0, _Hull([])

    def look(pictures, reads):
        far, line = math.hypot(x - hull.x, y), math.atan2(y, x - hull.x)
        r = reads * far
        hull.look(pictures, line, extra=[Sight('flare', hull.x + r * math.cos(line), r * math.sin(line),
                                               0.03 * r, 0.01 * r, line, r)])
    look(300, 1.3)                          # ten seconds of standing still, and every picture says the same
    for _ in range(30):
        hull.x, hull.way = hull.x + 0.1, hull.way + 0.1
        look(3, 1.1)
    (thing,) = [k for k in hull.map.things if k.sure]
    off = math.hypot(thing.x - x, thing.y - y)
    assert off < 0.4 and off < 3.0 * thing.sd         # the old one: 0.05 m of doubt


def test_one_flare_read_long_and_short_is_one_place_and_its_range_does_not_jump():
    """Flown 2026-12-25 (simulator): blue stood on the map twice, a metre apart on one line, and pictures went to
    each in turn. The board was told +0.3 and -0.6 m by turns, and the hull swam in, out, in and out again."""
    hull, x, told, twice = _Hull([]), 9.0, [], 0

    def look(reads):
        nonlocal twice
        hull.t += 0.04
        far = x - hull.x
        r = reads * far + hull.dice.normal(0, 0.02 * far)
        got = hull.map.picture(hull.t, [Sight('flare', hull.x + r, 0.0, 0.035 * r, 0.01 * r, 0.0, r)],
                               at=(hull.x, 0.0, 0.0), half_view=HALF, way=hull.way, blind=0.0, stream=1)[0]
        told.append(got.x - hull.x - far)
        twice += len(hull.sure('flare')) > 1
    for _ in range(150):                    # far off its foot is not found, and it reads a quarter long
        look(1.25)
    for k in range(180):                    # and nearer it is, in one picture out of two
        if k % 3 == 0:
            hull.x, hull.way = hull.x + 0.1, hull.way + 0.1
        look(1.25 if hull.dice.random() < 0.5 else 0.97)
    assert twice == 0, 'one thing'
    assert max(abs(b - a) for a, b in zip(told[150:], told[151:])) < 0.3, 'and no jump for the hull to follow'
    assert abs(told[-1]) < 0.5


def test_two_places_on_one_line_become_one_but_not_when_they_were_seen_side_by_side():
    one, two = _Hull([]), _Hull([('drum', 6.0, 0.0), ('drum', 7.5, 1.2)])
    for hull in (one, two):
        hull.look(60)
    for x in (5.0, 6.6):                    # as it may stand after two approaches that read differently
        one.look(40, extra=[Sight('drum', x, 0.0, 0.05, 0.05, 0.0, x)])
    assert len(one.sure('drum')) == 1
    assert len(two.sure('drum')) == 2
    two.x, two.y = -2.0, -6.4               # from here one stands behind the other
    two.look(60, yaw=math.atan2(1.2, 1.5))
    assert len(two.sure('drum')) == 2, 'it knows them apart'


def test_a_thing_behind_the_hull_is_still_on_the_map():
    hull = _Hull([('gate', 6.0, 0.5)])
    hull.swim(8.0)
    assert hull.sure('gate')[0] == pytest.approx((6.0, 0.5), abs=0.25)


def test_what_should_be_in_the_picture_and_is_not_goes():
    hull = _Hull([('flare', 9.0, 0.0)])
    hull.look()
    assert hull.sure('flare')
    hull.things = []
    hull.swim(7.0)
    assert not hull.sure('flare')


def test_what_is_always_as_far_ahead_as_the_hull_is_no_thing():
    """A line on a wall read as a flare 5 m away stays 5 m away: the hull swam at one until it hit the wall."""
    hull = _Hull([])
    for _ in range(60):
        hull.x, hull.way = hull.x + 0.1, hull.way + 0.1
        hull.look(3, extra=[Sight('flare', hull.x + 5.0, 0.0, 0.25, 0.05, 0.0, 5.0)])
        assert all(abs(x - hull.x - 5.0) < 2.5 for x, _ in hull.sure('flare'))
    ages = [k.hits for k in hull.map.things]
    assert max(ages) < 150, 'never the same place for the whole way'


def test_a_class_nobody_looks_for_now_is_not_missing():
    hull = _Hull([('gate', 6.0, 0.0)])
    hull.look()
    hull.things, hull.stream = [], 2                    # the detector was asked for flares only
    hull.x = 4.0
    hull.look(200)
    assert hull.sure('gate')


def test_cut_off_by_the_picture_is_not_missing():
    hull = _Hull([('gate', 6.0, 0.0)])
    hull.look()
    hull.x = 4.5
    for _ in range(200):
        hull.map.picture(hull.t, [], at=(4.5, 0.0, 0.0), half_view=HALF, way=4.5, blind=0.0, stream=1, partly={'gate'})
    assert hull.sure('gate')
    for _ in range(200):
        hull.map.picture(hull.t, [], at=(4.5, 0.0, 0.0), half_view=HALF, way=4.5, blind=0.0, stream=1)
    assert not hull.sure('gate')


def test_a_mark_stays_and_a_new_arm_begins_anew():
    hull = _Hull([('drum', 6.0, 0.0)])
    hull.look()
    assert hull.map.mark(hull.map.things[0].number, 'done') and not hull.map.mark(99, 'done')
    hull.things, hull.x = [], 4.0
    hull.look(300)
    assert [t['mark'] for t in hull.map.record()['things']] == ['done']
    hull.map.begin(2)
    assert hull.map.things == [] and hull.map.before['things'][0]['name'] == 'drum'


def test_one_thing_boxed_twice_is_one_and_a_flood_is_held():
    hull = _Hull([])
    for _ in range(5):
        hull.look(1, extra=[Sight('gate', 5.0, 0.0, 0.2, 0.05, 0.0, 5.0), Sight('gate', 5.1, 0.05, 0.2, 0.05, 0.0, 5.1)])
    assert len(hull.map.things) == 1
    hull.look(1, extra=[Sight(f'x{i}', 5.0, i, 0.2, 0.05, 0.0, 5.0) for i in range(3 * KEPT)])
    assert len(hull.map.things) <= KEPT and any(k.name == 'gate' for k in hull.map.things)
