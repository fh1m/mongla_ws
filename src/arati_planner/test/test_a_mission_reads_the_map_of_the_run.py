"""`arati.around()`: the manager's map as seen from the hull now, and never an old one."""
import json
import math
import time
from types import SimpleNamespace as NS

import pytest

from arati_control.flow_path import Travel
from arati_planner import dsl_around
from arati_planner.dsl_around import AroundMixin


def _thing(number, name, x, y, sure=True, mark=''):
    return dict(number=number, name=name, x_m=x, y_m=y, sd_m=0.1, sure=sure, hits=20, misses=0, mark=mark, from_m=6.0, ago_s=2.0)


class _Mission(AroundMixin):
    def __init__(self, things, run=3, heading=90.0):
        self.sent, self.client, self.tell = [], NS(node=self), True
        self.here = Travel(x_m=1.0, y_m=2.0, samples=9, run=3, heading_deg=heading)
        self.data = json.dumps({'run': run, 'things': things, 'track': []})

    def create_publisher(self, *_a, **_k):
        return NS(publish=lambda m: self.sent.append(json.loads(m.data)))

    def create_subscription(self, _type, topic, callback, _qos):
        assert topic == '/arati/around'
        self.callback = callback

    def travel(self):
        return self.here


@pytest.fixture(autouse=True)
def spun(monkeypatch):
    monkeypatch.setattr(dsl_around.rclpy, 'spin_once',
                        lambda node, timeout_sec: node.callback(NS(data=node.data)) if node.tell else time.sleep(0.01))


def test_places_are_turned_to_the_bow_and_the_nearest_is_first():
    m = _Mission([_thing(1, 'drum_red', 1.0, 9.0), _thing(2, 'drum_blue', -2.0, 6.0), _thing(3, 'gate', 0.0, 0.0, sure=False)])
    blue, red = m.around()
    assert (blue.name, blue.ahead_m, blue.right_m) == ('drum_blue', pytest.approx(4.0), pytest.approx(3.0))
    assert blue.range_m == pytest.approx(5.0) and blue.bearing_deg == pytest.approx(math.degrees(math.atan2(3, 4)))
    assert red.right_m == pytest.approx(0.0) and [t.name for t in m.around('DRUM_RED ')] == ['drum_red']
    assert 'drum_blue 5.0 m, 37 degrees to the right' in str(blue)


def test_marked_things_are_left_out_unless_asked_for():
    m = _Mission([_thing(1, 'drum', 5.0, 2.0, mark='done'), _thing(2, 'flare', 6.0, 2.0, mark='avoid')])
    assert m.around() == [] and [t.name for t in m.around(marked='avoid')] == ['flare'] and len(m.around(marked=None)) == 2


def test_a_map_of_another_run_or_one_that_stopped_coming_says_nothing():
    assert _Mission([_thing(1, 'drum', 5.0, 2.0)], run=2).around() == []
    m = _Mission([_thing(1, 'drum', 5.0, 2.0)])
    assert m.around()
    m.tell, m._around_at = False, m._around_at - 2.0
    assert m.around() == [] and m.around_now() == {}


def test_a_mark_names_the_run_it_is_for():
    m = _Mission([_thing(4, 'drum', 5.0, 2.0)])
    m.mark(m.around()[0], 'done')
    assert m.sent == [{'run': 3, 'number': 4, 'mark': 'done'}]


class _Pool:
    """A hull at (n, e) with its heading, and flares: `reads(range)` is what the map says of a true range."""

    def __init__(self, flares, reads=lambda r: r):
        self.n = self.e = self.h = 0.0
        self.flares, self.reads, self.legs, self.log = flares, reads, [], NS(info=lambda *_: None)

    def around(self, name):
        from arati_planner.dsl_around import Stands
        out = []
        for number, (n, e, hits) in self.flares.items():
            r, b = math.hypot(n - self.n, e - self.e), math.atan2(e - self.e, n - self.n) - self.h
            r = self.reads(r)
            out.append(Stands(name, r * math.cos(b), r * math.sin(b), 0.4, 0.0, hits, '', number, 0.0, 0.0))
        return sorted(out, key=lambda s: s.range_m)

    def pause(self, _s):
        pass

    def swim(self, metres):
        self.legs.append(round(metres, 1))
        self.n, self.e = self.n + metres * math.cos(self.h), self.e + metres * math.sin(self.h)

    def off(self, number):
        n, e, _ = self.flares[number]
        away = math.hypot(n - self.n, e - self.e)
        side = math.degrees(math.remainder(math.atan2(e - self.e, n - self.n) - self.h, 2 * math.pi))
        return away, side


@pytest.fixture
def swimming(monkeypatch):
    from arati_planner import swim
    monkeypatch.setattr(swim, 'turn_by', lambda a, deg: setattr(a, 'h', a.h + math.radians(deg)))
    monkeypatch.setattr(swim, 'swim', lambda a, m: a.swim(m))
    return swim


def test_a_range_read_too_long_from_afar_does_not_take_the_hull_past_the_flare(swimming):
    """Flown 2026-12-25: 5.6 m on the map, 4.3 in the pool, and one leg of 3.6 ended beside it."""
    pool = _Pool({2: (0.0, -4.3, 300)}, reads=lambda r: r * (1.3 if r > 3.0 else 1.05))
    assert swimming.go_near(pool, 'flare_yellow', 2.0).number == 2
    away, side = pool.off(2)
    assert 1.7 < away < 2.4 and abs(side) < 5, (away, side, pool.legs)


def test_when_the_map_stops_coming_the_hull_does_not_swim_on_an_old_place(swimming):
    pool = _Pool({2: (8.0, 0.0, 300)})
    told, was = [], pool.around
    pool.around = lambda name: (told.append(1), was(name) if len(told) < 3 else [])[1]
    swimming.go_near(pool, 'flare_red', 2.0)
    assert len(pool.legs) == 1


def test_the_hull_goes_to_the_place_seen_often_not_to_a_nearer_one_seen_a_few_times(swimming):
    near, far = (3.0, 5.0), (6.0, 2.0)
    assert swimming.go_near(_Pool({1: (*near, 6), 2: (*far, 300)}), 'flare_red', 2.0).number == 2
    # Two seen about as often are two of a kind, and the nearer is first.
    assert swimming.go_near(_Pool({1: (*near, 6), 2: (*far, 20)}), 'flare_red', 2.0).number == 1
