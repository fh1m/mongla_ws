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


def test_what_the_board_has_from_afar_is_remembered_until_the_map_is_sure():
    m = _Mission([_thing(1, 'flare_red', 1.0, 5.0)])
    m.data = json.dumps({**json.loads(m.data), 'board': {'flare_blue': [10.0, 6.0, 0.4, 2.0, 30], 'flare_yellow': [3.0, 0.0, 0.4, 2.0, 2], 'flare_red': [9.0, 9.0, .1, 1.0, 99]},
                         'told': [{'name': 'flare_yellow', 'x_m': 1.0, 'y_m': 8.0, 'sd_m': 1.5}]})
    m.around()
    (blue,), (red,), (yellow,) = (m.remembered(n) for n in ('flare_blue', 'flare_red', 'flare_yellow'))
    assert (blue.ahead_m, blue.right_m, blue.hits) == (10.0, 6.0, 30) and (blue.x_m, blue.y_m) == (pytest.approx(-5.0), pytest.approx(12.0))
    assert red.ahead_m == pytest.approx(3.0) and red.hits == 20             # the map goes before the board
    assert yellow.hits == 0 and yellow.ahead_m == pytest.approx(6.0)        # two sightings are no place: the pool's map then
    assert m.remembered('drum_blue') == []


def test_a_glimpse_is_where_to_look_when_nothing_better_is_known():
    m = _Mission([])
    glimpse = {'name': 'flare_blue', 'x_m': 1.0, 'y_m': 12.0, 'sd_m': 1.2, 'hits': 5, 'ago_s': 24.0}
    told = lambda sd: [{'name': 'flare_blue', 'x_m': 1.0, 'y_m': 8.0, 'sd_m': sd}]                      # noqa: E731
    for tells, first in (([], 10.0), (told(1.5), 10.0), (told(0.3), 6.0)):
        m.data = json.dumps({**json.loads(m.data), 'glimpsed': [glimpse], 'told': tells})
        m._around_at = 0.0
        m.around()
        assert m.remembered('flare_blue')[0].ahead_m == pytest.approx(first), 'a measured place on the map goes before a glimpse'
    assert m.around('flare_blue') == [], 'and it is no place that is sure'
