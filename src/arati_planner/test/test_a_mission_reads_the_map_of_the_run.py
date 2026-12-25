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
