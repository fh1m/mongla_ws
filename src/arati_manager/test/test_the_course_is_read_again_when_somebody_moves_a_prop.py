"""The manager follows the course file: a prop dragged on Batighor's map is a place it knows a second later."""
import math
import os
from types import SimpleNamespace

import pytest

from arati_localization import course_survey
from arati_manager.node_told import BY_HAND_SD_M, MEASURED_SD_M, ToldMixin


class _Node(ToldMixin):
    def __init__(self, course):
        self.said, self.timer_group = [], None
        self.get_parameter = lambda _n: SimpleNamespace(value=course)
        self.create_subscription = self.create_timer = lambda *a, **k: None
        self.get_logger = lambda: SimpleNamespace(info=self.said.append, warning=self.said.append)
        self._setup_told(None)
        self._read_course()


@pytest.fixture(autouse=True)
def deck(tmp_path, monkeypatch):
    monkeypatch.setenv('ARATI_COURSE_DIR', str(tmp_path))
    return tmp_path


def test_a_prop_put_by_hand_and_one_measured(deck):
    course_survey.place('sauvc_olympic', 'flare_red', 16.0, 3.0)
    n = _Node('sauvc_olympic')
    assert ('flare_red', 16.0, 3.0, BY_HAND_SD_M) in n._course_props
    file = course_survey.survey('sauvc_olympic', 'final_gate', {'x': 11.0, 'y': -2.0})
    os.utime(file, (1e9, 1e9))                              # written since
    n._read_course()
    assert ('final_gate', 11.0, -2.0, MEASURED_SD_M) in n._course_props
    with pytest.raises(ValueError, match='was measured'):
        course_survey.place('sauvc_olympic', 'final_gate', 0.0, 0.0)


def test_the_pools_axes_begin_where_and_how_the_hull_was_armed(deck):
    course_survey.place('sauvc_olympic', 'flare_red', 10.0, 2.0)
    n = _Node('sauvc_olympic')
    assert n._told_things(1, None) == []
    (_, x, y, _), = n._told_things(1, math.radians(90))     # the bow east: ahead is east, to the right is south
    assert (x, y) == (pytest.approx(-2.0), pytest.approx(10.0))
    assert n._told_things(1, 0.0)[0][1:3] == (pytest.approx(-2.0), pytest.approx(10.0))       # and stays so when it turns
    n._told_bearing = 0.0                                   # `start_at` said which way the pool lies
    assert n._told_things(1, 0.0)[0][1:3] == (pytest.approx(10.0), pytest.approx(2.0))


def test_a_file_that_cannot_be_read_is_said_once_and_the_last_places_stay(deck):
    file = course_survey.place('sauvc_olympic', 'flare_red', 10.0, 2.0)
    n = _Node('sauvc_olympic')
    file.write_text('props: [')
    n._read_course()
    n._read_course()
    assert sum('cannot be read' in s for s in n.said) == 1 and n._course_props


def test_a_way_drawn_is_kept_in_the_same_file(deck):
    from arati_localization.course_map import load_course
    course_survey.draw_path('sauvc_olympic', [(0, 0), (5.004, 1), (11, -2)])
    assert load_course('sauvc_olympic').path == [(0.0, 0.0), (5.0, 1.0), (11.0, -2.0)]
    course_survey.draw_path('sauvc_olympic', [])
    assert load_course('sauvc_olympic').path == []
    with pytest.raises(ValueError):
        course_survey.draw_path('sauvc_olympic', [(0, float('nan'))])


def test_the_pool_is_laid_where_the_measured_prop_seen_last_was_found(deck):
    for name, x, y in (('final_gate', 10.0, 0.0), ('drum_blue', 20.0, -4.0), ('surfacing_square', 5.0, -20.0)):
        course_survey.survey('sauvc_olympic', name, {'x': x, 'y': y}, detect_class=name)
    n = _Node('sauvc_olympic')

    def saw(name, x, y, t):
        return SimpleNamespace(name=name, x=x, y=y, last_t=t, sure=True)
    at = lambda *seen: next(t[1:3] for t in n._told_things(1, 0.0, seen) if t[0] == 'surfacing_square')  # noqa: E731
    assert at() == (5.0, -20.0)
    gate, drum = saw('final_gate', 10.1, 0.2, 60.0), saw('drum_blue', 20.5, -4.6, 250.0)
    assert at(gate) == pytest.approx((5.1, -19.8)) and at(gate, drum) == at(drum, gate) == pytest.approx((5.5, -20.6))
    assert at(saw('drum_blue', 20.0, 3.0, 250.0)) == (5.0, -20.0)          # seven metres off is another drum
