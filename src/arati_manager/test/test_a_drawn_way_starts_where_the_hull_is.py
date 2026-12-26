"""`follow` a way of the pool's map: named in the course file, laid from where the hull is on it (node_told.py)."""
import math
import types

import pytest

from arati_localization import course_survey
from arati_manager.node_told import ToldMixin


class Hull(ToldMixin):
    """A manager with a course, a path swum and a bow."""

    def __init__(self, course, x=0.0, y=0.0, bow=0.0, start=0.0, travel=object()):
        self._course_named, self._course_file, self._course_props, self._course_ways, self._told_bearing = course, ('', None), [], {}, None
        self._told_run = (1, start)
        self._flow_path = types.SimpleNamespace(run=1, x=x, y=y)
        self._yaw_history, self._held, self._travel = [], bow, travel

    def _travel_now(self):
        return self._travel

    def _held_yaw(self):
        return math.degrees(self._held)

    def _around_map(self, _path):
        return types.SimpleNamespace(things=[])

    def get_logger(self):
        return types.SimpleNamespace(info=print, warning=print)


@pytest.fixture
def pool(tmp_path, monkeypatch):
    monkeypatch.setenv('ARATI_COURSE_DIR', str(tmp_path))
    monkeypatch.setattr(course_survey, 'deck_dir', lambda: tmp_path)
    monkeypatch.setattr('arati_manager.node_told.heading_at', lambda history, t: 0.0)
    course_survey.draw_path('sauvc_olympic', [(0, 0), (4, 0), (6, 2)], out_dir=tmp_path)
    course_survey.draw_path('sauvc_olympic', [(0, 0), (4, 0), (6, 2)], name='Warmup', out_dir=tmp_path)
    return tmp_path


def _near(points, want):
    assert len(points) == len(want) and all(math.dist(p[:2], w) < 1e-6 for p, w in zip(points, want)), points


def test_from_the_start_it_is_the_way_as_drawn(pool):
    points, said = Hull('sauvc_olympic')._way_from_here('warmup')
    _near(points, [(4, 0), (6, 2)])                     # the hull stands on its first point already
    assert "'warmup' of sauvc_olympic" in said
    _near(Hull('sauvc_olympic')._way_from_here('drawn')[0], [(4, 0), (6, 2)])


def test_from_elsewhere_it_leads_there_first(pool):
    # 2 m to the right of the start and looking right: the start is 2 m astern.
    points, _ = Hull('sauvc_olympic', y=2.0, bow=math.pi / 2)._way_from_here('warmup')
    _near(points, [(-2, 0), (-2, -4), (0, -6)])


def test_the_pool_lies_as_the_bow_was_when_it_was_armed(pool):
    points, _ = Hull('sauvc_olympic', bow=1.0, start=1.0)._way_from_here('warmup')
    _near(points, [(4, 0), (6, 2)])


def test_what_is_missing_is_said(pool):
    with pytest.raises(ValueError, match='no way .*drawn, warmup'):
        Hull('sauvc_olympic')._way_from_here('lap')
    with pytest.raises(ValueError, match='not known yet'):
        Hull('sauvc_olympic', travel=None)._way_from_here('warmup')


def test_a_name_must_be_one_a_command_can_say(pool):
    for bad in ('3 m', '4lap', 'drawn', 'a,b'):
        with pytest.raises(ValueError, match='no name for a way'):
            course_survey.draw_path('sauvc_olympic', [(0, 0), (1, 0)], name=bad, out_dir=pool)
    course_survey.draw_path('sauvc_olympic', [], name='warmup', out_dir=pool)
    with pytest.raises(ValueError, match='no way'):
        Hull('sauvc_olympic')._way_from_here('warmup')
