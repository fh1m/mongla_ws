"""Every move's result carries the camera's own distance, and reporting it changes nothing else."""
import json
import math
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from arati_control.flow_path import Travel  # noqa: E402
from arati_manager.node_action import _TRAVELS  # noqa: E402
from arati_manager.node_vision import VisionLinkMixin  # noqa: E402
import arati_manager.node_action as node_action  # noqa: E402
import arati_manager.node_vision as node_vision  # noqa: E402
from test_flow_path_live import _Node, _feed  # noqa: E402

ActionMixin = next(c for c in vars(node_action).values()
                   if isinstance(c, type) and hasattr(c, '_add_travel'))


class _Manager(_Node, ActionMixin):
    def __init__(self, **kw):
        super().__init__(**kw)
        self.warned = []

    def get_logger(self):
        return SimpleNamespace(warning=self.warned.append, info=lambda *_: None)


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(node_vision, 'time', SimpleNamespace(
        time=lambda: now[0], monotonic=lambda: now[0]))
    return now


def test_a_move_reports_the_metres_the_camera_measured(clock):
    n = _Manager(yaw_deg=90.0)
    clock[0] = _feed(n, 1.0, 0.0, 0.0)
    mark = n._travel_mark('move_forward')
    clock[0] = _feed(n, 5.0, 0.2, 0.02, t0=clock[0])
    r = SimpleNamespace(message='move_forward: done', success=True, final_value=-0.4)
    n._add_travel(mark, r)
    assert r.message.startswith('move_forward: done | camera: +1.00 m forward, +0.10 m right')
    assert (r.success, r.final_value) == (True, -0.4)


def test_a_verb_that_does_not_travel_and_a_dark_camera_add_nothing(clock):
    n = _Manager()
    r = SimpleNamespace(message='done')
    n._add_travel(n._travel_mark('move_forward'), r)            # no sample ever
    clock[0] = _feed(n, 1.0, 0.2, 0.0)
    n._add_travel(n._travel_mark('set_depth'), r)
    assert r.message == 'done'


def test_a_broken_report_leaves_a_finished_move_finished(clock):
    n = _Manager()
    clock[0] = _feed(n, 1.0, 0.2, 0.0)
    mark = n._travel_mark('drive')
    n._travel_now = lambda: 1 / 0
    r = SimpleNamespace(message='drive: done', success=True)
    n._add_travel(mark, r)
    assert r.message == 'drive: done' and n.warned
    assert n._travel_mark('drive') is None


def test_the_topic_a_mission_reads_gives_the_same_reading(clock):
    n = _Manager()
    n._flow_path_status_tick()
    first = json.loads(n.flow_path_status_publisher.msgs[-1].data,
                       parse_constant=lambda c: pytest.fail(f'{c} is not JSON'))
    assert math.isnan(Travel.of(first, first['board']).vx_mps)
    clock[0] = _feed(n, 2.0, 0.2, 0.0)
    n.fc.board_velocity = lambda: {'vx': 0.19, 'vy': 0.0, 'sigma': 0.02, 'source_x': 'rpm'}
    n._flow_path_status_tick()
    d = json.loads(n.flow_path_status_publisher.msgs[-1].data)
    sent, now = Travel.of(d, d['board']), n._travel_now()
    assert sent.since(sent.origin()).distance_m == pytest.approx(
        now.since(now.origin()).distance_m, abs=0.002)
    assert (sent.vx_mps, sent.board_vx_mps, sent.measuring) == (0.2, 0.19, True)


def test_every_travelling_verb_exists():
    from arati_control import COMMANDS
    assert _TRAVELS <= set(COMMANDS)
    assert issubclass(_Node, VisionLinkMixin)
