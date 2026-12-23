"""`arati.travel()` in a mission: a leg measured between two readings, each made after the call."""
import json
import time
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from arati_control.flow_path import FlowPath  # noqa: E402
from arati_planner import dsl_position  # noqa: E402

Dsl = next(c for c in vars(dsl_position).values()
           if isinstance(c, type) and 'travel' in vars(c))


@pytest.fixture
def rig(monkeypatch):
    """The real method, with a manager that publishes its status on every spin."""
    path, box = FlowPath(), {}
    node = SimpleNamespace(create_subscription=lambda _t, topic, cb, _q: box.update({topic: cb}) or cb)
    lag = [0.0]

    def spin(_node, timeout_sec=0.0):
        time.sleep(0.002)
        if lag[0] is None:
            return
        t = time.time() - lag[0]
        st = {k: None if v != v else v for k, v in path.summary(t).items()}
        box['/arati/flow_path/status'](SimpleNamespace(data=json.dumps(dict(st, t=t, board=None))))
    monkeypatch.setattr(dsl_position.rclpy, 'spin_once', spin)
    dsl = Dsl.__new__(Dsl)
    dsl.client = SimpleNamespace(node=node)
    return dsl, path, lag


def test_a_leg_between_two_readings(rig):
    dsl, path, _ = rig
    t = time.time() - 10.0
    path.add(t, 0.2, 0.0, 0.0)
    start = dsl.travel()
    for k in range(1, 251):
        path.add(t + 0.02 * k, 0.2, 0.0, 0.0)
    leg = dsl.travel().since(start)
    assert leg.forward_m == pytest.approx(1.0, abs=1e-6) and leg.right_m == pytest.approx(0.0)


def test_an_old_reading_or_none_is_not_an_answer(rig):
    dsl, _path, lag = rig
    lag[0] = 1.0                    # a status made before the call
    assert dsl.travel(timeout=0.05) is None
    lag[0] = None                   # no manager
    assert dsl.travel(timeout=0.05) is None
