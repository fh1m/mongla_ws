"""The manager's flow path: the real callback, a fake board and flow samples."""
import json
import math
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from mongla_control.flow_path import FlowPath  # noqa: E402
from mongla_manager.node_vision import VisionLinkMixin  # noqa: E402


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class _Node(VisionLinkMixin):
    def __init__(self, yaw_deg=90.0, arm=None, rates=None):
        self.armed, self.yaw = True, yaw_deg
        self.fc = SimpleNamespace(is_armed=lambda: self.armed,
                                  get_attitude=lambda: None if self.yaw is None
                                  else {'yaw': self.yaw},
                                  get_angular_rates=lambda: rates)
        self._flow_arm_cache = arm
        self._flow_path = FlowPath()
        self._flow_path_armed = None
        self._flow_path_pub_s = self._flow_path_status_s = 0.0
        self.flow_path_publisher, self.flow_path_status_publisher = _Pub(), _Pub()


def _flow(t, vx, vy, frame=None):
    """A sample as the flow node publishes it on /mongla/vision/downward/velocity:
    built by its own publisher, so the frame label is the one it really sends."""
    from mongla_vision.flow.flow_publish import FlowPublishMixin
    pub = SimpleNamespace(_cam='downward', _mid=False, _exposure_units=None,
                          _stamp_src='', _td=0.0, _f_px=500.0, _min_flow=0.1)
    pub._stamp_for = lambda t_, dt: FlowPublishMixin._stamp_for(pub, t_, dt)
    m = FlowPublishMixin._velocity_message(
        pub, SimpleNamespace(vx=vx, vy=vy, low_motion=False), t, 50, 1.0, 0.5, 0.02, 0.0)
    if frame is not None:
        m.header.frame_id = frame
    return m


def _feed(n, seconds, vx, vy, t0=100.0):
    t = t0
    for _ in range(int(seconds * 50)):
        n._on_flow_path(_flow(t, vx, vy))
        t += 0.02
    return t


def test_a_forward_leg_heading_east_goes_east_and_is_published():
    n = _Node(yaw_deg=90.0)
    _feed(n, 5.0, 0.2, 0.0)
    assert abs(n._flow_path.y - 1.0) < 0.01 and abs(n._flow_path.x) < 1e-6
    pt = n.flow_path_publisher.msgs[-1]
    assert pt.header.frame_id == 'flow_path' and math.isnan(pt.point.z)
    st = json.loads(n.flow_path_status_publisher.msgs[-1].data)
    assert st['lever_arm'] == 'arm not measured' and st['armed'] is True


def test_arming_restarts_the_path():
    n = _Node()
    t = _feed(n, 2.0, 0.2, 0.0)
    n.armed = False
    _feed(n, 0.1, 0.2, 0.0, t0=t)
    # Only the five samples after the disarm count: 4 intervals of 0.02 s at 0.2 m/s.
    assert n._flow_path.n == 5 and abs(n._flow_path.length_m - 0.016) < 1e-9


def test_no_heading_or_wrong_frame_is_not_integrated():
    n = _Node(yaw_deg=None)
    _feed(n, 1.0, 0.2, 0.0)
    assert n._flow_path.n == 0
    n = _Node()
    n._on_flow_path(_flow(1.0, 0.2, 0.0, frame='forward_cam'))
    assert n._flow_path.n == 0


def test_the_flow_nodes_own_label_is_integrated():
    """The publisher labels the topic 'downward_cam'; a path that wanted 'mongla'
    integrated nothing on the vehicle while every test, fed 'mongla', passed."""
    assert _flow(1.0, 0.2, 0.0).header.frame_id == 'downward_cam'
    n = _Node()
    _feed(n, 1.0, 0.2, 0.0)
    assert n._flow_path.n > 0


def test_a_turn_in_place_with_a_taped_arm_drives_nowhere():
    rates = {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.5, 'age_s': 0.01}
    n = _Node(arm=(0.25, 0.0, 0.0), rates=rates)
    _feed(n, 3.0, 0.0, 0.125)
    assert n._flow_path.length_m < 1e-9
