"""The manager's flow path: the real callback, a fake board and flow samples."""
import json
import math
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from arati_control.flow_path import FlowPath  # noqa: E402
from arati_manager.node_telemetry import TelemetryMixin  # noqa: E402
from arati_manager.node_vision import VisionLinkMixin  # noqa: E402


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


def _history(yaw_of_t, t0=0.0, t1=200.0, step=0.01):
    """Board-stamped headings as the manager keeps them: [(t, yaw_deg)]."""
    n = int(round((t1 - t0) / step))
    return [(t0 + k * step, yaw_of_t(t0 + k * step) % 360.0) for k in range(n + 1)]


class _Node(VisionLinkMixin):
    _held_yaw = TelemetryMixin._held_yaw

    def __init__(self, yaw_deg=90.0, arm=None, rates=None, history=None):
        self.armed = True
        self.fc = SimpleNamespace(is_armed=lambda: self.armed,
                                  get_angular_rates=lambda: rates,
                                  _named_value=lambda name: self.told.get(name))
        self.told = {}
        self._yaw_history = (history if history is not None else
                             [] if yaw_deg is None else _history(lambda t: yaw_deg))
        self._rate_history = [] if not rates else [
            (t, rates['roll_rate'], rates['pitch_rate'], rates['yaw_rate'])
            for t, _ in (self._yaw_history or _history(lambda t: 0.0))]
        self._flow_arm_cache = arm
        self._flow_path = FlowPath()
        self._flow_path_armed = None
        self._flow_path_pub_s = self._flow_path_status_s = 0.0
        self.flow_path_publisher, self.flow_path_status_publisher = _Pub(), _Pub()


def _flow(t, vx, vy, frame=None):
    """A sample as the flow node publishes it on /arati/vision/downward/velocity:
    built by its own publisher, so the frame label is the one it really sends."""
    from arati_vision.flow.flow_publish import FlowPublishMixin
    pub = SimpleNamespace(_cam='downward', _mid=False, _exposure_units=None,
                          _stamp_src='', _td=0.0, _f_px=500.0, _min_flow=0.1)
    pub._window = lambda t_, dt: FlowPublishMixin._window(pub, t_, dt)
    pub._stamp_for = lambda t_, dt: FlowPublishMixin._stamp_for(pub, t_, dt)
    m = FlowPublishMixin._velocity_message(
        pub, SimpleNamespace(vx=vx, vy=vy, low_motion=False), t, 50, 1.0, 0.5, 0.02, (0.0, 0.0))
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
    n._flow_path_status_tick()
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
    """The publisher labels the topic 'downward_cam'; a path that wanted 'arati'
    integrated nothing on the vehicle while every test, fed 'arati', passed."""
    assert _flow(1.0, 0.2, 0.0).header.frame_id == 'downward_cam'
    n = _Node()
    _feed(n, 1.0, 0.2, 0.0)
    assert n._flow_path.n > 0


def test_a_turn_in_place_with_a_taped_arm_drives_nowhere():
    rates = {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.5, 'age_s': 0.01}
    n = _Node(arm=(0.25, 0.0, 0.0), rates=rates)
    _feed(n, 3.0, 0.0, 0.125)
    assert n._flow_path.length_m < 1e-9


def test_each_sample_takes_the_heading_at_its_capture():
    """A forward leg flown while turning at 90 deg/s: the heading at arrival, 50 ms
    late, rotates every sample 4.5 degrees too far. The capture heading does not."""
    from arati_control.flow_path import heading_at
    hist = _history(lambda t: 90.0 * (t - 100.0))
    n = _Node(history=hist)
    t = 100.0
    for _ in range(50):                      # 1 s at 0.2 m/s, 50 samples
        n._on_flow_path(_flow(t, 0.2, 0.0))
        t += 0.02
    # The exact track of v=0.2 along a heading turning 90 deg/s from north.
    w = math.radians(90.0)
    x_true, y_true = 0.2 * math.sin(w * 0.98) / w, 0.2 * (1 - math.cos(w * 0.98)) / w
    assert abs(n._flow_path.x - x_true) < 2e-3 and abs(n._flow_path.y - y_true) < 2e-3
    # Through north: 359 then 1 degree is 0, never 180.
    assert abs(math.degrees(heading_at([(0.0, 359.0), (0.02, 1.0)], 0.01))) < 1e-6
    # Bounded: no heading across a 0.5 s hole, none from a stale history.
    assert heading_at([(0.0, 10.0), (0.5, 20.0)], 0.25) is None
    assert heading_at([(0.0, 10.0)], 0.2) is None


def test_a_camera_that_stops_shows_its_gap_without_a_sample():
    import time
    now = time.time()
    n = _Node(history=_history(lambda t: 90.0, now - 4.0, now))
    _feed(n, 1.0, 0.2, 0.0, t0=now - 3.0)    # samples until 2 s ago, then nothing
    assert n._flow_path.n > 0
    n._flow_path_status_tick()
    st = json.loads(n.flow_path_status_publisher.msgs[-1].data)
    assert st['blind_s'] > 1.9 and abs(st['t'] - now) < 1.0


def test_a_hull_at_rest_is_seen_at_rest():
    """The localization flow refuses motion under its noise floor, so a hull held
    still read as blind. The control flow the board gets says zero, and is taken."""
    from arati_control.flow_path import Travel
    n = _Node()
    n._on_flow_uplink = lambda msg: None
    for k in range(60):                                   # 2 s at rest, 30 Hz
        n._on_control_flow(_flow(100.0 + k / 30.0, 0.0, 0.0, frame='arati'))
        n._on_flow_path(_flow(100.0 + k / 30.0 + 0.01, 0.5, 0.0))      # not a second path
    assert n._flow_path.n == 60 and n._flow_path.length_m == 0.0
    assert Travel.of(n._flow_path.summary(102.0)).measuring


def test_the_localization_flow_carries_the_path_when_no_control_flow_comes():
    n = _Node()
    n._on_flow_uplink = lambda msg: None
    n._on_control_flow(_flow(100.0, 0.2, 0.0, frame='arati'))
    n._flow_path_control_s -= 1.0                         # quiet for a second
    n._on_flow_path(_flow(100.05, 0.2, 0.0))
    assert n._flow_path.n == 2


def test_the_control_flow_reaches_the_path_and_the_board():
    """Wired: the manager subscribes the callback that does both."""
    import inspect

    from arati_manager import node_setup
    assert 'self._on_control_flow,' in inspect.getsource(node_setup)
    n, to_board = _Node(), []
    n._on_flow_uplink = to_board.append
    n._on_control_flow(_flow(100.0, 0.2, 0.0, frame='arati'))
    assert len(to_board) == 1 and n._flow_path.n == 1


def test_a_leg_is_told_along_the_heading_the_board_holds_and_not_the_bow_that_swings():
    """3.7 m straight was told as 0.75 m to the side: the bow was 11 degrees off when it began."""
    n = _Node(yaw_deg=101.0)
    _feed(n, 0.1, 0.0, 0.0)
    n.told['HDG_HOLD'] = 90.0
    mark = n._travel_now()
    n._yaw_history = _history(lambda t: 90.0)
    _feed(n, 10.0, 0.2, 0.0, t0=100.2)
    leg = n._travel_now().since(mark)
    assert leg.forward_m == pytest.approx(2.0, abs=0.01) and abs(leg.right_m) < 0.01
    n._flow_path_status_tick()
    assert json.loads(n.flow_path_status_publisher.msgs[-1].data)['held_deg'] == 90.0
    n.told.clear()                                       # it holds none: the bow is all there is
    n._flow_path_status_tick()
    assert json.loads(n.flow_path_status_publisher.msgs[-1].data)['held_deg'] is None
