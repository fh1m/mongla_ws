"""From the picture to the thrusters: a hull pushed one way must be pushed back.

The signs along this path live in two repositories: the mount's in the flow node, the body
frame's on the wire, the hold's and the frame's on the board. Each side has its own tests and each
could be consistently wrong with the other. Here a hull drifts over a drawn floor and every step
after the drawing is the code that ships: the flow node, the manager's uplink, MAVLink bytes, the
board's hold, its allocator and its frame. The only truth is the drawing and the force.
"""
import math
import sys
import time
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
cv2 = pytest.importorskip('cv2')
sys.path.insert(0, str(Path(__file__).resolve().parent))

from control_bench import Board  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
CALIBRATION = REPO / 'src/arati_vision/config/calibration/pi_downward_1280x720.json'
HEIGHT_M, SPEED, FPS = 1.0, 0.2, 30.0
WIDTH, ROWS = 640, 360
WAYS = {'forward': (1, 0), 'back': (-1, 0), 'starboard': (0, 1), 'port': (0, -1)}


@pytest.fixture(scope='module', autouse=True)
def _ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture(scope='module')
def floor():
    """Four metres of rough floor at 4 mm a pixel, rows running aft and columns to starboard."""
    rng = np.random.default_rng(5)
    img = np.zeros((1000, 1000), np.float32)
    for size in (5, 9, 21):
        layer = cv2.GaussianBlur(rng.random((1000, 1000), np.float32), (0, 0), size / 3)
        img += (layer - layer.mean()) / layer.std()
    return np.clip(128 + 28 * img, 0, 255).astype(np.uint8)


def _picture(floor, node, ahead, right, stern_up):
    """What a camera looking down sees with the hull `ahead` and `right` of the floor's middle."""
    k = node._intr
    u, v = np.meshgrid(np.arange(WIDTH, dtype=np.float32), np.arange(ROWS, dtype=np.float32))
    to_right = (u - k.cx) / k.fx * HEIGHT_M
    to_bow = -(v - k.cy) / k.fy * HEIGHT_M          # the bow is at the top of the picture
    if stern_up:                                    # the camera turned half round on its mount
        to_right, to_bow = -to_right, -to_bow
    x = 500 + (right + to_right) / 0.004
    y = 500 - (ahead + to_bow) / 0.004
    return cv2.remap(floor, x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR)


def _flow_node(stern_up):
    import rclpy.node
    from rclpy.parameter import Parameter
    from arati_vision.flow.flow_constants import _GYRO_GAIN_X_DEFAULT, _GYRO_GAIN_Y_DEFAULT
    from arati_vision.flow.flow_node import FlowVelocityNode
    turn = -1.0 if stern_up else 1.0
    values = {'calibration': str(CALIBRATION), 'medium': 'air', 'refractive_rectify': False,
              'undistort': False,
              'pool_depth_m': HEIGHT_M, 'pool_depth_min_m': HEIGHT_M - 0.05, 'pool_depth_max_m': HEIGHT_M + 0.05, 'estimate_time_offset': False,
              'gyro_gain_x': turn * _GYRO_GAIN_X_DEFAULT, 'gyro_gain_y': turn * _GYRO_GAIN_Y_DEFAULT}
    init = rclpy.node.Node.__init__

    def patched(self, name, **kw):
        kw['parameter_overrides'] = [Parameter(k, value=v) for k, v in values.items()]
        init(self, name, **kw)

    rclpy.node.Node.__init__ = patched
    try:
        return FlowVelocityNode()
    finally:
        rclpy.node.Node.__init__ = init


def _measured(floor, way, stern_up):
    """The flow node's own messages for a hull drifting `way`, newest last."""
    node = _flow_node(stern_up)
    try:
        node._admit_frame_size((WIDTH, ROWS))       # what the first picture does
        node._stop.set()                            # the floor is read in step with the pictures, below
        node._still_worker.join()
        sent = []
        node._pub_control_vel = NS(publish=sent.append)
        node._control_velocity_enabled = True
        t0 = time.time()
        for k in range(100):                            # a gyro that says the hull is not turning
            node._rate_buf.append((t0 - 1.0 + k / 100, 0.0, 0.0))
            node._yaw_rate_buf.append((t0 - 1.0 + k / 100, 0.0))
            node._attitude.append((t0 - 1.0 + k / 100, 0.0, 0.0))
        for i in range(24):
            node._control_velocity_time = node._depth_t = time.monotonic()
            node._depth_m = 0.0
            gone = SPEED * i / FPS
            node._still_see(_picture(floor, node, way[0] * gone, way[1] * gone, stern_up),
                            t0 - (24 - i) / FPS)
            node._still_work()
        return sent
    finally:
        node.destroy_node()


def _on_the_wire(message):
    """The manager's uplink handler, to bytes, and back as the board's parser reads them."""
    import threading
    from arati_control.fc._srot_base import mavutil
    from arati_control.fc.srot_uplink import SrotUplink
    from arati_manager.auv_manager_node import AUVManagerNode
    boot, wire = time.time() - 1000.0, BytesIO()
    fc = SrotUplink.__new__(SrotUplink)
    fc._tx_lock = threading.Lock()
    fc.master = NS(mav=mavutil.mavlink.MAVLink(wire, srcSystem=255, srcComponent=191))
    fc.note_flow_ingest()
    n = AUVManagerNode.__new__(AUVManagerNode)
    n.fc, n._imu_clock_ok, n._imu_clock = fc, True, NS(to_board=lambda host: host - boot)
    n._flow_uplink_n = n._vel_uplink_n = 0
    n._flow_arm_cache = None
    n.get_parameter = lambda name: NS(value=name == 'velocity_uplink')
    n.get_logger = lambda: NS(info=print, warn=print, warning=print)
    now = time.time() - 0.05                    # drawing is slower than a camera; age is tested elsewhere
    message.header.stamp.sec, message.header.stamp.nanosec = int(now), int(now % 1 * 1e9)
    status = []
    n.vel_uplink_publisher = NS(publish=lambda m: None)
    n.vel_uplink_status_publisher = NS(publish=status.append)
    n._on_flow_uplink(message)
    assert wire.getvalue(), f'the manager sent nothing: {[s.data for s in status]}'
    return mavutil.mavlink.MAVLink(None).parse_char(wire.getvalue())


@pytest.mark.parametrize('stern_up', [False, True], ids=['bow at the top', 'stern at the top'])
@pytest.mark.parametrize('way', list(WAYS))
def test_the_thrusters_push_against_the_drift(floor, way, stern_up):
    ahead, right = WAYS[way]
    sent = _measured(floor, (ahead, right), stern_up)
    assert len(sent) >= 5, 'the flow node measured nothing'
    got = _on_the_wire(sent[-1])
    assert got.get_type() == 'VISION_SPEED_ESTIMATE'
    assert math.isclose(got.x, SPEED * ahead, abs_tol=0.01), (way, got.x, got.y)
    assert math.isclose(got.y, SPEED * right, abs_tol=0.01), (way, got.x, got.y)

    board = Board()
    for heading in (0.0, 90.0, -160.0):
        held = board.hold_against(got.x, got.y, var=(got.covariance[0], got.covariance[4]),
                                  yaw=math.radians(heading))
        assert held is not None, 'the board refused the sample or the hold'
        _, _, fwd, starboard = held
        along, across = fwd * ahead + starboard * right, fwd * right + starboard * ahead
        assert along < -0.05, f'drifting {way} on {heading}: the thrusters push with it ({along:+.3f})'
        assert abs(across) < 0.2 * abs(along), (way, heading, fwd, starboard)
