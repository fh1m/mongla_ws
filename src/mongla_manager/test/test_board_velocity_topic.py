"""The board's model velocity (VM_V) reaches ROS stamped on the board clock.

`/mongla/board_velocity` is the velocity the filter leans on in a flow gap, so
its stamp must be the board instant it describes, mapped through the same
ClockMap as the IMU, never the arrival time; and a stopped stream must read as
silence on the status topic, not as the last velocity.
"""
import json
import math
from types import SimpleNamespace as NS

import pytest

from mongla_manager.node_telemetry import TelemetryMixin
from mongla_vision.flow.flow_timing import ClockMap


def _twist():
    return NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id=''),
              twist=NS(twist=NS(linear=NS(x=0.0, y=0.0, z=0.0)), covariance=[]))


class Node(TelemetryMixin):
    def __init__(self, mapped=True):
        self._imu_clock = ClockMap()
        if mapped:
            for n in range(61):
                self._imu_clock.add(100.0 + n * .02, 1000.0 + n * .02)
            assert self._imu_clock.fit() and self._imu_clock.ready
        self.bv = None
        self.fc = NS(board_velocity=lambda: self.bv)
        self._TwistCov = _twist
        self._BoardVelocityStatus = lambda: NS(data='')
        self.twists, self.status = [], []
        self.board_velocity_publisher = NS(publish=self.twists.append)
        self.board_velocity_status_publisher = NS(publish=self.status.append)


def _bv(board_s=101.0, carried=True):
    return {'board_s': board_s, 'vx': 0.25, 'vy': -0.05, 'sigma': 0.03, 'age_s': 0.01,
            'source_x': 'rpm', 'source_y': 'camera', 'carried': carried,
            'reversed': False, 'rpm_input': True}


def test_a_board_sample_is_published_once_on_the_board_clock():
    node = Node()
    node.bv = _bv()
    node._board_velocity_tick()
    node._board_velocity_tick()                      # the same board sample: not again
    assert len(node.twists) == 1
    m = node.twists[0]
    assert m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 == pytest.approx(1001.0, abs=1e-3)
    assert m.twist.twist.linear.x == pytest.approx(0.25)
    assert math.isnan(m.twist.twist.linear.z)
    cov = m.twist.covariance
    assert cov[0] == pytest.approx(0.03 ** 2) and cov[7] == pytest.approx(0.03 ** 2)
    assert cov[14] == -1.0 and cov[35] == -1.0       # z and rates unobserved
    status = json.loads(node.status[0].data)
    assert status['streaming'] and status['carried'] and status['source_x'] == 'rpm'


def test_nothing_is_published_before_the_board_clock_is_mapped():
    node = Node(mapped=False)
    node.bv = _bv()
    node._board_velocity_tick()
    assert node.twists == []                         # an arrival stamp would carry link jitter


def test_a_silent_board_reads_as_not_streaming():
    node = Node()
    node._board_velocity_tick()
    assert node.twists == []
    assert json.loads(node.status[0].data) == {'streaming': False}


def test_the_receiver_record_rides_the_status_and_is_absent_when_unknown():
    node = Node()
    node.bv = _bv()
    node._board_velocity_tick()
    assert 'receiver' not in json.loads(node.status[-1].data)   # older build: absent
    rec = {'accepted': 4, 'delivered': 4, 'replaced': 0, 'receive_age_ms': None,
           'rejected_by': {'expired': 2}, 'capture_board_s': 51.9}
    node.fc.board_velocity_record = lambda: rec
    node._board_velocity_status_t = 0.0
    node._board_velocity_tick()
    assert json.loads(node.status[-1].data)['receiver'] == rec
