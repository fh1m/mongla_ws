"""An actual ClockMap discontinuity starts a new IMU timestamp epoch."""
from collections import deque
from types import SimpleNamespace as NS

import pytest

from mongla_manager.node_telemetry import TelemetryMixin
from mongla_vision.flow.flow_timing import ClockMap


def vector_message():
    return NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id=''), vector=NS())


class Node(TelemetryMixin):
    def __init__(self):
        self._imu_clock = ClockMap()
        self._imu_clock_fit_t = 1e30  # the test refits explicitly after enough pairs
        self._imu_clock_ok = True
        self._imu_clock_warned = False
        self._imu_last_ms = None
        self._imu_q, self._att_q = deque(), deque()
        self._att_by_ms = {}
        self._board_stamp = (1000.0, 1.0)
        self.out = []
        self.rates = None
        self.fc = NS(get_angular_rates=lambda: self.rates)
        self._Vector3Stamped = vector_message
        self.imu_rates_publisher = NS(publish=lambda msg: None)

    def get_logger(self):
        return NS(info=lambda msg: None, warning=lambda msg: None)

    def _publish_imu(self, stamp_s, imu_msg=None, att_msg=None):
        self.out.append((stamp_s, imu_msg, att_msg))

    def tick(self, board_s, host_s):
        self.rates = dict(board_ms=round(board_s * 1000), host_recv_s=host_s,
                          pitch_rate=0.0, roll_rate=0.0, yaw_rate=0.0)
        self._imu_rates_tick()


def mapped_node():
    node = Node()
    for n in range(61):
        node._imu_clock.add(100.0 + n * .02, 1000.0 + n * .02)
    assert node._imu_clock.fit() and node._imu_clock.ready
    imu = NS(time_boot_ms=101200, epoch='old')
    node._att_q.append(imu)
    node._imu_q.append(imu)
    node._drain_imu()
    assert node._imu_last_ms == 101200
    return node


@pytest.mark.parametrize('reset_board', [True, False], ids=['board-reboot', 'host-clock-step'])
def test_discontinuity_clears_all_epoch_state_and_resumes_with_paired_attitude(reset_board):
    node = mapped_node()
    # In-flight old-epoch data must not be reinterpreted under the new map.
    old = NS(time_boot_ms=101220, epoch='old')
    node._imu_q.append(old)
    node._att_q.append(old)
    board_start = .1 if reset_board else 101.22
    host_start = 1001.22 if reset_board else 1011.22
    node.tick(board_start, host_start)
    assert node._imu_clock.steps == 1 and not node._imu_clock.ready
    assert node._imu_last_ms is None
    assert not node._imu_q and not node._att_q and not node._att_by_ms
    assert node._board_stamp is None

    for n in range(1, 62):
        node.tick(board_start + n * .02, host_start + n * .02)
    assert node._imu_clock.fit() and node._imu_clock.ready
    ms = round((board_start + 1.24) * 1000)
    att = NS(time_boot_ms=ms, epoch='new')
    imu = NS(time_boot_ms=ms, epoch='new')
    node._att_q.append(att)
    node._imu_q.append(imu)
    node.tick(board_start + 1.24, host_start + 1.24)
    assert node.out[-1][1] is imu and node.out[-1][2] is att
    assert node.out[-1][0] == pytest.approx(host_start + 1.24)
    assert len(node.out) == 2
    node._imu_q.extend([imu, NS(time_boot_ms=ms - 20)])
    node._drain_imu()
    assert len(node.out) == 2, 'normal in-epoch duplicate/out-of-order filtering survives'


def test_ordinary_clock_pairs_do_not_reset_existing_watermark_or_attitude():
    node = mapped_node()
    att = node._att_by_ms[101200]
    node.tick(101.22, 1001.22)
    assert node._imu_clock.steps == 0
    assert node._imu_last_ms == 101200
    assert node._att_by_ms[101200] is att
