"""`/arati/imu` publishes every board sample once, each on its own stamp.

A 50 Hz timer reading pymavlink's one-slot cache of a 50 Hz stream aliases.
Measured on the vehicle 2026-09-15: 384 of 2501 messages were repeats and 42.4
of the board's 44.0 Hz got out; queued, 2160 of 2160 unique at 44.0 Hz. `_drain_imu` is driven for real here.
"""
from collections import deque

from arati_manager.auv_manager_node import AUVManagerNode


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Clock:
    ready = True

    def to_host(self, board_s):
        return 1000.0 + board_s


class _Node:
    _drain_imu = AUVManagerNode._drain_imu

    def __init__(self):
        self._imu_clock = _Clock()
        self._imu_q, self._att_q = deque(maxlen=64), deque(maxlen=64)
        self._imu_last_ms = None
        self.out = []

    def _publish_imu(self, stamp_s, imu_msg=None, att_msg=None):
        self.out.append((stamp_s, imu_msg.time_boot_ms,
                         None if att_msg is None else att_msg.time_boot_ms))


def _imu(ms):
    return _Msg(time_boot_ms=ms)


def test_a_burst_of_samples_is_all_published_in_order_on_own_stamps():
    n = _Node()
    for ms in (1000, 1020, 1040):
        n._att_q.append(_imu(ms))
        n._imu_q.append(_imu(ms))
    n._drain_imu()
    assert [o[1] for o in n.out] == [1000, 1020, 1040]
    assert [round(o[0], 3) for o in n.out] == [1001.0, 1001.02, 1001.04]
    assert all(o[1] == o[2] for o in n.out), 'paired with its own ATTITUDE'


def test_a_repeat_is_never_published_twice():
    n = _Node()
    n._imu_q.extend([_imu(1000), _imu(1000), _imu(980)])
    n._drain_imu()
    n._imu_q.append(_imu(1000))
    n._drain_imu()
    assert [o[1] for o in n.out] == [1000]


def test_attitude_arriving_after_its_imu_is_paired_on_the_next_drain_or_previous():
    """Wire order is not a contract. With only an older ATTITUDE known, the
    older one is used -- never a later one."""
    n = _Node()
    n._att_q.extend([_imu(980), _imu(1040)])
    n._imu_q.append(_imu(1000))
    n._drain_imu()
    assert n.out[0][2] == 980


def test_nothing_is_stamped_before_the_board_clock_is_mapped():
    n = _Node()
    n._imu_clock.ready = False
    n._imu_q.append(_imu(1000))
    n._drain_imu()
    assert n.out == [] and not n._imu_q


def test_every_attitude_in_a_burst_gives_its_rates_and_wakes_the_tick():
    """The camera's rotation correction reads `/arati/imu_rates`. Polled from the one-slot
    cache it had 60 ms holes at the 99th percentile (pool logs, 2026-12-15; BUGS.md B-199)."""
    from types import SimpleNamespace as NS
    out, woken = [], []
    n = AUVManagerNode.__new__(AUVManagerNode)
    clock = NS(ready=True, steps=0, add=lambda *_: None, fit=lambda: True, to_host=lambda s: 1000.0 + s)
    vector = lambda: NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id=''), vector=NS())
    n.__dict__.update(
        _imu_clock=clock, _imu_clock_fit_t=1e30, _imu_clock_ok=True, _imu_clock_warned=False, _imu_last_ms=None,
        _imu_q=deque(), _att_q=deque(), _rate_q=deque(), _gyro_arrived=NS(trigger=lambda: woken.append(1)),
        _Vector3Stamped=vector, imu_rates_publisher=NS(publish=out.append), _publish_imu=lambda *_a, **_k: None,
        fc=NS(get_angular_rates=lambda m: dict(board_ms=m.time_boot_ms, host_recv_s=1.0, roll_rate=0.0,
                                               pitch_rate=m.time_boot_ms / 1e3, yaw_rate=0.0)))
    for ms in (1000, 1020, 1040):
        n._note_attitude(_imu(ms))
        n._note_imu(_imu(ms))
    assert len(woken) == 6, 'each arrival wakes the tick; nothing waits for a timer'
    n._imu_rates_tick()
    n._imu_rates_tick()
    assert [round(m.vector.x, 2) for m in out] == [1.0, 1.02, 1.04], 'each sample once, in order'
    assert [round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 2) for m in out] == [1001.0, 1001.02, 1001.04]
