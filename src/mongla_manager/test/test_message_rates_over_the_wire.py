"""A clamped rate request is ACCEPTED; only the read-back shows the clamp (#615)."""
import os
import socket
import sys
import threading

os.environ.setdefault('MAVLINK20', '1')     # before pymavlink picks its dialect
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_srot_board as fb                # noqa: E402

import pytest                               # noqa: E402
from pymavlink import mavutil               # noqa: E402

from mongla_control.fc.srot_fc import SrotFC                  # noqa: E402
from mongla_control.fc.srot_params import rate_shortfalls    # noqa: E402

ATTITUDE = mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE


@pytest.fixture
def fc():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    host = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}',
                                      source_system=255, source_component=191)
    board = fb.FakeSrotBoard(port).start()
    host.wait_heartbeat(timeout=5)
    stop = threading.Event()

    def drain():                            # the manager's reader thread, reduced
        while not stop.is_set():
            host.recv_match(blocking=True, timeout=0.1)
    t = threading.Thread(target=drain, daemon=True)
    t.start()
    yield SrotFC(host, log=None)
    stop.set()
    t.join(1)
    board.close()
    host.close()


def test_a_rate_inside_the_floor_is_confirmed(fc):
    fc.set_message_rate(ATTITUDE, 50)
    got = fc.message_interval_hz(ATTITUDE, timeout=2.0)
    assert got == pytest.approx(50.0)
    assert rate_shortfalls({ATTITUDE: 50}, {ATTITUDE: got}) == []


def test_a_rate_past_the_floor_is_accepted_but_shown_clamped(fc):
    fc.set_message_rate(ATTITUDE, 100)
    got = fc.message_interval_hz(ATTITUDE, timeout=2.0)
    assert got == pytest.approx(50.0), 'the board clamps to its 20 ms floor'
    lines = rate_shortfalls({ATTITUDE: 100}, {ATTITUDE: got})
    assert len(lines) == 1 and 'runs 50.0 Hz' in lines[0]
