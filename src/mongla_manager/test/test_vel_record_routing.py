"""VEL_REC shares DEBUG_FLOAT_ARRAY with the PID trace: it must reach the link
object, and the trace must not lose a frame to it (srot #234)."""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
from mongla_manager.auv_manager_node import route_float_array  # noqa: E402


def test_vel_rec_goes_to_the_link_and_the_trace_keeps_its_frames():
    trace, rec = [], []
    for name in (b'VEL_REC\x00\x00\x00', 'CTRL_TRACE', b'NAV_TIMING'):
        route_float_array(NS(name=name), trace.append, rec.append)
    assert [m.name for m in rec] == [b'VEL_REC\x00\x00\x00']
    assert [m.name for m in trace] == ['CTRL_TRACE', b'NAV_TIMING']


def test_a_link_without_the_hook_loses_nothing():
    trace = []
    route_float_array(NS(name='VEL_REC'), trace.append, None)
    assert len(trace) == 1
