"""VEL_REC and PH_REC share DEBUG_FLOAT_ARRAY with the PID trace: each must reach its
reader on the link object, and the trace must not lose a frame to them (srot #234, #227)."""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
from arati_manager.auv_manager_node import route_float_array  # noqa: E402


def test_each_record_goes_to_its_reader_and_the_trace_keeps_its_frames():
    trace, vel, hold = [], [], []
    for name in (b'VEL_REC\x00\x00\x00', 'CTRL_TRACE', b'PH_REC\x00\x00\x00\x00', b'NAV_TIMING'):
        route_float_array(NS(name=name), trace.append, {'VEL_REC': vel.append, 'PH_REC': hold.append})
    assert [m.name for m in vel] == [b'VEL_REC\x00\x00\x00']
    assert [m.name for m in hold] == [b'PH_REC\x00\x00\x00\x00']
    assert [m.name for m in trace] == ['CTRL_TRACE', b'NAV_TIMING']


def test_a_link_without_the_hook_loses_nothing():
    trace = []
    route_float_array(NS(name='VEL_REC'), trace.append, {'VEL_REC': None})
    route_float_array(NS(name='VEL_REC'), trace.append)
    assert len(trace) == 2


def test_the_manager_routes_both_records():
    import inspect

    from arati_control.fc.srot_uplink import SrotUplink
    from arati_manager.auv_manager_node import AUVManagerNode
    code = inspect.getsource(AUVManagerNode)
    for hook in ('note_velocity_record', 'note_hold_record'):
        assert callable(getattr(SrotUplink, hook)) and f"'{hook}'" in code
