"""The board uplink runs on an explicit air bench, so the whole chain can be
measured against a tape before water. Water still needs the port rectifier."""
import time
from types import SimpleNamespace as NS

import pytest

from mongla_vision.flow.flow_frame import FlowFrameMixin


def _node(medium, refract):
    return NS(_control_velocity_enabled=True, _control_velocity_time=time.monotonic(),
              _cam='downward', _medium=medium, _cal_problem='', _mid=True, _fb_px=2.0,
              _intr=object(), _refract=refract)


@pytest.mark.parametrize('medium,refract,ok', [
    ('air', None, True),            # the dry bench: air calibration, no port
    ('water', object(), True),      # the vehicle: rectified port
    ('water', None, False),         # water without the port model: refused
    ('oil', None, False),           # anything else: refused
])
def test_which_media_may_feed_the_board(medium, refract, ok):
    assert FlowFrameMixin._control_flow_camera(_node(medium, refract)) is ok


def test_no_calibration_is_refused_in_air_too():
    n = _node('air', None)
    n._intr = None
    assert FlowFrameMixin._control_flow_camera(n) is False
