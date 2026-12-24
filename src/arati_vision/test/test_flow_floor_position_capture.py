"""The surveyed floor uses a usable pose at capture time, not arrival time."""
import math
import time
from types import SimpleNamespace as NS

import pytest

from arati_vision.flow.flow_floor import FlowFloorMixin  # noqa: E402
from arati_vision.flow.flow_dive import FlowDiveMixin
from arati_vision.flow.flow_setup import FlowSetupMixin
from arati_vision.flow.flow_frame import FlowFrameMixin


class Floor(FlowFloorMixin, FlowDiveMixin, FlowSetupMixin, FlowFrameMixin):
    def __init__(self):
        self._floor_pts = [(0., 0., 1.28), (17.5, 0., 2.)]
        self._pool_depth = math.nan
        self._odom_xy = None


def state(age, *, usable=True, x=17.5):
    stamp = time.time() - age
    sec = int(stamp)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=int((stamp - sec) * 1e9))),
              frame='pool', anchored=True, fixes=1, usable=usable,
              x_m=x, y_m=0., sigma_xy_m=.05)


@pytest.mark.parametrize('age,usable', [(2., True), (-.6, True), (.01, False)])
def test_old_future_or_unusable_position_cannot_select_the_floor(age, usable):
    floor = Floor()
    floor._on_loc_state(state(age, usable=usable))
    assert floor._odom_xy is None
    assert floor._floor_depth_now(time.monotonic()) == pytest.approx(1.64)
    assert floor._floor_source == 'survey, no position'


def test_no_capture_stamp_cannot_refresh_the_survey_position():
    floor = Floor()
    floor._on_loc_state(state(.01))
    assert floor._odom_xy is not None
    message = state(.01)
    message.header.stamp = NS(sec=0, nanosec=0)
    floor._on_loc_state(message)
    assert floor._odom_xy is None


def test_capture_expires_before_a_recent_delivery():
    floor = Floor()
    floor._on_loc_state(state(.2))
    assert floor._floor_depth_now(time.monotonic()) == pytest.approx(2.)
    assert floor._floor_depth_now(time.monotonic() + .35) == pytest.approx(1.64)


def test_older_usable_position_does_not_replace_a_newer_one():
    floor = Floor()
    floor._on_loc_state(state(.05, x=0.))
    floor._on_loc_state(state(.2, x=17.5))
    assert floor._floor_depth_now(time.monotonic()) == pytest.approx(1.28)


def test_permitted_clock_lead_consumes_the_same_freshness_budget():
    floor = Floor()
    floor._on_loc_state(state(-.4))
    assert floor._floor_depth_now(time.monotonic()) == pytest.approx(2.)
    assert floor._floor_depth_now(time.monotonic() + .15) == pytest.approx(1.64)


def test_a_fresh_usable_position_still_selects_the_survey():
    floor = Floor()
    floor._on_loc_state(state(.01))
    assert floor._floor_depth_now(time.monotonic()) == pytest.approx(2.)
    assert floor._floor_source == 'survey'
