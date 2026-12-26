"""`travel`: metres and speed off the camera's path, and never an old number as a new one."""
import math
from types import SimpleNamespace

import pytest

from arati_control.arati import Arati
from arati_control.flow_path import FlowPath, Travel


class _Log:
    info = warning = error = debug = lambda self, *_a, **_k: None


def _drive(path, t, seconds, vx, vy, heading_deg):
    for _ in range(round(seconds / 0.02)):
        t += 0.02
        path.add(t, vx, vy, math.radians(heading_deg))
    return t


def _rig(board=None):
    path, clock = FlowPath(), [100.0]
    fc = SimpleNamespace(armed_state=lambda: False, get_attitude=lambda: None)
    arati = Arati(fc, _Log(), travel_provider=lambda: Travel.of(path.summary(clock[0]), board))
    return arati, path, clock


@pytest.mark.parametrize('heading', [0.0, 90.0, 200.0, 359.0])
def test_a_leg_is_read_along_and_across_the_heading_at_the_mark(heading):
    arati, path, clock = _rig()
    clock[0] = _drive(path, 100.0, 1.0, 0.2, 0.0, heading)      # before the mark: not counted
    assert arati.travel(phase='mark').success
    clock[0] = _drive(path, clock[0], 5.0, 0.2, 0.0, heading)
    clock[0] = _drive(path, clock[0], 2.0, 0.0, -0.1, heading)
    now, leg = arati.travel_provider(), None
    leg = now.since(arati._travel_mark)
    # The change of velocity between the two parts is one 0.02 s interval.
    assert leg.forward_m == pytest.approx(1.0, abs=0.003)
    assert leg.right_m == pytest.approx(-0.2, abs=0.003)
    r = arati.travel()
    assert r.success and r.final_value == pytest.approx(math.hypot(1.0, 0.2), abs=0.003)
    assert 'since the mark' in r.message and 'seen throughout' in r.message


def test_a_turn_after_the_mark_does_not_turn_the_leg():
    """Out 1 m, turn right, 1 m: that is forward and right of where it was marked."""
    arati, path, clock = _rig()
    clock[0] = _drive(path, 100.0, 0.1, 0.0, 0.0, 30.0)
    arati.travel(phase='mark')
    clock[0] = _drive(path, clock[0], 5.0, 0.2, 0.0, 30.0)
    clock[0] = _drive(path, clock[0], 5.0, 0.2, 0.0, 120.0)
    leg = arati.travel_provider().since(arati._travel_mark)
    assert (leg.forward_m, leg.right_m) == pytest.approx((1.0, 1.0), abs=0.005)
    assert leg.length_m == pytest.approx(2.0, abs=0.005)


def test_a_camera_that_went_quiet_is_a_failure_and_a_lower_bound():
    arati, path, clock = _rig()
    clock[0] = _drive(path, 100.0, 5.0, 0.2, 0.0, 0.0) + 2.0
    r = arati.travel()
    assert not r.success and 'NOT MEASURING' in r.message and 'not all of it measured' in r.message
    assert 'camera speed unknown' in r.message
    assert r.final_value == pytest.approx(1.0, abs=0.005)       # what it did see is still said


def test_a_restarted_path_is_not_measured_from_an_old_mark():
    arati, path, clock = _rig()
    clock[0] = _drive(path, 100.0, 5.0, 0.2, 0.0, 0.0)
    arati.travel(phase='mark')
    old = arati._travel_mark
    path.reset()                                                # the board armed
    clock[0] = _drive(path, clock[0], 1.0, 0.3, 0.0, 0.0)
    assert arati.travel_provider().since(old) is None
    r = arati.travel()
    assert 'since the last arm or disarm' in r.message
    assert r.final_value == pytest.approx(0.3, abs=0.007)


def test_no_camera_is_a_failure_with_no_number():
    arati, _path, _clock = _rig()
    for r in (arati.travel(), arati.travel(phase='mark')):
        assert not r.success and math.isnan(r.final_value)
    arati.travel_provider = None
    assert not arati.travel().success
    assert not arati.travel(phase='start').success


def test_the_boards_speed_is_beside_the_cameras():
    arati, path, clock = _rig(board={'vx': 0.18, 'vy': -0.02, 'sigma': 0.03, 'source_x': 'rpm'})
    clock[0] = _drive(path, 100.0, 1.0, 0.2, 0.0, 0.0)
    msg = arati.travel().message
    assert '+0.20 / +0.00 m/s' in msg and 'board model +0.18 / -0.02 (sigma 0.03)' in msg
