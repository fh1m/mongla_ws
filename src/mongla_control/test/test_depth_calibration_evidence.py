"""A reference reset requires observed disarm and finite fresh depth evidence."""
import math
import time
import pytest

from test_mongla import _mongla


def prepare(*, depth=-0.05, armed=False, age=0.0):
    m = _mongla(armed=False, depth=depth)
    m.fc.armed_state = lambda: armed
    m.fc.get_attitude_age = lambda: age
    m.fc.get_depth_sample = lambda: (m.fc.get_attitude()['depth'], time.monotonic()-age)
    return m


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_nonfinite_pre_depth_never_starts_reference_reset(bad):
    m = prepare(depth=bad)
    result = m.calibrate_depth(settle_s=0)
    assert not result.success
    assert ('calibrate_barometer',) not in m.fc.calls


@pytest.mark.parametrize('state', [None, True])
def test_unknown_or_now_armed_refuses_even_if_old_boolean_was_disarmed(state):
    m = prepare(armed=state)
    result = m.calibrate_depth(settle_s=0)
    assert not result.success
    assert ('calibrate_barometer',) not in m.fc.calls


def test_old_zero_cannot_verify_calibration_without_new_depth_receipt():
    m = prepare(depth=0.0)
    old = time.monotonic() - 0.02
    m.fc.get_depth_sample = lambda: (0.0, old)
    result = m.calibrate_depth(settle_s=0)
    assert not result.success
    assert 'unverified' in result.message


def test_a_new_finite_near_zero_depth_can_verify():
    m = prepare()
    assert m.calibrate_depth(settle_s=0).success
