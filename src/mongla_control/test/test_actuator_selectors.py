"""Actual public actuator paths must not round a physical output identity."""
import math
import pytest

from mongla_control.fc.base import FIRE_DENIED
from mongla_control.fc.srot_payload import SrotPayload
from mongla_control.errors import MovementError
from mongla_control.vision_verbs import _parse_channels
from test_srot_fc import _fc
from test_mongla import _mongla


@pytest.mark.parametrize('bad', [1.9, 8.9, -0.9, math.nan, math.inf, 1e30])
def test_motor_selector_refused_before_output(bad):
    fc = _fc()
    # Armed, so the refusal can only come from the selector: unarmed, the
    # ARMED check refused first and this test passed with no selector check.
    fc.is_armed = lambda: True
    ok, why = fc.motor_test(bad, 10, 0.01)
    assert not ok and 'motor' in why, why
    assert not fc.master.mav.sent


@pytest.mark.parametrize('bad', [9.9, -0.9, math.nan, math.inf, 1e30])
def test_servo_selector_refused_before_output(bad):
    fc = _fc()
    with pytest.raises(ValueError):
        fc.set_servo(bad, 1600)
    assert not fc.master.mav.sent


@pytest.mark.parametrize('bad', [9.9, -0.9, math.nan, math.inf])
def test_payload_selector_refused_before_role_or_wire(bad):
    fc = _fc()
    result = SrotPayload(fc).fire(bad)
    assert result.code == FIRE_DENIED
    assert not fc.master.mav.sent


@pytest.mark.parametrize('bad', ['9.9', '1,junk,2', 'nan', 'inf'])
def test_csv_refuses_invalid_identity(bad):
    with pytest.raises(MovementError):
        _parse_channels(bad)


def test_valid_integer_identities_and_unassigned_marker_survive():
    assert _parse_channels('9, 10.0, 0, 17') == [9, 10, 0, 17]
    fc = _fc()
    fc.set_servo(9.0, 1600)
    assert fc.master.mav.sent[-1][2][0] == 9.0


def test_facade_does_not_truncate_before_driver_validation():
    m = _mongla()
    assert not m.motor_test(target=1.9).success
    assert not m.fire(9.9).success
    assert not m.fc.calls
