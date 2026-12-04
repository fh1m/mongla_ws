from types import SimpleNamespace as NS

import pytest

from mongla_control.commands import fields_for
from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_moves import _build_params


@pytest.mark.parametrize('verb, angle, selector', [
    ('turn', 30.0, sp.TURN_ABSOLUTE),
    ('yaw_left', -30.0, sp.TURN_RELATIVE),
    ('yaw_right', 30.0, sp.TURN_RELATIVE),
])
def test_native_turn_rate_keeps_turn_direction(verb, angle, selector):
    goal = NS(target=30.0, timeout=15.0, settle=0.0, yaw_rate_deg_s=22.0,
              set_fields=['target', 'timeout', 'yaw_rate_deg_s'])
    assert _build_params(verb, fields_for(verb, goal)) == (
        sp.MOVE_TURN, angle, 22.0, float(selector), 15.0)
    assert _build_params(verb, dict(target=30.0))[2] == 0.0


@pytest.mark.parametrize('rate', [-30.0, 0.5, 1.0, 361.0, float('nan')])
def test_unsupported_explicit_rate_is_never_silently_defaulted(rate):
    with pytest.raises(ValueError):
        _build_params('turn', dict(target=30.0, yaw_rate_deg_s=rate))
