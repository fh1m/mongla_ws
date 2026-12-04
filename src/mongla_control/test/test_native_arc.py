"""Native ARC reaches the stock wire encoding without falling back to a timed leg."""
from types import SimpleNamespace

import pytest

from mongla_control.commands import COMMANDS, fields_for
from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_moves import _build_params


@pytest.mark.parametrize('rate', [-30.0, 30.0])
def test_arc_maps_signed_rate_into_aux(rate):
    request = SimpleNamespace(duration=3.0, target=rate, gain=25.0, timeout=9.0,
                              set_fields=['duration', 'target', 'gain', 'timeout'])
    goal = fields_for('move_arc', request)
    assert _build_params('move_arc', goal) == (sp.MOVE_ARC, 3.0, 0.25, rate, 9.0)


def test_arc_requires_duration_and_rate():
    assert COMMANDS['move_arc']['required'] == ['duration', 'target']
    request = SimpleNamespace(duration=3.0, target=0.0, gain=25.0, timeout=9.0,
                              set_fields=['duration'])
    with pytest.raises(ValueError, match='target'):
        fields_for('move_arc', request)


@pytest.mark.parametrize('invalid', [
    {'duration': 0.0}, {'target': 0.0}, {'target': float('nan')},
    {'target': 361.0}, {'gain': 0.0}, {'gain': 101.0}, {'timeout': 1.0},
])
def test_arc_rejects_invalid_parameters_before_admission(invalid):
    goal = dict(duration=3.0, target=-20.0, gain=25.0, timeout=9.0)
    goal.update(invalid)
    with pytest.raises(ValueError):
        _build_params('move_arc', goal)
