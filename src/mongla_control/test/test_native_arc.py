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


@pytest.mark.parametrize('reported, admitted', [(None, False), (15, False), (16, True), (17, True)])
def test_arc_is_refused_by_a_board_older_than_the_signed_arc(reported, admitted):
    """Below revision 16 one sign of the arc turns the wrong way (srot #134)."""
    from mongla_control.fc.base import DENIED
    from mongla_control.fc.srot_fc import SrotFC
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    fc.read_behaviour_rev = lambda *a, **k: reported
    sent = []
    fc._send_move = lambda *a, **k: sent.append(a) or (_ for _ in ()).throw(RuntimeError('sent'))
    try:
        result = fc.move('move_arc', duration=3.0, target=-20.0, gain=25.0, timeout=9.0)
    except Exception:
        result = None                      # it got past the gate and tried to transmit
    if admitted:
        assert result is None or 'behaviour revision' not in (result.reason or '')
    else:
        assert result is not None and result.code == DENIED
        assert 'behaviour revision' in result.reason and '16' in result.reason
        assert not sent


def test_the_arc_floor_is_not_below_what_the_firmware_proposed():
    assert sp.ARC_MIN_BEHAVIOUR_REV == 16
