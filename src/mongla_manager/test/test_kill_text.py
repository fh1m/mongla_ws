"""The kill line names why, when the board says (#615)."""
from mongla_manager.node_support import _kill_text


def test_the_three_states_are_unchanged_without_a_reason():
    assert _kill_text(None).startswith('UNKNOWN')
    assert _kill_text(False) == 'clear'
    assert _kill_text(True) == 'ENGAGED'


def test_an_encoder_fault_is_named():
    assert _kill_text(True, True) == 'ENGAGED (encoder fault latched)'


def test_engaged_without_a_fault_is_not_called_off():
    """Value 1 (OFF) and any other nonzero reason both read KILL_FAULT 0."""
    assert _kill_text(True, False) == 'ENGAGED (not an encoder fault)'


def test_a_fault_never_outranks_an_unknown_or_clear_state():
    assert _kill_text(None, True).startswith('UNKNOWN')
    assert _kill_text(False, True) == 'clear'


def _connect_kill_line(named):
    import re

    import pytest
    pytest.importorskip('pymavlink')
    from mongla_manager import connect_report, srot_connect as sc
    snap = sc.Snapshot()
    snap.named = dict(named)
    text = re.sub(r'\x1b\[[0-9;]*m', '', '\n'.join(connect_report.render(snap, None)))
    return next(line for line in text.splitlines() if 'kill switch' in line)


def test_connect_names_the_reason_beside_the_kill_state():
    assert 'encoder fault latched' in _connect_kill_line({'KILL': 1.0, 'KILL_FAULT': 1.0})
    assert 'not an encoder fault' in _connect_kill_line({'KILL': 1.0, 'KILL_FAULT': 0.0})
    line = _connect_kill_line({'KILL': 1.0, 'KILL_FAULT': float('nan')})
    assert 'ENGAGED' in line and 'fault' not in line
    assert 'fault' not in _connect_kill_line({'KILL': 0.0, 'KILL_FAULT': 1.0})
