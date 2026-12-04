"""Revision-15 REACHED and still-armed board-mode evidence must agree."""
from types import SimpleNamespace

import pytest

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_motion import SrotMotion


@pytest.mark.parametrize('mode,armed,reached,allow_stabilize,ok', [
    ('AUTO', True, False, True, True),
    ('DEPTH_HOLD', True, True, True, True),
    ('DEPTH_HOLD', True, False, True, False),
    ('STABILIZE', True, True, True, True),
    ('STABILIZE', True, True, False, False),
    ('SURFACE', True, True, True, False),
    ('MANUAL', True, True, True, False),
    ('DEPTH_HOLD', False, True, True, False),
])
def test_terminal_handoff_needs_explicit_reached_and_fresh_armed_state(
        mode, armed, reached, allow_stabilize, ok):
    hb = SimpleNamespace(_mono=11.0, custom_mode=sp.mode_int(mode),
                         base_mode=128 if armed else 0)
    fc = SimpleNamespace(_vehicle_hb=lambda: hb)
    why = SrotMotion._cut_short_by_mode_change(
        fc, 10.0, reached=reached, allow_stabilize=allow_stabilize)
    assert (why is None) == ok


def test_explicit_reached_cannot_substitute_for_an_ack_receipt_timestamp():
    fc = SimpleNamespace(_vehicle_hb=lambda: None)
    assert 'receipt stamp' in SrotMotion._cut_short_by_mode_change(
        fc, float('nan'), reached=True)
