"""The board takes sticks from one sender at a time and drops the rest in silence.

With Bondor still streaming, a vision approach ran its whole loop, reported its
result and moved nothing (B-168). The board names the holder in PILOT_SRC.
"""
import math
import threading
import time
from types import SimpleNamespace

import pytest

from mongla_control.errors import MovementError
from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.vision_verbs import _require_srot_vision_mode

BONDOR = 255 * 256 + 190
US = sp.SOURCE_SYSID * 256 + sp.SOURCE_COMPID


def board(value, age=0.0, mode='DEPTH_HOLD'):
    fc = SrotFC.__new__(SrotFC)
    fc._named_cache = {} if value is None else {
        sp.PILOT_SRC_NAME: (float(value), time.monotonic() - age)}
    fc._drain_named = lambda: None
    fc.get_mode = lambda: mode
    return fc


def test_a_drive_is_refused_while_bondor_holds_the_sticks():
    with pytest.raises(MovementError, match='255/190'):
        _require_srot_vision_mode(board(BONDOR), None, 'vision_align')


def test_staying_in_stabilize_does_not_skip_the_check():
    with pytest.raises(MovementError, match='255/190'):
        _require_srot_vision_mode(board(BONDOR, mode='STABILIZE'), None, 'drive', keep_mode=True)


@pytest.mark.parametrize('value,age', [
    (US, 0.0), (math.nan, 0.0), (None, 0.0), (BONDOR, 2.0),
    (math.inf, 0.0), (-1, 0.0), (70000, 0.0), (BONDOR + .5, 0.0)])
def test_ours_nobodys_an_old_or_a_broken_report_does_not_refuse(value, age):
    assert _require_srot_vision_mode(board(value, age), None, 'vision_align') == 'DEPTH_HOLD'


def test_the_report_is_read_off_the_wire_and_its_end_clears_it():
    fc = SrotFC.__new__(SrotFC)
    fc._named_cache, fc._flare_lock = {}, threading.Lock()
    fc._drain_named = lambda: None
    fc.note_named_value(SimpleNamespace(name='PILOT_SRC', value=float(BONDOR)))
    assert fc.other_pilot() == '255/190'
    fc.note_named_value(SimpleNamespace(name='PILOT_SRC', value=math.nan))
    assert fc.other_pilot() == ''
