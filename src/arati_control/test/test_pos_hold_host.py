"""POS_HOLD on the host: named, gated on the board revision, kept by the stick verbs,
graded by the same depth guard as DEPTH_HOLD, and entered by bottom_track before
its first leg."""
import ast
import inspect

import pytest

from arati_control.fc import srot_protocol as sp
from arati_control.fc import srot_telemetry as tel
from arati_control.fc.srot_fc import SrotFC
from arati_control.vision_verbs import _require_srot_vision_mode

from test_go_to_depth_hold_gate import _snapshot


def _fc(rev, mode='DEPTH_HOLD'):
    fc = SrotFC.__new__(SrotFC)
    fc.read_behaviour_rev = lambda *a, **k: rev
    sent = []
    fc._command_long = lambda *a, **k: sent.append(k) or False
    fc._named_cache = {}
    fc._drain_named = lambda: None
    fc.get_mode = lambda: mode
    fc.set_mode_calls = []
    return fc, sent


@pytest.mark.parametrize('rev', [None, 22])
def test_pos_hold_is_refused_before_sending_on_an_older_board(rev):
    fc, sent = _fc(rev)
    ok, why = SrotFC.set_mode(fc, 'POS_HOLD')
    assert not ok and 'revision 23' in why and not sent


def test_pos_hold_is_asked_for_again_when_the_board_had_no_fresh_speed():
    fc, sent = _fc(23)
    fc._command_long = lambda *a, **k: sent.append(k)
    fc._vehicle_hb = lambda: None
    fc._ack_for = lambda *a, **k: None
    fc._statustext = lambda *a, **k: 'POS_HOLD refused: no fresh flow or pose'
    ok, why = SrotFC.set_mode(fc, 'POS_HOLD', timeout=2.5)
    assert not ok and 'no fresh flow' in why and len(sent) == 3
    del sent[:]
    SrotFC.set_mode(fc, 'DEPTH_HOLD', timeout=1.3)
    assert len(sent) == 1, 'every other mode is asked for once'


def test_pos_hold_is_sent_as_custom_mode_16_on_rev_23():
    fc, sent = _fc(23)
    SrotFC.set_mode(fc, 'POS_HOLD')
    assert sent and sent[0]['p2'] == float(sp.MODE_POS_HOLD) == 16.0


def test_a_stick_verb_stays_in_pos_hold():
    fc, _ = _fc(23, mode='POS_HOLD')
    fc.set_mode = lambda *a, **k: pytest.fail('POS_HOLD must not be switched to DEPTH_HOLD')
    assert _require_srot_vision_mode(fc, None, 'vision_align') == 'POS_HOLD'


def test_the_depth_guard_grades_pos_hold_like_depth_hold():
    assert tel.SrotTelemetry.depth_hold_refusal(_snapshot(mode='POS_HOLD'), 'POS_HOLD') == ''
    assert tel.SrotTelemetry.depth_hold_refusal(_snapshot(mode='DEPTH_HOLD'), 'POS_HOLD') \
        == 'board left POS_HOLD'
    assert tel.SrotTelemetry.depth_hold_refusal(_snapshot(mode='POS_HOLD', baro=False), 'POS_HOLD')


def test_bottom_track_holds_on_flow_before_its_first_leg():
    from arati_planner.missions import bottom_track
    calls = [n.func.attr for n in ast.walk(ast.parse(inspect.getsource(bottom_track.run)))
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
    assert calls.index('set_mode') < calls.index('move_distance')
    assert calls.index('set_depth') < calls.index('set_mode')


