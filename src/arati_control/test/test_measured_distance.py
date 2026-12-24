from types import SimpleNamespace

import pytest

from arati_control.fc import srot_protocol as sp
from arati_control.fc.base import DENIED
from arati_control.fc.srot_fc import SrotFC
from arati_control.fc.srot_moves import _build_params, _curve_deg


def test_distance_maps_signed_sway_metres_and_physical_speed():
    assert _build_params('move_distance', dict(
        target=-0.3, target_name='sway', speed_mps=0.2, timeout=10,
    )) == (10, -0.3, 0.2, 1.0, 10)


@pytest.mark.parametrize(('field', 'value'), [
    ('target', 0), ('target', float('nan')), ('target', 20.1),
    ('speed_mps', float('inf')), ('speed_mps', 0), ('timeout', 0),
    ('target_name', 'world'),
])
def test_distance_refuses_bad_fields(field, value):
    args = dict(target=-0.3, target_name='sway', speed_mps=0.2, timeout=10)
    args[field] = value
    with pytest.raises(ValueError):
        _build_params('move_distance', args)


def test_distance_requires_fresh_board_capability_and_depth_hold():
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    args = dict(target=0.3, target_name='surge', speed_mps=0.2, timeout=10)
    fc.get_mode = lambda: 'DEPTH_HOLD'
    result = fc.move('move_distance', **args)
    assert result.code == DENIED and 'capability' in result.reason
    fc.note_velocity_ingest()
    fc.get_mode = lambda: 'STABILIZE'
    result = fc.move('move_distance', **args)
    assert result.code == DENIED and 'DEPTH_HOLD' in result.reason
    ack = SimpleNamespace(result=sp.ACK_FAILED, command=sp.CMD_SROT_MOVE,
                          result_param2=sp.MOVE_DETAIL_VELOCITY_LOST)
    fc.master.messages['COMMAND_ACK'] = ack
    result = fc._relay_move_ack('move_distance', None, None, 0.1)
    assert 'fresh velocity' in result.reason


def test_a_lost_leg_says_what_the_board_said_even_when_its_words_come_after_its_answer():
    import threading
    import time
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    words = []
    fc.statustext_receipts = lambda since: list(words)
    threading.Timer(0.1, lambda: words.append((time.monotonic(), 4, 'DIST lost: tipped over'))).start()
    said = fc._terminal_reason('move_distance', None, result=sp.ACK_FAILED, detail=sp.MOVE_DETAIL_VELOCITY_LOST)
    assert said.endswith('(tipped over)')


@pytest.mark.parametrize('verb, loses_depth', [
    ('move_distance', True), ('set_depth', True), ('move_forward', False)])
def test_a_leg_that_reached_and_then_lost_depth_control_is_not_a_success(verb, loses_depth):
    """The board hands a finished move to STABILIZE only when depth is unhealthy.
    For a verb that holds depth that is a failure even though the ACK says REACHED."""
    import time
    from arati_control.fc.base import FAILED, SUCCEEDED
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    now = time.monotonic()
    fc.master.messages['COMMAND_ACK'] = SimpleNamespace(
        result=sp.ACK_ACCEPTED, command=sp.CMD_SROT_MOVE, progress=100,
        result_param2=sp.MOVE_DETAIL_REACHED, _mono=now)
    fc.master.messages['HEARTBEAT'] = SimpleNamespace(
        base_mode=128, custom_mode=sp.MODE_STABILIZE, _timestamp=time.time(),
        _mono=now + 0.01)
    result = fc._relay_move_ack(verb, None, None, 0.5)
    if loses_depth:
        assert result.code == FAILED and 'lost depth control' in result.reason
    else:
        assert result.code == SUCCEEDED


def test_a_failed_distance_move_says_what_the_flow_receiver_saw():
    """A leg closes on the board's flow; when it fails, the result names the
    receiver's verdict and the last sample's age (srot #230, #234)."""
    from types import SimpleNamespace as NS
    from arati_control.arati import Arati
    m = object.__new__(Arati)
    m._board = lambda verb, prog, **kw: NS(success=False, message='board refused: no fresh flow')
    m.fc = NS(board_velocity_verdict=lambda: 'REJECTING (40 rejected since boot: expired 40)',
              board_velocity_record=lambda: {'receive_age_ms': 412.0})
    res = m.move_distance(1.0)
    assert res.message.startswith('board refused: no fresh flow; flow at the board: REJECTING')
    assert 'expired 40' in res.message and '412 ms old' in res.message
    m.fc = NS()                                         # a link that counts nothing
    assert 'says nothing about camera flow' in m.move_distance(1.0).message
    m._board = lambda verb, prog, **kw: NS(success=True, message='reached')
    assert m.move_distance(1.0).message == 'reached'    # success is left alone


def test_a_leg_refused_for_one_late_speed_is_asked_for_again(monkeypatch):
    from types import SimpleNamespace as NS
    from arati_control import arati as module
    m = object.__new__(module.Arati)
    m.fc, m._abort_event = NS(), None
    monkeypatch.setattr(module.Arati, '_abort_fn', lambda self: False)
    late = NS(success=False, message='move_distance: denied (DIST needs DEPTH_HOLD and fresh velocity)')
    answers = [late, late, NS(success=True, message='completed')]
    m._board = lambda verb, prog, **kw: answers.pop(0)
    assert m.move_distance(1.0).success and not answers
    asked = []
    m._board = lambda verb, prog, **kw: asked.append(verb) or NS(success=False, message='tipped over')
    m.move_distance(1.0)
    assert len(asked) == 1, 'a leg that had begun is not flown twice'
    monkeypatch.setattr(module, 'START_AGAIN_S', 0.25)
    m._board = lambda verb, prog, **kw: late
    assert not m.move_distance(1.0).success, 'and it gives up'


CURVE = dict(target=2.0, target_name='surge', speed_mps=0.2, timeout=20.0, turn_deg=90.0)


def test_a_turn_belongs_to_a_surge_leg_the_board_can_fly():
    assert _curve_deg('move_distance', CURVE) == 90.0
    assert _curve_deg('move_distance', {**CURVE, 'turn_deg': 0.0, 'target_name': 'sway'}) == 0.0
    assert _curve_deg('move_distance', {**CURVE, 'target': -0.4, 'turn_deg': -90.0}) == -90.0
    for bad in ({'target_name': 'sway'}, {'turn_deg': 361.0}, {'turn_deg': float('nan')},
                {'target': 0.39}):                       # 90 degrees at 0.2 m/s: 46 deg/s
        with pytest.raises(ValueError):
            _curve_deg('move_distance', {**CURVE, **bad})


@pytest.mark.parametrize('rev, turn, flown', [(26, 90.0, True), (25, 90.0, False), (None, 90.0, False),
                                              (25, 0.0, True)])
def test_a_curve_goes_out_whole_and_only_to_a_board_that_flies_it(rev, turn, flown):
    """An older board ignores the turn and flies straight: 1.8 m from where it was sent."""
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    fc.note_velocity_ingest()
    fc.get_mode = lambda: 'POS_HOLD'
    fc.read_behaviour_rev = lambda *a, **k: rev
    sent = []

    def wire(command, **kw):
        if kw.get('p1') == sp.MOVE_DIST:
            sent.append(kw)
            return False                       # as a link that would not take it
        return True
    fc._command_long = wire
    result = fc.move('move_distance', **{**CURVE, 'turn_deg': turn})
    assert [kw['p7'] for kw in sent] == ([turn] if flown else [])
    if not flown:
        assert result.code == DENIED and '26' in result.reason and str(rev) in result.reason
