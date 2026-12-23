"""What the seam audit of 2026-12-23 found, each as the wire would show it.

A lost result frame, a dive deeper than 3 m, a board at half gain, a silent link
and a reflashed board. Every one of these failed on the code before it.
"""
import math
import threading
import time
from types import SimpleNamespace

import pytest

import arati_control.fc.srot_moves as moves
import arati_control.fc.srot_motion as motion
import arati_control.motion_vision as mv
from arati_control import actuation_model as am
from arati_control.arati import Arati
from arati_control.errors import NotArmedError
from arati_control.fc import srot_protocol as sp
from arati_control.fc.base import SUCCEEDED, TIMEOUT
from arati_control.fc.srot_fc import SrotFC


class _Board:
    """Hengla's side of SROT_MOVE: progress every 50 ms, one result frame that may
    be lost, and the same answer again for a token it knows."""

    def __init__(self, lose_result=True, answers_again=True, lose_all=False):
        self.lose_result, self.answers_again, self.lose_all = lose_result, answers_again, lose_all
        self.sent, self.messages, self.mav = [], {}, self
        self.fc, self.done = None, set()
        self._beat()

    def _beat(self):
        self.messages['HEARTBEAT'] = SimpleNamespace(
            base_mode=128, custom_mode=sp.MODE_DEPTH_HOLD, _mono=time.monotonic())

    def _reply(self, token, result, progress=0, detail=0):
        self._beat()
        ack = SimpleNamespace(command=sp.CMD_SROT_MOVE, result=result, progress=progress,
                              result_param2=(token << sp.MOVE_TOKEN_SHIFT) | detail,
                              target_system=sp.SOURCE_SYSID, target_component=sp.SOURCE_COMPID,
                              get_srcSystem=lambda: sp.VEHICLE_SYSID,
                              get_srcComponent=lambda: sp.VEHICLE_COMPID,
                              get_type=lambda: 'COMMAND_ACK', _mono=time.monotonic())
        self.fc.note_command_ack(ack)
        threading.Timer(0.05, self._beat).start()     # the next 10 Hz heartbeat

    def command_long_send(self, _s, _c, command, _conf, p1, p2, p3, p4, p5, p6, p7):
        if command != sp.CMD_SROT_MOVE:
            return
        self.sent.append((int(p1), int(p6)))
        token = int(p6)
        if self.lose_all:
            return
        if token in self.done:
            if self.answers_again:
                self._reply(token, sp.ACK_ACCEPTED, 100, sp.MOVE_DETAIL_REACHED)
            return

        def leg():
            for pct in (10, 50, 90):
                time.sleep(0.05)
                self._reply(token, sp.ACK_IN_PROGRESS, pct)
            time.sleep(0.05)
            self.done.add(token)
            if not self.lose_result or int(p1) == sp.MOVE_STOP:
                self._reply(token, sp.ACK_ACCEPTED, 100, sp.MOVE_DETAIL_REACHED)
        threading.Thread(target=leg, daemon=True).start()


def _fc(board, monkeypatch):
    monkeypatch.setattr(moves, '_ACK_MIN_BUDGET_S', 1.5)
    monkeypatch.setattr(moves, '_ACK_MARGIN_S', 0.5)
    monkeypatch.setattr(motion, '_REASK_S', 0.2, raising=False)
    fc = SrotFC(board)
    board.fc = fc
    return fc


def _types(board):
    return [t for t, _ in board.sent]


def test_a_lost_result_is_asked_for_again_and_the_leg_is_not_braked(monkeypatch):
    board = _Board()
    res = _fc(board, monkeypatch).move('move_forward', duration=0.2, gain=30)
    assert res.code == SUCCEEDED, res.reason
    assert sp.MOVE_STOP not in _types(board)
    assert len({token for _, token in board.sent}) == 1, 'a new token would be a second leg'


def test_a_result_that_arrives_is_never_asked_for_twice(monkeypatch):
    board = _Board(lose_result=False)
    assert _fc(board, monkeypatch).move('move_forward', duration=0.2, gain=30).code == SUCCEEDED
    assert len(board.sent) == 1


def test_a_board_that_stays_silent_is_still_braked(monkeypatch):
    board = _Board(answers_again=False)
    assert _fc(board, monkeypatch).move('move_forward', duration=0.2, gain=30).code == TIMEOUT
    assert _types(board)[-1] == sp.MOVE_STOP


def test_a_first_request_that_was_lost_is_not_repeated(monkeypatch):
    """Repeating it would start the hull seconds after the mission asked."""
    board = _Board(lose_all=True)
    assert _fc(board, monkeypatch).move('move_forward', duration=0.2, gain=30).code == TIMEOUT
    assert _types(board).count(sp.MOVE_FORWARD) == 1


@pytest.mark.parametrize('depth', [0.5, 3.0, 5.0, 10.0])
def test_a_dive_is_given_the_time_the_boards_ramp_takes(depth):
    p1, p2, _, _, p5 = moves._build_params('set_depth', {'target': -depth, 'timeout': 0.0})
    assert (p1, p2) == (sp.MOVE_DIVE, depth)
    assert p5 >= 30.0 and p5 > depth / sp.MOVE_DEPTH_RATE + 4.0
    assert p5 <= moves.MAX_DURATION_S


def test_a_dive_limit_the_mission_names_is_the_one_sent():
    assert moves._build_params('set_depth', {'target': -5.0, 'timeout': 20.0})[4] == 20.0


@pytest.mark.parametrize('gain', [0.1, 0.25, 0.5, 0.8, 1.0])
def test_the_yaw_floor_turns_the_hull_at_every_gain(gain):
    """Through the wire's whole numbers and the board's gain and expo, to its gate."""
    pct = mv._srot_yaw_expressible(0.5, 100.0, mv._srot_yaw_min_pct(gain))
    stick = sp.unit_to_mc(pct / 100.0) / sp.MC_AXIS_MAX * gain
    expo = am.DEF_PILOT_EXPO
    assert expo * stick ** 3 + (1 - expo) * stick > am.STABILIZE_YAW_STICK_GATE


@pytest.mark.parametrize('gain', [None, math.nan, 0.0, -1.0])
def test_a_gain_that_was_not_heard_is_the_one_the_manager_sets(gain):
    assert mv._srot_yaw_min_pct(gain) == mv._srot_yaw_min_pct(1.0)


@pytest.mark.parametrize('rev, gain, writes', [(23, 0.5, 1), (24, 1.0, 0)])
def test_the_gain_is_worked_around_only_where_the_board_applies_it_to_us(rev, gain, writes):
    """At rev 24 our stick is not scaled, and a write would double the pilot's."""
    sent = []
    fc = SrotFC(SimpleNamespace(
        messages={'AUTOPILOT_VERSION': SimpleNamespace(middleware_sw_version=rev)},
        mav=SimpleNamespace(command_long_send=lambda *a: None)))
    fc.note_named_value(SimpleNamespace(name=b'GAIN', value=0.5))
    fc.set_param = lambda *a, **k: sent.append(a) or True
    assert fc.set_default_gain() is True and len(sent) == writes
    assert fc.companion_gain() == gain and fc.read_gain() == 0.5


def test_a_verb_is_refused_when_the_board_has_gone_quiet():
    old = SimpleNamespace(base_mode=128, custom_mode=sp.MODE_DEPTH_HOLD,
                          _mono=time.monotonic() - 60.0)
    fc = SrotFC(SimpleNamespace(messages={'HEARTBEAT': old}, mav=SimpleNamespace()))
    assert fc.is_armed() and fc.armed_state() is None
    with pytest.raises(NotArmedError, match='no heartbeat'):
        Arati(fc, SimpleNamespace(info=print, warning=print, error=print)).move_forward(1.0)


def test_a_restarted_board_is_asked_for_its_revision_again():
    version = SimpleNamespace(middleware_sw_version=20)
    att = SimpleNamespace(time_boot_ms=600_000)
    fc = SrotFC(SimpleNamespace(messages={'ATTITUDE': att, 'AUTOPILOT_VERSION': version},
                                mav=SimpleNamespace(command_long_send=lambda *a: None)))
    assert fc.read_behaviour_rev() == 20 and not fc.check_for_reboot()
    fc.master.messages['ATTITUDE'] = SimpleNamespace(time_boot_ms=500)
    assert fc.check_for_reboot()
    assert fc.read_behaviour_rev(timeout=0.05, retries=1) is None, 'the old answer survived'
    fc.master.messages['AUTOPILOT_VERSION'] = SimpleNamespace(middleware_sw_version=23)
    assert fc.read_behaviour_rev() == 23
