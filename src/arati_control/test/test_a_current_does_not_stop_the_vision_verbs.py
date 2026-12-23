"""The vision verbs in a current: the approach arrives, and the hull is not carried off.

Rehearsed on 2026-12-23 against a 4 cm/s current, `vision_move(fwd=50)` timed out at 20 %
of the frame and `vision_align` 60 px off (measured-bars §151). Two causes: a forward demand
in proportion to the missing fill alone, and DEPTH_HOLD, which drifts with the water.
"""
import ast
import inspect

import pytest

from arati_control import drive_verb, localization_verbs, vision_verbs
from arati_control.fc import srot_protocol as sp
from arati_control.fc.srot_uplink import SrotUplink
from arati_control.motion_vision import control
from arati_control.vision_verbs import _require_srot_vision_mode

DT = 0.05


def _approach(head_mps, kp=60.0, cap=30.0, target=0.5, seconds=90.0):
    """Drive at a 0.5 m prop from 3 m: 1 m/s at full stick, a 1 s hull. Seconds to arrive."""
    demand, away, v = control._Approach(), 3.0, 0.0
    for k in range(int(seconds / DT)):
        fill = min(1.0, 0.5 / away)
        if target - fill <= control.FWD_BAND:
            return k * DT
        pct = demand(target - fill, kp, cap, DT)
        assert 0.0 <= pct <= cap
        v += (pct / 100.0 - v) * DT
        away = max(0.3, away - (v - head_mps) * DT)
    return None


@pytest.mark.parametrize('head_mps', [0.0, 0.04, 0.08])
def test_the_approach_arrives_against_a_head_current(head_mps):
    assert _approach(head_mps) is not None


def test_it_is_the_integral_that_arrives(monkeypatch):
    monkeypatch.setattr(control, 'APPROACH_TI_S', 1e9)
    assert _approach(0.08) is None


def test_a_box_from_memory_teaches_the_approach_nothing():
    demand = control._Approach()
    for _ in range(200):
        demand(0.3, 60.0, 30.0, DT, live=False)
    assert demand.effort == 0.0


def test_the_approach_stops_learning_at_its_cap():
    demand = control._Approach()
    for _ in range(2000):
        assert demand(0.4, 60.0, 30.0, DT) <= 30.0
    assert demand.effort <= 30.0


class _Board:
    def __init__(self, mode='DEPTH_HOLD', can=True, takes=True):
        self.mode, self.can, self.takes, self.asked = mode, can, takes, []

    def get_mode(self):
        return self.mode

    def can_hold_point(self):
        return self.can

    def set_mode(self, mode, **_):
        self.asked.append(mode)
        if mode == 'POS_HOLD' and not self.takes:
            return False, 'DENIED'
        self.mode = mode
        return True, 'OK'


def _enter(fc, **kw):
    return _require_srot_vision_mode(fc, None, 'vision_align', **kw)


@pytest.mark.parametrize('start', ['DEPTH_HOLD', 'STABILIZE', 'AUTO'])
def test_with_flow_the_verb_holds_the_point(start):
    fc = _Board(start)
    assert _enter(fc, hold_point=True) == 'POS_HOLD' and fc.asked == ['POS_HOLD']


def test_without_flow_nothing_changes():
    fc = _Board(can=False)
    assert _enter(fc, hold_point=True) == 'DEPTH_HOLD' and fc.asked == []


def test_a_refused_point_hold_flies_in_depth_hold():
    fc = _Board(takes=False)
    assert _enter(fc, hold_point=True) == 'DEPTH_HOLD' and fc.asked == ['POS_HOLD']
    fc = _Board('STABILIZE', takes=False)
    assert _enter(fc, hold_point=True) == 'DEPTH_HOLD' and fc.asked == ['POS_HOLD', 'DEPTH_HOLD']


@pytest.mark.parametrize('mode', ['DEPTH_HOLD', 'STABILIZE'])
def test_keep_mode_keeps_it(mode):
    fc = _Board(mode)
    assert _enter(fc, hold_point=True, keep_mode=True) == mode and fc.asked == []


def test_the_three_closed_loops_ask_for_it_and_drive_does_not():
    asks = {}
    for module in (vision_verbs, localization_verbs, drive_verb):
        for call in ast.walk(ast.parse(inspect.getsource(module))):
            if isinstance(call, ast.Call) and getattr(call.func, 'id', '') == '_require_srot_vision_mode':
                asks[call.args[2].value] = any(k.arg == 'hold_point' for k in call.keywords)
    assert asks == {'vision_align': True, 'vision_move': True, 'go_to': True, 'drive': False}


@pytest.mark.parametrize('flow, rev, can', [
    (True, sp.POS_HOLD_MIN_BEHAVIOUR_REV, True), (False, sp.POS_HOLD_MIN_BEHAVIOUR_REV, False),
    (True, sp.POS_HOLD_MIN_BEHAVIOUR_REV - 1, False), (True, None, False)])
def test_a_board_can_hold_a_point_only_with_flow_and_the_revision(flow, rev, can):
    fc = SrotUplink.__new__(SrotUplink)
    fc.ingests_flow, fc.read_behaviour_rev = lambda: flow, lambda: rev
    assert fc.can_hold_point() is can
