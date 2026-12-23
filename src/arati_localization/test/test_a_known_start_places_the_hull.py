"""The first pool position says where the filter's own zero is, so nothing gates it.

With the floor in view from launch the filter thinks itself within a metre of the
pool's origin, and the chi-square gate refused the first true fix of any hull that
started more than about 3 m from it (BUGS B-181). `start_at` is the same statement
made by whoever put the hull down. The verb and the node are the real ones here;
only the topics between them are function calls.
"""
import math
import time
from types import SimpleNamespace as NS

import pytest

from arati_control import localization_verbs as lv
from arati_localization.localization_inputs import START_FRAME

from test_localization_node import _Imu, _node

BOARD_YAW = 30.0


def _stamp():
    t = time.time()
    return NS(sec=int(t), nanosec=int((t % 1) * 1e9))


def _running(monkeypatch):
    n = _node()
    n._on_imu(_Imu(100.0))
    n._filter.rotate_world_yaw(BOARD_YAW)
    n._board_R, n._board_R_at = n._filter.X.R, time.monotonic()
    n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=time.time_ns()))
    return n


def _heading(n, absolute):
    n._on_heading(NS(header=NS(stamp=_stamp(), frame_id='pool'),
                     board_yaw_deg=BOARD_YAW, absolute_yaw_deg=absolute))


def _fix(n, x, y, sigma=0.3, frame='pool'):
    n._on_fix(NS(header=NS(stamp=_stamp(), frame_id=frame), point=NS(x=x, y=y, z=sigma)))


def test_the_first_fix_is_taken_however_far_and_the_next_is_gated(monkeypatch):
    n = _running(monkeypatch)
    _heading(n, 0.0)
    _fix(n, 2.0, 12.0)
    assert n._filter.X.p[:2] == pytest.approx([2.0, 12.0], abs=0.01) and n._n['fix'] == 1
    assert math.sqrt(n._filter.P[6, 6]) == pytest.approx(0.3, abs=0.01)
    _fix(n, 9.0, 3.0)                              # the wrong prop
    assert n._filter.X.p[:2] == pytest.approx([2.0, 12.0], abs=0.01)
    assert n._n['fix_refused'] == 1


def test_a_declared_start_moves_a_hull_that_was_already_placed(monkeypatch):
    """Carried back to the mark for the next run, with the stack still up."""
    n = _running(monkeypatch)
    _heading(n, 0.0)
    _fix(n, 2.0, 12.0)
    _fix(n, 0.0, 0.0, frame=START_FRAME)
    assert n._filter.X.p[:2] == pytest.approx([0.0, 0.0], abs=0.01)


def test_unplaced_is_not_usable(monkeypatch):
    from arati_localization.localization_publish import verdict
    n = _running(monkeypatch)
    _heading(n, 0.0)
    assert 'not placed' in verdict(imu_age_s=0.1, anchored=True, placed=n._placed,
                                   aiding='aided', aid_age_s=0.1)


class _Verb(lv.LocalizationVerbs):
    log = NS(info=lambda *_: None, warning=lambda *_: None)

    def __init__(self, n, deaf=()):
        self.n, self.deaf, self._abort_fn = n, deaf, lambda: False
        self.localization_provider = self.state

    def _command_scope(self, _):
        import contextlib
        return contextlib.nullcontext()

    def _make_result(self, ok, message, **kw):
        return NS(success=ok, message=message, **kw)

    def state(self):
        n, p = self.n, self.n._filter.X.p
        return NS(x_m=p[0], y_m=p[1], depth_m=0.0, yaw_deg=n._filter.X.yaw_deg(), frame='pool',
                  sigma_xy_m=math.sqrt(n._filter.P[6, 6]), sigma_yaw_deg=0.5, usable=n._placed,
                  reason='', aiding='', motion='', flow_fused=0, flow_refused=0,
                  fixes=n._n['fix'], anchored=n._anchored)

    def start_declarer(self, kind, x, y, heading, sigma):
        if kind not in self.deaf:
            _heading(self.n, heading) if kind == 'heading' else _fix(
                self.n, x, y, sigma, START_FRAME)
        return math.remainder(heading - BOARD_YAW, 360.0)


def test_the_verb_succeeds_only_on_localizations_own_answer(monkeypatch):
    monkeypatch.setattr(lv, 'START_TAKEN_S', 0.1)
    n = _running(monkeypatch)
    got = _Verb(n).start_at(2.0, 12.0, 90.0)
    assert got.success, got.message
    assert got.final_value == pytest.approx(60.0)
    # At the spot already, and the node deaf to it: an old message is not an answer.
    again = _Verb(n, deaf=('position',)).start_at(2.0, 12.0, 90.0)
    assert not again.success and 'did not take the position' in again.message
    cold = _Verb(_running(monkeypatch), deaf=('heading',)).start_at(0.0, 0.0, 90.0)
    assert not cold.success and 'did not take the heading' in cold.message


def test_a_forgotten_number_is_refused():
    assert not _Verb(_node()).start_at(0.0, math.nan, 0.0).success


def test_the_travel_stream_is_used_only_while_the_control_stream_is_quiet(monkeypatch):
    """B-182: a still hull over a visible floor was called unaided, because the only
    stream read says nothing until the picture has moved."""
    import arati_localization.localization_inputs as li
    n, got, clock = _node(), [], [100.0]
    monkeypatch.setattr(li.time, 'monotonic', lambda: clock[0])
    n._on_flow = got.append
    n._on_travel_flow('travel')                    # no control stream yet
    n._on_control_flow('control')
    clock[0] += 0.4
    n._on_travel_flow('dropped')
    clock[0] += 0.2
    n._on_travel_flow('back')
    assert got == ['travel', 'control', 'back']
