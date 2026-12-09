"""`connect --param-set NAME VALUE`: one board parameter, written by the operator.

On the first whole-chain bench the frame class had to be written with a
scratch script: the driver could write a parameter and no executable reached
it. The write is refused while armed, shows the value before and after, and
succeeds only when the board echoes the value asked for.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_manager.srot_connect import write_param          # noqa: E402


class _Board:
    """A board that holds parameters, with switches for the ways a write fails."""

    def __init__(self, params, armed=False, refuse=(), silent=False):
        self.params, self.armed = dict(params), armed
        self.refuse, self.silent, self.writes = set(refuse), silent, []
        self._queue = []
        self.mav = self

    def param_request_read_send(self, _sys, _comp, name, _index):
        name = name.decode()
        if name in self.params and not self.silent:
            self._queue.append(name)

    def param_set_send(self, _sys, _comp, name, value, _type):
        name = name.decode()
        self.writes.append((name, value))
        if name in self.params and name not in self.refuse:
            self.params[name] = value
        if name in self.params and not self.silent:
            self._queue.append(name)

    def recv_match(self, type=None, blocking=True, timeout=None):
        if not self._queue:
            return None
        name = self._queue.pop(0)
        return _Value(name, self.params[name])


class _Value:
    def __init__(self, name, value):
        self.param_id, self.param_value = name, value


def test_a_write_the_board_echoes_reports_before_and_after():
    board = _Board({'FRAME_CLASS': 0.0})
    ok, before, after, why = write_param(board, 'FRAME_CLASS', 3.0, armed=False)
    assert ok and before == 0.0 and after == 3.0, why
    assert board.writes == [('FRAME_CLASS', 3.0)]


def test_it_refuses_while_armed_and_sends_nothing():
    board = _Board({'FRAME_CLASS': 0.0})
    ok, _before, _after, why = write_param(board, 'FRAME_CLASS', 3.0, armed=True)
    assert not ok and 'armed' in why.lower()
    assert board.writes == []


def test_an_unknown_arming_state_is_refused_too():
    board = _Board({'FRAME_CLASS': 0.0})
    ok, _b, _a, why = write_param(board, 'FRAME_CLASS', 3.0, armed=None)
    assert not ok and board.writes == []


def test_a_name_the_board_does_not_have_is_refused_before_writing():
    board = _Board({'FRAME_CLASS': 0.0})
    ok, before, _after, why = write_param(board, 'FRAME_CLAS', 3.0, armed=False)
    assert not ok and before is None and 'FRAME_CLAS' in why
    assert board.writes == []


def test_a_value_the_board_did_not_take_is_a_failure():
    """The board answers a refused write with the value it kept."""
    board = _Board({'FRAME_CLASS': 0.0}, refuse={'FRAME_CLASS'})
    ok, before, after, why = write_param(board, 'FRAME_CLASS', 9.0, armed=False)
    assert not ok and after == 0.0 and 'kept' in why


def test_a_value_that_is_not_a_finite_number_is_refused():
    board = _Board({'FRAME_CLASS': 0.0})
    for bad in (float('nan'), float('inf')):
        ok, _b, _a, _why = write_param(board, 'FRAME_CLASS', bad, armed=False)
        assert not ok
    assert board.writes == []
