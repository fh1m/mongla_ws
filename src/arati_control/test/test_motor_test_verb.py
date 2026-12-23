"""`motor_test` -- the verb that turns ONE thruster.

The safety shape is the point. The board expires the test when the
keep-alives stop, and expiry AUTO-DISARMS. There is no stop command and none is
wanted: silence IS the stop. So the things worth testing are that the verb
cannot hold a motor spinning past its deadline, that a refusal from the board
reads as a failure, and that it passes the abort callable through -- not that
it produces a particular number.
"""
import pytest

from arati_control.commands import COMMANDS


class _FakeBoard:
    """Records each motor test the board is asked for."""

    def __init__(self, ok=True, reason='tested', mode='MANUAL'):
        self.ok, self.reason, self.calls, self.mode = ok, reason, [], mode

    def get_mode(self):
        return self.mode

    def is_armed(self):
        return True

    def armed_state(self):
        return self.is_armed()

    def get_attitude(self):
        return None        # no depth: `_make_result` reports NaN

    def motor_test(self, motor, pct, seconds, *, abort_fn=None):
        self.calls.append((motor, pct, seconds, abort_fn))
        return self.ok, self.reason


def _arati(fc):
    import logging
    from arati_control.arati import Arati
    return Arati(fc, logging.getLogger('test'))


# --------------------------------------------------------------------------- #
#  The registry
# --------------------------------------------------------------------------- #

def test_the_verb_is_registered():
    assert 'motor_test' in COMMANDS


def test_it_takes_the_motor_index_on_the_overloaded_target_field():
    """No wire change: `target` already carries metres for set_depth and degrees
    for yaw_*. A dedicated field would need a arati_interfaces rebuild."""
    spec = COMMANDS['motor_test']
    assert spec['fields'] == ['target', 'gain', 'duration']
    assert spec['defaults']['target'] == 1.0


def test_the_help_warns_that_it_turns_a_thruster():
    """A verb that spins a propeller must say so where an operator reads it --
    `arati --help` is the last thing between a hand and a blade."""
    help_text = COMMANDS['motor_test']['help'].upper()
    assert 'PROPS OFF' in help_text or 'RESTRAINED' in help_text
    assert 'DISARM' in help_text        # the expiry behaviour is stated


def test_the_default_throttle_is_gentle():
    """20 %, not 80 % like the move_* verbs. The first thing anybody runs on a
    new thruster should not be most of full scale."""
    assert COMMANDS['motor_test']['defaults']['gain'] == 20.0
    assert COMMANDS['motor_test']['defaults']['gain'] < COMMANDS['move_forward']['defaults']['gain']


# --------------------------------------------------------------------------- #
#  Dispatch
# --------------------------------------------------------------------------- #

def test_it_drives_the_backend_with_the_index_throttle_and_duration():
    fc = _FakeBoard()
    res = _arati(fc).motor_test(target=3.0, gain=25.0, duration=1.5)
    assert res.success
    motor, pct, seconds, abort_fn = fc.calls[0]
    assert (motor, pct, seconds) == (3, 25.0, 1.5)
    assert callable(abort_fn), 'the abort callable must reach the keep-alive loop'


def test_a_negative_throttle_reaches_the_board_unchanged():
    """Reverse is not a special case to be clamped away -- running a thruster
    backwards is how REVERSE_EFFICIENCY gets measured instead of quoted."""
    fc = _FakeBoard()
    _arati(fc).motor_test(target=2.0, gain=-30.0, duration=0.5)
    assert fc.calls[0][1] == -30.0


def test_a_refusal_from_the_board_is_reported_as_a_failure():
    fc = _FakeBoard(ok=False, reason='motor test requires ARMED')
    res = _arati(fc).motor_test(target=1.0)
    assert res.success is False
    assert 'ARMED' in res.message


@pytest.mark.parametrize('motor', [1.0, 4.0, 8.0])
def test_the_index_is_reported_back_so_a_log_says_which_motor(motor):
    res = _arati(_FakeBoard()).motor_test(target=motor)
    assert res.final_value == motor


def test_the_verb_is_gated_on_ARMED_by_the_command_scope():
    """NOT a courtesy check. The board refuses a motor test when disarmed, and
    `_command_scope` refuses it here first, so a disarmed caller learns without
    a round trip -- and, more importantly, `motor_test` is deliberately NOT in
    `_UNARM_SAFE`. A verb that spins a propeller must never be unarm-safe."""
    from arati_control.arati import _UNARM_SAFE, NotArmedError

    assert 'motor_test' not in _UNARM_SAFE

    fc = _FakeBoard()
    fc.is_armed = lambda: False
    with pytest.raises(NotArmedError):
        _arati(fc).motor_test(target=1.0)
    assert fc.calls == [], 'nothing may reach the board from a disarmed hull'


def test_a_long_test_is_not_truncated_by_the_client_backstop():
    """THE "DOESN'T ARM, 12 s CROSSED" CLASS OF BUG. The planner client bounds
    how long it waits for a result at the goal's OWN limit plus a margin, read
    from this same registry. `motor_test` registers `duration`, so a 30 s
    thruster run gets a 45 s backstop rather than a fixed floor that would
    report MoveTimeout while the motor was still legitimately turning.

    Registering `duration` is therefore load-bearing, not decoration -- which is
    why it is asserted here and not left to be noticed on a bench day."""
    from arati_planner.client import (_RESULT_TIMEOUT_FLOOR_S,
                                       _RESULT_TIMEOUT_MARGIN_S)

    spec = COMMANDS['motor_test']
    assert 'duration' in spec['fields'], (
        'without a registered duration the client falls back to the '
        f'{_RESULT_TIMEOUT_FLOOR_S} s floor and truncates a longer run')

    class _Goal:
        cmd = 'motor_test'
        timeout = 0.0
        duration = 30.0

    from arati_planner.client import AratiClient
    assert AratiClient._result_deadline(None, _Goal()) == pytest.approx(
        30.0 + _RESULT_TIMEOUT_MARGIN_S)


# --------------------------------------------------------------------------- #
#  Only one thruster turns
# --------------------------------------------------------------------------- #

@pytest.mark.parametrize('mode', ['STABILIZE', 'DEPTH_HOLD', 'AUTO', 'UNKNOWN'])
def test_it_refuses_outside_manual_where_the_board_would_turn_others(mode):
    """Armed in a mode that holds attitude or depth, the board's own loops
    drive thrusters. On the bench on 2026-12-09, with the hull tilted 22
    degrees, testing output 1 in STABILIZE had output 3 at 4 020 rpm beside
    it, so the test could not say which thruster an output drives."""
    fc = _FakeBoard(mode=mode)
    result = _arati(fc).motor_test(target=1, gain=10, duration=1)
    assert not result.success
    assert 'MANUAL' in result.message and mode in result.message
    assert fc.calls == [], 'the board was asked to spin a motor anyway'


def test_it_runs_in_manual():
    fc = _FakeBoard(mode='MANUAL')
    assert _arati(fc).motor_test(target=2, gain=10, duration=1).success
    assert [c[0] for c in fc.calls] == [2]
