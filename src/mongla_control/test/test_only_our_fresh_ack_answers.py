"""Every command waits for the board's answer to IT: addressed to us, and since the send.

The reader keeps only the ACKs Hengla sent to this computer, but `arm`,
`set_servo_acked`, `motor_test` and the barometer zero still read pymavlink's one
slot, where an answer to Bondor lands too (GitHub #701). A refusal of somebody
else's command then read as a refusal of ours, and their success as ours.
"""
import threading
import time
from types import SimpleNamespace

import pytest

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_fc import SrotFC

ARM, SET_MODE, BARO = 400, 176, 241
BONDOR = (255, 190)


class Board:
    """The wire, with a scripted answer to each command."""
    target_system, target_component = 1, 1

    def __init__(self):
        self.messages = {}
        self.mav = self
        self.fc = None
        self.replies = []                 # [(delay_s, fn)] run after each command
        self.sent = []

    def command_long_send(self, _s, _c, command, *_a):
        self.sent.append(command)
        for delay, fn in self.replies:
            threading.Timer(delay, fn).start()

    def __getattr__(self, name):
        if name.endswith('_send'):
            return lambda *a, **k: None
        raise AttributeError(name)

    def ack(self, command, result, to=(sp.SOURCE_SYSID, sp.SOURCE_COMPID), src=(1, 1), age=0.0):
        m = SimpleNamespace(command=command, result=result, target_system=to[0],
                            target_component=to[1], result_param2=0,
                            get_srcSystem=lambda: src[0], get_srcComponent=lambda: src[1],
                            _mono=time.monotonic() - age)
        self.messages['COMMAND_ACK'] = m    # what pymavlink does with every ACK
        self.fc.note_command_ack(m)         # what the reader thread does

    def heartbeat(self, mode='STABILIZE', armed=False):
        self.messages['HEARTBEAT'] = SimpleNamespace(
            autopilot=0, base_mode=128 if armed else 0, custom_mode=sp.mode_int(mode),
            _mono=time.monotonic())


@pytest.fixture()
def rig():
    b = Board()
    b.fc = SrotFC(b, log=None)
    b.ack(0, 0)                             # the reader is feeding this driver
    return b, b.fc


def test_a_refusal_sent_to_bondor_does_not_refuse_our_arm(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(ARM, sp.ACK_DENIED, to=BONDOR)),
                 (0.10, lambda: b.heartbeat(armed=True))]
    assert fc._arm_disarm(True, 1.0, None) == (True, 'ARMED')


def test_our_own_arm_refusal_still_ends_it(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(ARM, sp.ACK_DENIED))]
    t0 = time.monotonic()
    assert fc._arm_disarm(True, 2.0, None) == (False, 'DENIED')
    assert time.monotonic() - t0 < 1.0


def test_an_answer_from_before_the_send_is_not_the_answer(rig):
    b, fc = rig
    # Parsed late from the socket buffer, received before the command went out.
    b.replies = [(0.02, lambda: b.ack(ARM, sp.ACK_DENIED, age=5.0)),
                 (0.10, lambda: b.heartbeat(armed=True))]
    assert fc._arm_disarm(True, 1.0, None) == (True, 'ARMED')


def test_bondors_servo_success_is_not_ours(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(sp.CMD_DO_SET_SERVO, sp.ACK_ACCEPTED, to=BONDOR))]
    assert fc.set_servo_acked(1, 1500, 0.3) is None
    b.replies = [(0.02, lambda: b.ack(sp.CMD_DO_SET_SERVO, sp.ACK_DENIED))]
    assert fc.set_servo_acked(1, 1500, 0.3) == sp.ACK_DENIED


def test_bondors_barometer_zero_is_not_ours(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(BARO, sp.ACK_ACCEPTED, to=BONDOR))]
    assert fc.calibrate_barometer(0.3) == (False, 'NO_ACK')
    b.replies = [(0.02, lambda: b.ack(BARO, sp.ACK_ACCEPTED, src=(7, 1)))]
    assert fc.calibrate_barometer(0.3) == (False, 'NO_ACK')
    b.replies = [(0.02, lambda: b.ack(BARO, sp.ACK_ACCEPTED))]
    assert fc.calibrate_barometer(0.3) == (True, 'baro')


def test_bondors_motor_test_refusal_does_not_end_ours(rig):
    b, fc = rig
    b.replies = [(0.0, lambda: b.ack(sp.CMD_DO_MOTOR_TEST, sp.ACK_DENIED, to=BONDOR))]
    ok, why = fc._motor_test_run(1, 10.0, 0.5, None)
    assert ok, why
    b.replies = [(0.0, lambda: b.ack(sp.CMD_DO_MOTOR_TEST, sp.ACK_DENIED))]
    ok, why = fc._motor_test_run(1, 10.0, 0.5, None)
    assert not ok and 'refused' in why


@pytest.mark.parametrize('result', [sp.ACK_DENIED, sp.ACK_TEMPORARILY_REJECTED])
def test_a_refused_mode_says_so_at_once(rig, result):
    """Hengla answers a mode change with ACK 176; it used to be waited out for 8 s."""
    b, fc = rig
    b.heartbeat('STABILIZE')
    b.replies = [(0.02, lambda: b.ack(SET_MODE, result))]
    t0 = time.monotonic()
    ok, why = fc.set_mode('DEPTH_HOLD', timeout=3.0)
    assert not ok and sp.ACK_NAMES[result] in why
    assert time.monotonic() - t0 < 1.0


def test_an_accepted_mode_still_needs_the_heartbeat(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(SET_MODE, sp.ACK_ACCEPTED)),
                 (0.04, lambda: b.heartbeat('STABILIZE'))]
    ok, why = fc.set_mode('DEPTH_HOLD', timeout=0.4)
    assert not ok and 'mode stayed STABILIZE' in why


def test_another_stations_mode_refusal_is_ignored(rig):
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(SET_MODE, sp.ACK_DENIED, to=BONDOR)),
                 (0.10, lambda: b.heartbeat('DEPTH_HOLD'))]
    assert fc.set_mode('DEPTH_HOLD', timeout=1.0) == (True, 'DEPTH_HOLD')


def test_surface_never_gives_up_on_a_refusal_that_may_be_anothers(rig):
    """ACK 176 carries no request id, so a refusal of the mode change surfacing
    displaced reads the same. Surfacing waits for the heartbeat regardless."""
    b, fc = rig
    b.replies = [(0.02, lambda: b.ack(SET_MODE, sp.ACK_DENIED)),
                 (0.15, lambda: b.heartbeat('SURFACE'))]
    assert fc.set_mode('SURFACE', timeout=1.0) == (True, 'SURFACE')
