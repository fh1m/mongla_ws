"""MOTOR_DETECT requires correlated evidence from this run, not just idle mode."""
import time
from types import SimpleNamespace
import pytest
from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc import srot_protocol as sp
from test_srot_fc import _FakeMaster


def run(markers, *, old=False, final_state=True, monkeypatch):
    fc = SrotFC(_FakeMaster())
    fc.is_armed = lambda: True
    fc.get_param = lambda *a, **kw: 1.
    fc.disarm = lambda *a, **kw: (True, 'DISARMED')
    clock = [10.]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(time, 'sleep', lambda dt: clock.__setitem__(0, clock[0] + dt))
    def mode(name, **kwargs):
        if name == 'MOTOR_DETECT':
            for text in markers:
                fc._statustext_receipts.append((9. if old else 10.01, 6, text))
            clock[0] = 10.02
            fc.master.messages['HEARTBEAT'] = SimpleNamespace(
                _mono=10.02 if final_state else 9., autopilot=0,
                custom_mode=sp.MODE_INTS['MANUAL'], base_mode=0)
        return True, name
    fc.set_mode = mode
    return fc.motor_detect(sp.MOTOR_DETECT_TOKEN, timeout=.01)


def test_success_requires_fresh_matching_pair_and_final_state(monkeypatch):
    ok, reason = run(['MotorDetect start: 7',
                     'MotorDetect result: 7 SUCCESS valid=FF'], monkeypatch=monkeypatch)
    assert ok and 'SUCCESS run 7' in reason


@pytest.mark.parametrize('markers', [
    [], ['MotorDetect: + + + + + + + +'],
    ['MotorDetect result: 7 SUCCESS valid=FF'],
    ['MotorDetect start: 7', 'MotorDetect result: 8 SUCCESS valid=FF'],
    ['MotorDetect start: 7', 'MotorDetect result: 7 FAIL valid=01'],
    ['MotorDetect start: 7', 'MotorDetect result: 7 ABORT valid=00'],
    ['MotorDetect start: 7', 'MotorDetect result: 7 SUCCESS valid=FE'],
    ['MotorDetect start: 0', 'MotorDetect result: 0 SUCCESS valid=FF'],
    ['MotorDetect start: 4294967296'],
    ['MotorDetect start: 7', 'MotorDetect result: broken'],
    ['MotorDetect start: 7', 'MotorDetect start: 8'],
])
def test_incomplete_or_failed_run_never_succeeds(markers, monkeypatch):
    assert not run(markers, monkeypatch=monkeypatch)[0]


@pytest.mark.parametrize('kw',[{'old':True},{'final_state':False}])
def test_stale_markers_or_preterminal_heartbeat_cannot_confirm(kw, monkeypatch):
    assert not run(['MotorDetect start: 7', 'MotorDetect result: 7 SUCCESS valid=FF'],
                   monkeypatch=monkeypatch, **kw)[0]


def test_identical_retransmissions_are_tolerated(monkeypatch):
    assert run(['MotorDetect start: 7'] * 2 +
               ['MotorDetect result: 7 SUCCESS valid=FF'] * 2,
               monkeypatch=monkeypatch)[0]
