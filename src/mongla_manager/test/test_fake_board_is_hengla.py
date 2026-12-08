"""The fake board answers as Hengla main does, not as an older board did (#626).

A synthetic board that drifts from the firmware lets a host defect pass every
bench test: #609 (a REACHED move handed back to DEPTH_HOLD read as a failure)
was invisible because the fake stayed in AUTO with no result detail. Each case
here is pinned to firmware source (Compasless/srot-control-board main):
  * mav_commands.cpp MAV_CMD_SROT_MOVE: wire type outside 0..9 is DENIED;
  * mav_stream.cpp updateMove: ACKs addressed to the requester, terminal
    outcomes carry REACHED / TIMED_OUT in result_param2;
  * task_control_loop.cpp: a finished AUTO move hands back to DEPTH_HOLD, or
    STABILIZE without depth; DEPTH_HOLD/AUTO with an unhealthy barometer is
    forced to STABILIZE.
Passing here is protocol evidence only, never a wet result.
"""
from __future__ import annotations

import os
import socket
import sys
import time

os.environ.setdefault('MAVLINK20', '1')   # before pymavlink picks its dialect

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_srot_board as fb  # noqa: E402  (MAVLink 2 before pymavlink loads)

import pytest  # noqa: E402
from pymavlink import mavutil  # noqa: E402

ML = mavutil.mavlink
REACHED, TIMED_OUT = 4, 1
DEPTH_HOLD = 2


def _port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture
def link():
    port = _port()
    host = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}',
                                      source_system=255, source_component=191)
    board = fb.FakeSrotBoard(port).start()
    host.wait_heartbeat(timeout=5)
    yield board, host
    board.close()
    host.close()


def _cmd(host, command, *p):
    p = list(p) + [0.0] * (7 - len(p))
    host.mav.command_long_send(1, 1, command, 0, *p)


def _acks(host, command, until, timeout=4.0):
    out, t_end = [], time.monotonic() + timeout
    while time.monotonic() < t_end:
        m = host.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.2)
        if m is not None and m.command == command:
            out.append(m)
            if until(m):
                break
    return out


def _arm(host):
    _cmd(host, ML.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    _acks(host, ML.MAV_CMD_COMPONENT_ARM_DISARM, lambda m: True)


def _mode(host, timeout=2.0):
    t_end = time.monotonic() + timeout
    hb = None
    while time.monotonic() < t_end:
        hb = host.recv_match(type='HEARTBEAT', blocking=True, timeout=0.2) or hb
    return hb.custom_mode


def test_a_finished_move_says_reached_and_hands_back_to_depth_hold(link):
    board, host = link
    _arm(host)
    _cmd(host, fb.CMD_SROT_MOVE, 0, 0.3, 0.2)
    acks = _acks(host, fb.CMD_SROT_MOVE, lambda m: m.result == fb.ACK_ACCEPTED)
    final = acks[-1]
    assert final.result == fb.ACK_ACCEPTED and final.result_param2 == REACHED
    assert (final.target_system, final.target_component) == (255, 191)
    assert _mode(host) == DEPTH_HOLD


def test_a_move_without_depth_hands_back_to_stabilize(link):
    board, host = link
    board.baro_healthy = False
    _arm(host)
    _cmd(host, fb.CMD_SROT_MOVE, 0, 0.3, 0.2)
    _acks(host, fb.CMD_SROT_MOVE, lambda m: m.result != fb.ACK_IN_PROGRESS)
    assert _mode(host) == fb.MODE_STABILIZE


def test_an_opcode_stock_firmware_lacks_is_denied(link):
    board, host = link
    _arm(host)
    _cmd(host, fb.CMD_SROT_MOVE, 10, 1.0, 0.2)       # the DIST profile's measured move
    acks = _acks(host, fb.CMD_SROT_MOVE, lambda m: True)
    assert acks and acks[0].result == ML.MAV_RESULT_DENIED


def test_depth_hold_without_a_barometer_falls_to_stabilize(link):
    board, host = link
    board.baro_healthy = False
    _cmd(host, ML.MAV_CMD_DO_SET_MODE, 1, DEPTH_HOLD)
    assert _mode(host) == fb.MODE_STABILIZE


def test_a_move_past_its_timeout_fails_with_timed_out(link):
    board, host = link
    _arm(host)
    board.move_overrun_s = 5.0                       # the target is never reached
    _cmd(host, fb.CMD_SROT_MOVE, 5, 1.0, 0, 0, 0.4)  # dive, 0.4 s board timeout
    acks = _acks(host, fb.CMD_SROT_MOVE, lambda m: m.result != fb.ACK_IN_PROGRESS)
    assert acks[-1].result == fb.ACK_FAILED and acks[-1].result_param2 == TIMED_OUT


def test_a_silent_companion_surfaces_an_armed_board(link):
    """task_control_loop.cpp: companionLost() -> SURFACE, once it has been heard."""
    board, host = link
    board.failsafe_s = 0.6                           # GCS_FAILSAFE_MS is 5 s; shortened here
    host.mav.heartbeat_send(ML.MAV_TYPE_ONBOARD_CONTROLLER, ML.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    _arm(host)
    assert _mode(host, timeout=1.5) == fb.MODE_SURFACE


def test_a_companion_never_heard_cannot_trigger_the_failsafe(link):
    board, host = link
    board.failsafe_s = 0.3
    _arm(host)
    assert _mode(host, timeout=1.0) != fb.MODE_SURFACE


def test_a_muted_board_sends_nothing(link):
    board, host = link
    board.mute = True
    time.sleep(0.2)
    while host.recv_match(blocking=False) is not None:
        pass
    assert host.recv_match(blocking=True, timeout=0.5) is None


# --------------------------------------------------------------------------- #
#  MANUAL_CONTROL reaches the board's state (#626)                             #
# --------------------------------------------------------------------------- #
# A kinematic bench model, not hydrodynamics: what it pins is WHICH mode holds
# depth. STABILIZE flies the throttle stick (plus buoyancy); DEPTH_HOLD latches
# the depth at entry and holds it (task_control_loop.cpp computeDemands).

def _stream(host, seconds, *, x=0, y=0, z=500, r=0):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        host.mav.manual_control_send(1, x, y, z, r, 0)
        time.sleep(0.05)


def _depth(host):
    m = host.recv_match(type='VFR_HUD', blocking=True, timeout=1.0)
    while True:
        n = host.recv_match(type='VFR_HUD', blocking=False)
        if n is None:
            return m.alt
        m = n


def test_stabilize_drifts_on_buoyancy_with_a_neutral_stick(link):
    board, host = link
    board.buoyancy_mps = 0.2                          # positively buoyant: rises
    _arm(host)
    d0 = _depth(host)
    _stream(host, 1.0)
    assert _depth(host) > d0 + 0.1


def test_depth_hold_holds_the_depth_it_entered_at(link):
    board, host = link
    board.buoyancy_mps = 0.2
    _arm(host)
    _cmd(host, ML.MAV_CMD_DO_SET_MODE, 1, DEPTH_HOLD)
    time.sleep(0.2)
    d0 = _depth(host)
    _stream(host, 1.0)
    assert abs(_depth(host) - d0) < 0.03


def test_the_throttle_stick_moves_depth_in_stabilize(link):
    board, host = link
    _arm(host)
    d0 = _depth(host)
    _stream(host, 1.0, z=0)                           # full down
    assert _depth(host) < d0 - 0.1


def test_a_stale_stick_is_neutral_after_a_second(link):
    board, host = link
    _arm(host)
    _stream(host, 0.2, z=0)
    time.sleep(1.2)                                   # MANUAL_FRESH_MS = 1000
    d0 = _depth(host)
    time.sleep(0.5)
    assert abs(_depth(host) - d0) < 0.02


def test_yaw_stick_turns_the_heading(link):
    board, host = link
    _arm(host)
    _stream(host, 1.0, r=1000)
    assert board.yaw > 0.2
