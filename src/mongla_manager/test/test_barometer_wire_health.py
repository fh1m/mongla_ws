"""The barometer's MAVLink fields must reach the operator and health classifier."""
from itertools import count
from types import SimpleNamespace

import pytest

from mongla_control.fc import port_guard, srot_protocol as sp
from mongla_manager import bringup_board, connect_report, srot_connect
from mongla_manager import health_reporters as reporters
from mongla_manager.health import State


def test_explicit_fault_code_outranks_sys_status_fallback():
    telemetry = {sp.NAME_BARO_HEALTH: 3.0}
    result = reporters.barometer(telemetry.get, sys_healthy=True)
    assert result.state is State.FAILED
    assert 'NOT INITIALISED' in result.evidence


def test_healthy_wire_code_and_missing_wire_fallback_remain_distinct():
    assert reporters.barometer({sp.NAME_BARO_HEALTH: 0.0}.get).state is State.OK
    assert reporters.barometer({}.get, sys_healthy=False).state is State.FAILED
    assert reporters.barometer({}.get).state is State.UNKNOWN


@pytest.mark.parametrize(('code', 'text'), [
    (0, 'ready'),
    (1, 'awaiting pressure'),
    (2, 'reset I2C error'),
    (3, 'PROM I2C error'),
    (4, 'PROM short read'),
    (5, 'PROM CRC or contents invalid'),
    (6, 'no valid pressure'),
    (None, 'not reported'),
    (float('nan'), 'not reported'),
    (float('inf'), 'not reported'),
    (2.5, 'unknown code 2.5'),
    (7, 'unknown code 7'),
])
def test_connect_shows_barometer_initialisation_in_health_row(code, text):
    snap = srot_connect.Snapshot()
    snap.named['BARO_HEALT'] = 3.0
    if code is not None:
        snap.named['BARO_INIT'] = float(code)
    health_row = next(line for line in connect_report._depth(snap)
                      if line.startswith('  baro health'))
    assert 'not initialised' in health_row
    assert f'BARO_INIT {text}' in health_row


def test_bringup_reports_initialisation_error_in_failed_barometer_row(monkeypatch):
    pressure = srot_connect.mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
    sys_status = SimpleNamespace(onboard_control_sensors_health=0,
                                 onboard_control_sensors_present=pressure)
    init = SimpleNamespace(get_type=lambda: 'NAMED_VALUE_FLOAT',
                           name=b'BARO_INIT', value=4.0)
    replies = {'HEARTBEAT': SimpleNamespace(base_mode=0), None: init}
    conn = SimpleNamespace(
        messages={'SYS_STATUS': sys_status},
        mav=SimpleNamespace(command_long_send=lambda *_: None),
        recv_match=lambda type=None, **_: replies.get(type),
        close=lambda: None,
    )
    guard = SimpleNamespace(acquire=lambda: None, release=lambda: None)
    monkeypatch.setattr(port_guard, 'PortGuard', lambda _: guard)
    monkeypatch.setattr(srot_connect.mavutil, 'mavlink_connection', lambda *_a, **_k: conn)
    monkeypatch.setattr(bringup_board, 'time', SimpleNamespace(monotonic=count().__next__))
    monkeypatch.setattr(bringup_board, '_read_param', lambda *_: None)

    rows = bringup_board._check_srot(skip_mav=False, device='udp:127.0.0.1:14550')

    grade, _, detail = next(row for row in rows if row[1] == 'Bar30 unhealthy')
    assert grade == bringup_board.FAIL
    assert 'BARO_INIT PROM short read' in detail
