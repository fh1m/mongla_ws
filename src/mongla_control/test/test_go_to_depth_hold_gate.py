"""Pressure hold is a separate, live control input for go_to."""
from types import SimpleNamespace as NS

import pytest

from mongla_control import localization_verbs as lv
from mongla_control.fc import srot_protocol as sp
from mongla_control.fc import srot_telemetry as tel


def _snapshot(mode='DEPTH_HOLD', armed=True, alive=True, baro=True, alt=-0.5):
    pressure_bit = tel.mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
    now = tel.time.monotonic()
    heartbeat = NS(_mono=now if alive else now-10, base_mode=128 if armed else 0,
                   custom_mode=sp.mode_int(mode))
    msgs = {
        'SYS_STATUS': NS(_mono=now, onboard_control_sensors_health=pressure_bit if baro else 0),
        'VFR_HUD': NS(_mono=now, alt=alt),
    }
    return NS(_vehicle_hb=lambda: heartbeat, _cache=msgs.get)


@pytest.mark.parametrize('overrides', [
    {'mode': 'STABILIZE'}, {'mode': 'SURFACE'}, {'armed': False}, {'alive': False},
    {'baro': False}, {'alt': float('nan')},
])
def test_depth_hold_refuses_unverified_control(overrides):
    assert tel.SrotTelemetry.depth_hold_refusal(_snapshot(**overrides))


def test_fresh_depth_hold_admitted():
    assert tel.SrotTelemetry.depth_hold_refusal(_snapshot()) == ''


def test_go_to_sends_no_more_demand_after_pressure_mode_lost(monkeypatch):
    writes = []
    answers = iter(('', 'pressure lost'))
    monkeypatch.setattr(lv, '_srot_drive', lambda fc, **kw: writes.append(kw))
    state = NS(usable=True, sigma_xy_m=0.1, motion='', x_m=0.0, y_m=0.0, yaw_deg=0.0)
    outcome = lv.go_to_loop(
        fc=None, provider=lambda: state, x_m=2.0, y_m=0.0, tolerance_m=0.5,
        duration=3.0, gain=20.0, abort_fn=lambda: False, log=None,
        sleep=lambda _: None, control_guard=lambda: next(answers))
    assert outcome.code == lv.LOST and outcome.reason == 'pressure lost'
    assert len(writes) == 1
