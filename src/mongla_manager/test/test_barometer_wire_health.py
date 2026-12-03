"""The real ten-character MAVLink field must reach the health classifier."""
from mongla_control.fc import srot_protocol as sp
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
