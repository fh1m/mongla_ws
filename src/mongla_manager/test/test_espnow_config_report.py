"""The diagnostic reads the AUTO dependencies and separates intent from health."""
import re
from types import SimpleNamespace as NS

import pytest

from mongla_manager import connect_report, srot_connect


def values():
    return {**{name: float(expected or 1) for name, expected, *_ in srot_connect.sp.SAFETY_GATES},
            'ESPNOW_EN': 0.0, 'PM1_SRC': 1.0, 'PM2_SRC': 2.0}


def test_parameter_reader_requests_auto_dependencies_as_well_as_gate_values():
    expected = values()
    requested = []
    conn = NS(target_system=1, target_component=1)
    conn.mav = NS(param_request_read_send=lambda system, component, name, index:
                  requested.append(name.decode()))
    conn.recv_match = lambda **kw: NS(param_id=requested[-1], param_value=expected[requested[-1]])
    actual = srot_connect.read_safety_gates(conn)
    assert actual['PM1_SRC'] == 1 and actual['PM2_SRC'] == 2
    assert set(requested) == set(srot_connect.sp.SAFETY_GATE_READ_PARAMS)


@pytest.mark.parametrize('enable,p2,phrase,grade', [
    (0, 2, 'AUTO requests radio', 'OK'),
    (0, 0, 'AUTO idle', 'CRIT'),
    (-1, 2, 'forced OFF', 'CRIT'),
    (1, None, 'forced ON', 'OK'),
    (0, None, 'AUTO unresolved', 'CRIT'),
])
def test_report_describes_requested_configuration_without_claiming_live_radio(
        monkeypatch, enable, p2, phrase, grade):
    params = values()
    params.update(ESPNOW_EN=enable, PM2_SRC=p2)
    monkeypatch.setattr(connect_report, 'read_safety_gates', lambda conn: params)
    text = re.sub(r'\x1b\[[0-9;]*m', '', '\n'.join(connect_report._safety_config(object())))
    row = next(line for line in text.splitlines() if 'ESPNOW_EN' in line)
    assert phrase in row and grade in row
    assert 'configuration is not evidence of live radio/sensor health' in text
    assert 'every safety gate live' not in text
