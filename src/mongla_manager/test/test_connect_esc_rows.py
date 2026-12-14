"""`connect` shows the thruster rows the board actually fills."""
from types import SimpleNamespace

from mongla_manager import srot_connect as sc
from mongla_manager.connect_report import _thrusters


def test_temperatures_come_from_named_values_and_an_absent_esc_is_not_zero():
    snap = sc.Snapshot()
    snap.msgs['ESC_TELEMETRY_1_TO_4'] = SimpleNamespace(
        rpm=[0] * 4, temperature=[0] * 4)
    snap.msgs['ESC_TELEMETRY_5_TO_8'] = SimpleNamespace(
        rpm=[0] * 4, temperature=[0] * 4)
    snap.named.update({f'ESC_TEMP{i}': 20.0 + i for i in range(1, 8)})
    snap.named['RPM_VALID'] = 127.0          # outputs 1-7; 8 has no ESC
    rows = {line.split()[0]: line.split()[1:] for line in _thrusters(snap)
            if line.split() and line.split()[0] in ('rpm', 'temp')}
    assert rows['rpm'] == ['0'] * 7 + ['--']
    assert rows['temp'] == ['°C', '21', '22', '23', '24', '25', '26', '27', '--']
