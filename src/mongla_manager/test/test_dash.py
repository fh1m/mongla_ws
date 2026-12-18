"""mongla-dash's pure parts: the log book, the board lines, the tmux bar."""
import math

from mongla_manager import dash
from mongla_manager.dash import LogBook, health_rows, num, status_line


def test_a_repeated_line_is_counted_not_reprinted():
    """The manager's scroll was unreadable mostly from repeats; falsified by a
    repeat taking a row, or by a different node's equal line being folded in."""
    b = LogBook()
    for _ in range(3):
        b.add(1.0, 20, 'manager', 'Received  invalid sequence number.')
    b.add(2.0, 30, 'bridge', 'Received invalid sequence number.')
    rows = b.view(10)
    assert [(r[2], r[4]) for r in rows] == [('manager', 3), ('bridge', 1)]
    assert b.view(10, warn_only=True) == rows[1:]


def test_interleaved_counters_fold_and_the_newest_text_is_kept():
    """The board interleaves its lines and numbers each one (Kutum, 2026-12-17:
    "Bar30 #2023 ... idle", then #2024 four lines later). Falsified by a row per
    counter, or by an older number shown as the latest."""
    b = LogBook()
    for i in range(3):
        b.add(float(i), 20, 'manager', f'[BOARD] Bar30 #{2023 + i} SDA/SCL 11>11 clk0 idle')
        b.add(float(i), 20, 'manager', '[BOARD] Bar30 reset I2C error')
    rows = b.view(10)
    assert len(rows) == 2 and rows[-1][4] == 3
    assert next(r for r in rows if 'idle' in r[3])[3].startswith('[BOARD] Bar30 #2025')


def test_an_absent_number_is_never_zero_and_no_state_says_so():
    assert num(float('nan')) == '--' and num(None, unit='V') == '-- V' and num(0.0) == '0.00'
    assert status_line({}, 10.0) == 'NO STATE'
    snap = {'state': {'armed': True, 'mode': 'AUTO', 'depth_m': -0.2, 'yaw_deg': 181.4, 'rail': math.nan},
            'state_at': 9.5, 'pack': 14.62, 'doing': {'now': {'verb': 'set_depth'}}}
    assert status_line(snap, 10.0) == 'ARMED  AUTO  0.20 m  181 deg  14.6 V  set_depth'
    assert status_line(snap, 12.0) == 'NO STATE'          # 2.5 s old


def test_the_board_lines_are_found_by_the_managers_names_and_ungraded_said_so():
    rows = health_rows({'mongla: leak': (0, 'dry'), 'mongla: thruster_power': (2, 'KILL ENGAGED')})
    assert rows[1] == ('leak', 0, 'dry') and rows[2] == ('kill', 2, 'KILL ENGAGED')
    assert rows[0] == ('link', None, '')


def test_a_board_line_of_readings_becomes_aligned_cells_never_cut_mid_reading():
    line = 'BAT main 15.2 V | thruster 14.8 V | DEPTH 0.20 err 0.01 | WTEMP 24.1 | MAGACC 0 | LEAK dry'
    rows = dash.cells(line, 66)
    assert rows == ['BAT main 15.2 V       thruster 14.8 V       DEPTH 0.20 err 0.01',
                    'WTEMP 24.1            MAGACC 0              LEAK dry']
    assert all(len(r) <= 66 for r in rows)
    assert dash.cells('firmware behaviour rev 20 (>= 20 required)', 20) == ['firmware behaviour r']


def test_hull_and_power_rows_render_absence_as_dashes_and_alarm_on_wet_or_kill():
    rows = {r[0]: r for r in dash.power_rows({}, None, None)}
    assert rows['hull'][1:] == ('--  (no power-board link)', 6)
    assert rows['leak'][1] == '--' and rows['kill'][1].startswith('--')
    stale = {'HULL_KPA': math.nan, 'LEAK': math.nan}
    stale_rows = {r[0]: r for r in dash.power_rows(stale, None, None)}
    assert stale_rows['hull'][1].startswith('--')
    assert stale_rows['leak'][1:] == ('--', 6)   # a stale leak channel is unknown, not dry
    live = {'HULL_KPA': 101.3, 'HULL_DKPA': 0.42, 'LEAK': 1.0, 'KILL': 0.0, 'KILL_FAULT': 0.0,
            'ESPN_GAPS': 3.0, 'ESPN_GAPMS': 180.0, 'CURR': 2.5, 'WTEMP': 24.1}
    rows = {r[0]: r for r in dash.power_rows(live, 14.8, 5.1)}
    assert rows['hull'][1] == '101.3 kPa   +0.42 kPa since sealed'
    warm = {r[0]: r for r in dash.power_rows({**live, 'HULL_C': 31.25}, 14.8, 5.1)}
    assert warm['hull'][1] == '101.3 kPa   +0.42 kPa since sealed   air 31.2 C'
    assert rows['leak'] == ('leak', 'WET', 4) and rows['kill'] == ('kill', 'clear', 3)
    assert rows['pack'][1] == '14.80 V thrusters   5.10 V electronics   2.5 A'
    assert rows['esp-now'][1] == '3 gaps, longest 180 ms'
    assert dash.power_rows({'KILL': 1.0}, None, None)[3][1:] == ('ENGAGED', 4)
