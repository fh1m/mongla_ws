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
        b.add(float(i), 20, 'manager', f'[ARDUB] Bar30 #{2023 + i} SDA/SCL 11>11 clk0 idle')
        b.add(float(i), 20, 'manager', '[ARDUB] Bar30 reset I2C error')
    rows = b.view(10)
    assert len(rows) == 2 and rows[-1][4] == 3
    assert next(r for r in rows if 'idle' in r[3])[3].startswith('[ARDUB] Bar30 #2025')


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
