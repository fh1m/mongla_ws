"""Read-only parameter snapshot and diff for commissioning (#617).

A snapshot records every PARAM_VALUE the board sent and names the indices
that never arrived; a missing parameter is missing, never a default.
"""
import json
from types import SimpleNamespace as NS

from mongla_manager import srot_connect as sc


def _pv(name, value, index, count):
    return NS(param_id=name, param_value=value, param_index=index, param_count=count)


def test_a_complete_listing_is_complete():
    snap = sc.params_from_messages([_pv('A', 1.0, 0, 2), _pv(b'B\x00', 2.5, 1, 2)])
    assert snap == {'count': 2, 'params': {'A': 1.0, 'B': 2.5}, 'missing': []}


def test_dropped_indices_are_named_not_filled():
    snap = sc.params_from_messages([_pv('A', 1.0, 0, 3), _pv('C', 3.0, 2, 3)])
    assert snap['missing'] == [1] and 'B' not in snap['params']


def test_a_repeat_keeps_the_latest_value():
    snap = sc.params_from_messages([_pv('A', 1.0, 0, 1), _pv('A', 4.0, 0, 1)])
    assert snap['params'] == {'A': 4.0}


def test_no_listing_is_empty_with_unknown_count():
    assert sc.params_from_messages([]) == {'count': None, 'params': {}, 'missing': []}


def test_diff_names_changed_added_and_removed():
    a = {'params': {'FRAME_REVERSE': 1.0, 'DEPTH_P': 0.5, 'OLD': 1.0}}
    b = {'params': {'FRAME_REVERSE': 0.0, 'DEPTH_P': 0.5, 'NEW': 2.0}}
    assert sc.diff_params(a, b) == [('changed', 'FRAME_REVERSE', 1.0, 0.0),
                                    ('added', 'NEW', None, 2.0),
                                    ('removed', 'OLD', 1.0, None)]
    assert sc.diff_params(a, a) == []


def test_diff_cli_exits_one_on_a_difference(tmp_path, capsys):
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    a.write_text(json.dumps({'params': {'X': 1.0}}))
    b.write_text(json.dumps({'params': {'X': 2.0}}))
    assert sc.main(['--params-diff', str(a), str(b)]) == 1
    assert 'X' in capsys.readouterr().out
    assert sc.main(['--params-diff', str(a), str(a)]) == 0


# ── Over the wire, against the fake Hengla board ──────────────────────────────
import os                                    # noqa: E402
import socket                                # noqa: E402
import sys                                   # noqa: E402

os.environ.setdefault('MAVLINK20', '1')      # before pymavlink picks its dialect
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_srot_board as fb                 # noqa: E402

import pytest                                # noqa: E402
from pymavlink import mavutil                # noqa: E402


@pytest.fixture
def link():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    host = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}',
                                      source_system=255, source_component=191)
    board = fb.FakeSrotBoard(port).start()
    host.wait_heartbeat(timeout=5)
    yield board, host
    board.close()
    host.close()


def test_a_snapshot_reads_every_row_the_board_has(link):
    board, host = link
    snap = sc._snapshot_params(host, timeout_s=5.0)
    assert snap['count'] == len(board.params) and snap['missing'] == []
    assert snap['params'] == pytest.approx(board.params, rel=1e-6)   # REAL32 on the wire


def test_a_stream_the_board_gave_up_on_is_reported_incomplete(link):
    board, host = link
    board.drop_param_indices = {1, 3}
    snap = sc._snapshot_params(host, timeout_s=3.0)
    assert snap['missing'] == [1, 3]
    assert len(snap['params']) == len(board.params) - 2
