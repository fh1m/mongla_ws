"""The board's own packer, compiled from the firmware, read by the host's decoder.

The names are told by the board and copied nowhere, so what must match is the layout. A value
under the wrong name would look plausible, so every case here is a way that could happen.
"""
import struct
import subprocess
from types import SimpleNamespace

import pytest

import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
from pymavlink import mavutil                                       # noqa: E402

from arati_control.fc import packed_names as pn                    # noqa: E402
from test_srot_protocol_drift import _FW                            # noqa: E402

pytestmark = pytest.mark.skipif(
    _FW is None or not (_FW / 'src/comms/packed_names.h').is_file(),
    reason='SROT firmware repo not checked out beside this workspace')

# Commands on stdin; every frame out as "type hex", every value left to NAMED_VALUE_FLOAT
# as "plain name".
BOARD = r'''
#include <cstdio>
#include <iostream>
#include <string>
#include "comms/packed_names.h"
int main() {
    mav_stream::PackedNames p;
    unsigned drop = 0;
    auto send = [&](uint16_t type, const uint8_t* data, unsigned size) {
        if (drop) { --drop; return false; }
        printf("%u ", type);
        for (unsigned i = 0; i < size; ++i) printf("%02x", data[i]);
        puts("");
        return true;
    };
    std::string word, name; unsigned n; float v;
    while (std::cin >> word) {
        if (word == "start") { std::cin >> n; p.start(uint16_t(n)); }
        if (word == "stop") p.stop();
        if (word == "tell") { std::cin >> n; p.tell(n, send); }
        if (word == "flush") p.flush(send);
        if (word == "refuse") std::cin >> drop;
        if (word == "add") { std::cin >> n >> name >> v; if (!p.add(n, name.c_str(), v, send)) printf("plain %s\n", name.c_str()); }
    }
}
'''


@pytest.fixture(scope='module')
def board(tmp_path_factory):
    folder = tmp_path_factory.mktemp('packed')
    (folder / 'board.cpp').write_text(BOARD)
    subprocess.run(['g++', '-std=c++17', '-I', str(_FW / 'src'), 'board.cpp', '-o', 'board'],
                   cwd=folder, check=True)

    def run(script):
        out = subprocess.run([str(folder / 'board')], input=script, text=True, check=True,
                             capture_output=True).stdout.split('\n')
        return [line.split(' ', 1) for line in out if line]
    return run


def _read(names, lines):
    out = []
    for kind, rest in lines:
        if kind != 'plain':
            assert len(rest) // 2 <= 128
            out += names.read(int(kind), bytes.fromhex(rest))
    return out


WANTED = [f'NAME_{i}' for i in range(100)] + ['KILL', 'KILL_FAULT', 'TEN_CHARSX']
ADD = ''.join(f'add 77 {n} {i}.5\n' for i, n in enumerate(WANTED))
TELL = ''.join(f'tell {t}\n' for t in range(0, 200, 10))


def test_every_value_comes_back_under_its_own_name(board):
    lines = board('start 4242\n' + ADD + TELL + ADD + 'flush\n')
    plain = [rest for kind, rest in lines if kind == 'plain']
    assert plain == WANTED, 'a name is sent plain until the board has told its number'
    names = pn.Names()
    got = _read(names, lines)
    assert got == [(77, n.encode()[:10], i + .5) for i, n in enumerate(WANTED)]
    assert names.unknown == 0
    values = sum(len(rest) // 2 + 17 for kind, rest in lines if kind == str(pn.VALUES))
    assert values / len(WANTED) < 6.5, 'bytes a value costs on the wire'


def test_a_restarted_board_is_never_read_with_the_old_names(board):
    names = pn.Names()
    _read(names, board('start 1\nadd 1 KILL 1\nadd 1 LEAK 0\ntell 0\n'))
    other = board('start 2\nadd 1 LEAK 0\nadd 1 KILL 1\ntell 0\nadd 5 LEAK 0\nadd 5 KILL 1\nflush\n')
    table = [line for line in other if line[0] == str(pn.NAMES)]
    values = [line for line in other if line[0] == str(pn.VALUES)]
    assert _read(names, values) == [] and names.unknown == 2     # numbers it cannot name
    _read(names, table)
    assert _read(names, values) == [(5, b'LEAK', 0.), (5, b'KILL', 1.)]


def test_a_name_whose_table_frame_did_not_go_out_stays_plain(board):
    lines = board('start 9\nadd 1 KILL 1\nrefuse 1\ntell 0\nadd 2 KILL 1\ntell 10\nadd 3 KILL 1\nflush\n')
    assert [kind for kind, _ in lines] == ['plain', 'plain', str(pn.NAMES), str(pn.VALUES)]
    assert _read(pn.Names(), lines) == [(3, b'KILL', 1.)]


def test_two_stamps_are_two_frames_and_a_late_listener_gets_the_names(board):
    lines = board('start 9\nadd 1 A 1\nadd 1 B 2\ntell 0\nadd 5 A 1\nadd 6 B 2\nflush\ntell 500\ntell 1500\n')
    assert _read(pn.Names(), lines) == [(5, b'A', 1.), (6, b'B', 2.)]
    assert [k for k, _ in lines].count(str(pn.NAMES)) == 2       # once, and one repeat
    late = pn.Names()
    _read(late, lines[-1:])
    assert late.names == {0: b'A', 1: b'B'}


def test_a_full_table_sends_the_rest_plain(board):
    many = ''.join(f'add 1 N{i} 0\n' for i in range(230))
    lines = board('start 9\n' + many + ''.join(f'tell {t}\n' for t in range(0, 400, 10)) + many + 'flush\n')
    assert len(_read(pn.Names(), lines)) == 200
    assert sum(1 for kind, _ in lines if kind == 'plain') == 230 + 30


def test_nothing_is_packed_before_it_is_asked_for_or_after_it_is_stopped(board):
    assert board('add 1 A 1\ntell 0\nflush\n') == [['plain', 'A']]
    assert board('start 3\nadd 1 A 1\ntell 0\nadd 2 A 1\nstop\nadd 3 A 1\nflush\n')[-1] == ['plain', 'A']


def test_a_connection_hands_them_out_as_named_values(board, tmp_path):
    """Through pymavlink itself: a .tlog read by the call every tool uses.

    Plain values come between the packed ones, as they do on the wire: a name is sent plain
    until its number has been told, and after a stop. One of those used to end the reader.
    """
    lines = board('start 7\nadd 5 KILL 1\nadd 5 LEAK 0\ntell 0\nadd 9 KILL 1\nadd 9 LEAK 0\nadd 9 LATE 3\n'
                  'flush\nstop\nadd 9 KILL 2\n')
    plain = {'KILL': iter((1., 2.)), 'LEAK': iter((0.,)), 'LATE': iter((3.,))}
    assert [kind for kind, _ in lines].count('plain') == 4
    log = tmp_path / 'packed.tlog'
    mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    stamp = struct.pack('>Q', 1_700_000_000_000_000)
    with open(log, 'wb') as f:
        f.write(stamp + mavutil.mavlink.MAVLink_heartbeat_message(12, 0, 0, 0, 3, 3).pack(mav))
        for kind, rest in lines:
            if kind == 'plain':
                msg = mavutil.mavlink.MAVLink_named_value_float_message(4, rest.encode(), next(plain[rest]))
            else:
                data = bytes.fromhex(rest)
                msg = mavutil.mavlink.MAVLink_tunnel_message(0, 0, int(kind), len(data),
                                                             data.ljust(128, b'\0'))
            f.write(stamp + msg.pack(mav))
    conn = pn.follow(mavutil.mavlink_connection(str(log)))
    got = []
    while (m := conn.recv_match(type='NAMED_VALUE_FLOAT')) is not None:
        got.append((m.time_boot_ms, m.name, m.value, m.get_srcSystem()))
        assert conn.messages['NAMED_VALUE_FLOAT'].value == m.value
    assert got == [(4, 'KILL', 1., 1), (4, 'LEAK', 0., 1), (4, 'LATE', 3., 1),
                   (9, 'KILL', 1., 1), (9, 'LEAK', 0., 1), (4, 'KILL', 2., 1)]


def test_an_unknown_number_asks_for_the_names_once_a_second(board):
    frame = [r for k, r in board('start 7\nadd 5 KILL 1\ntell 0\nadd 9 KILL 1\nflush\n')
             if k == str(pn.VALUES)][0]
    data = bytes.fromhex(frame)
    msg = mavutil.mavlink.MAVLink_tunnel_message(0, 0, pn.VALUES, len(data), data.ljust(128, b'\0'))
    msg._timestamp = 0.
    conn = SimpleNamespace(recv_msg=lambda: msg, messages={})
    asked = []
    pn.follow(conn, ask=lambda: asked.append(1))
    for _ in range(5):
        assert conn.recv_msg().get_type() == 'TUNNEL'
    assert len(asked) == 1


# Opens a link, reads named values, and does not need the packed form.
PLAIN = {
    'tools/site/board_snapshot.py': 'alone on the serial port: nobody has asked for the packed form',
    'src/arati_manager/arati_manager/flare_order_send.py': 'over the radio, where they stay plain',
    'src/arati_manager/arati_manager/srot_recorder.py': 'writes raw frames and opens no link',
}


def test_every_reader_of_named_values_reads_both_forms():
    """The board has one link: once the manager asks, every tool on the router gets this form."""
    from pathlib import Path
    root = Path(__file__).resolve().parents[3]
    missing, readers = [], 0
    for path in [*root.glob('src/*/*/**/*.py'), *root.glob('tools/**/*.py')]:
        text, name = path.read_text(), str(path.relative_to(root))
        if '/test/' in name or 'NAMED_VALUE' not in text:
            continue
        if not any(w in text for w in ('mavlink_connection(', 'parse_char(', 'fc.master')):
            continue
        readers += 1
        if 'packed_names.follow' not in text and name not in PLAIN:
            missing.append(name)
    assert readers >= 6 and missing == []
