"""Nothing is sent that nobody reads, in either direction.

Arati sent LANDING_TARGET for three months and the board dropped every one: the sender was built and
tested, and nothing compared it with a reader. This reads both programs and does. It runs in both
repositories' checks (the firmware's "Arati on this firmware" job runs this folder against its own
source, found by SROT_FW_DIR), so neither side can add half a link.

A one-sided message is allowed only here, with the reader or the reason written down, and an entry
whose reason is no longer true fails too.
"""
import functools
import re
from pathlib import Path

import pytest

from test_srot_protocol_drift import _FW

_SRC = Path(__file__).resolve().parents[2]

# Arati sends it and this firmware does not read it.
NOT_READ_BY_THE_BOARD = {
    'vision_position_estimate': 'off by default (`position_uplink`); the board keeps its own way swum '
                                'from the floor speed, and no pool position is fused there yet',
}
# The firmware sends it and Arati does not read it.
_STORED = 'answers a mission upload that the board stores and never flies: arati-gkwl removes it'
_BONDOR = 'Bondor reads the calibration it started (bondor/src/shared/protocol.ts)'
NOT_READ_BY_ARATI = {
    'mag_cal_progress': _BONDOR, 'mag_cal_report': _BONDOR,
    'mission_ack': _STORED, 'mission_count': _STORED, 'mission_item_int': _STORED,
    'mission_request_int': _STORED,
    'vibration': 'kept in the .tlog and read after the run by tools/pool/srot_replay.py',
}
# Names in NAMED_VALUE_* and DEBUG_* that Arati does not read.
NAMES_NOT_READ_BY_ARATI = {
    'NV_DROP': 'counts values the board could not queue; seen on the bench with connect --watch',
    'RPM_EVID': 'made for Arati and never read: arati-isk9 writes the reader',
}


def _read(root: Path, *globs: str, without: tuple = ()) -> str:
    files = sorted(f for g in globs for f in root.glob(g) if f.is_file()
                   and not any(w in f.relative_to(root).as_posix() for w in without))
    assert files, f'nothing to read under {root}'
    return '\n'.join(f.read_text(errors='ignore') for f in files)


@functools.lru_cache
def _arati() -> str:
    return _read(_SRC, '*/arati_*/**/*.py', '*/launch/*.py')


@functools.lru_cache
def _board() -> str:
    if _FW is None:
        pytest.skip('no firmware checkout beside this workspace')
    code = _read(_FW, 'src/**/*.cpp', 'src/**/*.h', 'include/*.h', without=('second_board', 'pico/'))
    return re.sub(r'//[^\n]*', '', code)


def one_sided(arati: str, board: str) -> tuple:
    """`(messages the board does not read, messages Arati does not read, names Arati does not read)`."""
    sent = set(re.findall(r'\bmav\.(\w+?)_send\b', arati))
    read = {m.lower() for m in re.findall(r'(?:case\s+|msgid\s*[!=]=\s*)MAVLINK_MSG_ID_(\w+)', board)}
    told = set(re.findall(r'\bmavlink_msg_(\w+?)_(?:pack|encode)\w*\(', board))
    names = set(re.findall(r'\b(?:sendNamed\w*|queueNamed\w*)\([^;"]*"([A-Z][A-Z0-9_]{1,9})"', board))
    names |= set(re.findall(r'\bbatch\.add\(\s*"([A-Z][A-Z0-9_]{1,9})"', board))
    names |= set(re.findall(r'\bchar\s+name\[\d*\]\s*=\s*"([A-Z][A-Z0-9_]{1,9})"', board))
    words = set(re.findall(r'\w+', arati))
    return (sent - read,
            {m for m in told if m.upper() not in words}, names - words)


@pytest.mark.parametrize('side, allowed', enumerate(
    (NOT_READ_BY_THE_BOARD, NOT_READ_BY_ARATI, NAMES_NOT_READ_BY_ARATI)))
def test_what_one_side_sends_the_other_reads(side, allowed):
    found = one_sided(_arati(), _board())[side]
    new, over = sorted(found - set(allowed)), sorted(set(allowed) - found)
    assert not new, (f'{new}: sent, and nobody reads it. Write the reader in the same change, or take the '
                     f'sender out. An entry in this file is for what a third party reads.')
    assert not over, f'{over} has both ends now: take it out of the list in this file'


def test_this_check_sees_the_link_that_was_half_built():
    """The very defect: Arati's sender, and a board without the case."""
    arati, board = _arati(), _board()
    half = re.sub(r'MAVLINK_MSG_ID_LANDING_TARGET\b', 'MAVLINK_MSG_ID_SOMETHING', board)
    assert 'landing_target' in one_sided(arati, half)[0]
    assert 'TGT_REC' in one_sided(re.sub(r'\bTGT_REC\b', 'x', arati), board + 'char name[10] = "TGT_REC";')[2]
    assert 'attitude' in one_sided(re.sub(r'\bATTITUDE\b', 'x', arati), board)[1]


def test_every_move_the_board_flies_has_a_command():
    """SROT_MOVE types and the reasons a move can end, by name on both sides."""
    from arati_control.fc import srot_protocol as sp
    config = (_FW / 'include' / 'config.h').read_text() if _FW else pytest.skip('no firmware checkout')
    ours = {v for n, v in vars(sp).items() if n.startswith('MOVE_') and isinstance(v, int)}
    for name, value in re.findall(r'#define\s+(SROT_MOVE_\w+_WIRE|SROT_MOVE_DETAIL_\w+)\s+(\d+)', config):
        assert int(value) in ours, f'{name} {value} is on the board and Arati has no name for it'
