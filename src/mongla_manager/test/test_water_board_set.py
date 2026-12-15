"""The board parameters flown in water are checked, not remembered (measured-bars §124)."""

from mongla_manager.bringup_board import _water_set_verdict
from mongla_manager.bringup_grade import PASS, WARN
from mongla_manager.water_board_set import WATER_SET


def _float32(x):
    import struct
    return struct.unpack('f', struct.pack('f', x))[0]


def test_the_board_as_flown_passes_even_through_float32():
    level, _, why = _water_set_verdict({k: _float32(v) for k, v in WATER_SET.items()})
    assert level == PASS and '§124' in why


def test_a_changed_gain_is_named_with_the_way_back():
    read = dict(WATER_SET, MOT_SPIN_MIN=0.15)
    level, title, why = _water_set_verdict(read)
    assert level == WARN and 'MOT_SPIN_MIN 0.15 (water 0.03)' in why and '--param-set' in why
    assert 'DEPTH_P' not in why


def test_a_build_without_the_depth_filter_is_called_out():
    read = dict(WATER_SET, DEPTH_FLTE=None, DEPTH_SLEW=None)
    level, _, why = _water_set_verdict(read)
    assert level == WARN and 'srot #191' in why


def test_an_unread_board_is_not_a_pass():
    level, _, _ = _water_set_verdict({k: None for k in WATER_SET})
    assert level == WARN


def test_the_set_is_the_one_in_the_ledger():
    """Every value here appears in measured-bars §124, so the two cannot drift apart."""
    import pathlib
    import re
    root = pathlib.Path(__file__).resolve().parents[3]
    text = (root / '.claude/context/measured-bars.md').read_text()
    sec = text.split('## 124.', 1)[1].split('\n## ', 1)[0]
    for name, value in WATER_SET.items():
        assert name in sec, f'{name} is not in measured-bars §124'
        num = f'{value:g}'
        assert re.search(rf'{re.escape(name)}`?\s+{re.escape(num)}\b', sec), \
            f'{name} {num} is not what §124 says'
