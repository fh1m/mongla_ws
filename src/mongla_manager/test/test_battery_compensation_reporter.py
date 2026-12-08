"""Whether the same demand is the same thrust on this pack, graded from BAT_COMP.

The board divides each thruster's duty by the pack's fraction of full
(srot-control-board#131). Whether that is live was not readable from the
companion until the board reported it (#143). Absent must not read as OK.
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))

from mongla_manager.health import State                               # noqa: E402
from mongla_manager.health_reporters import battery_compensation      # noqa: E402
from code_text import code_of_file                                    # noqa: E402


@pytest.mark.parametrize('absent', [None, float('nan'), float('inf')])
def test_absent_is_unknown_and_says_which_firmware(absent):
    h = battery_compensation(absent)
    assert h.state is State.UNKNOWN
    assert '#143' in h.evidence


@pytest.mark.parametrize('off', [0.0, -1.0])
def test_off_is_degraded_and_says_what_it_costs(off):
    h = battery_compensation(off)
    assert h.state is State.DEGRADED
    assert 'pack drains' in h.evidence


def test_on_is_ok_and_shows_the_pack_fraction():
    h = battery_compensation(13.2 / 16.8)
    assert h.state is State.OK
    assert '79 %' in h.evidence


def test_the_reporter_is_registered_and_reads_the_board():
    src = code_of_file(Path(__file__).resolve().parents[1] / 'mongla_manager' / 'node_health.py')
    assert "self._health.register('battery_compensation'" in src
    assert "getattr(fc, 'battery_compensation'" in src


def test_the_accessor_reads_the_named_value():
    from mongla_control.fc.srot_fc import SrotFC
    assert SrotFC.BATTERY_COMP_NAME == 'BAT_COMP'
    fc = SrotFC.__new__(SrotFC)
    fc._named_value = {'BAT_COMP': 0.79}.get
    assert fc.battery_compensation() == 0.79
