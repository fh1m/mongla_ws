"""The link view shows every channel the board sends.

A name in no group used to be dropped without a word, so a channel new
firmware added (`ESC_PRES`, `MIX_ZSUM`, `MIX_ZNUM`, `FRAME_ACT`) was on the
wire and invisible to the operator.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_manager import connect_report, srot_connect   # noqa: E402


def _text(named):
    snap = srot_connect.Snapshot()
    snap.window_s = 1.0
    snap.named = dict(named)
    return re.sub(r'\x1b\[[0-9;]*m', '', '\n'.join(connect_report._link(snap)))


def test_a_name_in_no_group_is_still_shown():
    text = _text({'DEPTH_CMD': 0.5, 'BRAND_NEW': 7.0})
    assert 'BRAND_NEW=7' in text and 'DEPTH_CMD=0.5' in text


def test_the_channels_newer_firmware_sends_have_a_group():
    grouped = {k for _, keys in srot_connect._NAMED_GROUPS for k in keys}
    assert {'ESC_PRES', 'MIX_ZSUM', 'MIX_ZNUM', 'FRAME_ACT'} <= grouped
