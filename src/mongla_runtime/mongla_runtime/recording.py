"""What a Mongla recording is, for every package that starts one.

`mongla-up`'s session bag (kutum/stack.sh), a mission's blackbox
(mongla_planner/blackbox.py) and the Recording tab (mongla_batighor/recording.py)
record the same set, and the blackbox list is one file that all three front ends
read. Here, below them all, because the planner and Batighor cannot import each
other (batighor -> planner -> manager -> batighor is a cycle).
"""
from __future__ import annotations

import os
from pathlib import Path

# Every topic but raw images (their JPEG streams stay), zstd-compressed MCAP.
# test_blackbox.py holds kutum/stack.sh's BAG_ARGS equal to this.
RECORD_ARGS = ('--all-topics', '--include-hidden-topics',
               '--exclude-topic-types', 'sensor_msgs/msg/Image',
               '--storage-preset-profile', 'zstd_fast')


def blackbox_list() -> Path:
    """~/mongla/deck/blackbox: the missions that record themselves, one name per line.

    Beside the deck's missions folder, which MONGLA_DECK_MISSIONS moves (a test, a
    second deck), so the list moves with it.
    """
    missions = os.environ.get('MONGLA_DECK_MISSIONS') or str(Path.home() / 'mongla' / 'deck' / 'missions')
    return Path(missions).expanduser().parent / 'blackbox'
