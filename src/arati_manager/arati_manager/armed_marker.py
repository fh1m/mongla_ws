"""Tells the machine that the board is armed, in a file, while the board says so.

The router that owns the board's port cannot ask the board anything before it opens the
port, and opening it resets the board. So `kutum/system/systemd/srot-router-hold` reads this
file instead: its age is the age of the last armed heartbeat.
"""
from __future__ import annotations

import os
from typing import Optional

# In RAM, so a reboot clears it. srot-router-hold reads the same path.
PATH = '/dev/shm/arati_board_armed'


class ArmedMarker:
    def __init__(self, path: Optional[str] = None):
        self.path = path or os.environ.get('ARATI_ARMED_MARKER') or PATH
        self.failed = ''

    def note(self, armed: Optional[bool]) -> None:
        """`SrotFC.armed_state()`: True, False, or None when the board has gone quiet.

        Quiet changes nothing. The file then keeps the time of the last armed heartbeat,
        which is what the router's restart has to know.
        """
        if armed is None:
            return
        try:
            if armed:
                with open(self.path, 'w'):
                    pass
                os.utime(self.path)
            elif os.path.exists(self.path):
                os.unlink(self.path)
            self.failed = ''
        except OSError as exc:
            self.failed = str(exc)
