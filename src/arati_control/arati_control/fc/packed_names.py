"""The board's packed named values, read back as NAMED_VALUE_FLOAT messages.

A NAMED_VALUE_FLOAT is 30 bytes for a 4-byte number, and they were 43 % of the link in the
pool (measured-bars 142). The board packs them for a listener that asks
(`SET_MESSAGE_INTERVAL` on TUNNEL): each name gets a number, told once, and a value then costs
5 bytes. The layout is the firmware's `comms/packed_names.h`; nothing about the names is copied
here, because the board tells them.

`follow(conn)` makes a pymavlink connection, live or a .tlog, hand out the same
NAMED_VALUE_FLOAT messages as before, so no reader changes. A number whose name has not been
heard gives nothing, and asks the board for the names again.
"""
from __future__ import annotations

import collections
import os
import struct
import time

os.environ['MAVLINK20'] = '1'   # before pymavlink: TUNNEL is a MAVLink 2 message (fc/_srot_base.py)
from pymavlink import mavutil  # noqa: E402

VALUES, NAMES = 0xA701, 0xA702          # TUNNEL payload types
TUNNEL = mavutil.mavlink.MAVLINK_MSG_ID_TUNNEL
ASK_EVERY_S = 1.0


class Names:
    """One boot's names. A new epoch is a new boot, and forgets them."""

    def __init__(self):
        self.epoch, self.names = None, {}
        self.unknown = 0                # values dropped because their name was not known

    def read(self, kind: int, data: bytes):
        """[(stamp_ms, name, value)] of one payload; a table of names gives none."""
        if len(data) < 3:
            return []
        epoch = struct.unpack_from('<H', data)[0]
        if epoch != self.epoch:
            self.epoch, self.names = epoch, {}
        if kind == NAMES:
            for i, name in enumerate(data[3:].split(b'\0')[:-1]):
                self.names[data[2] + i] = name
            return []
        if len(data) < 6:
            return []
        stamp = struct.unpack_from('<I', data, 2)[0]
        out = []
        for at in range(6, len(data) - 4, 5):
            number, value = struct.unpack_from('<Bf', data, at)
            if number in self.names:
                out.append((stamp, self.names[number], value))
            else:
                self.unknown += 1
        return out


def follow(conn, ask=None):
    """Have `conn` also hand out the values packed inside its TUNNEL messages.

    `ask()` requests the names again; the default sends the command on `conn`, and a log,
    which cannot be asked, is only read.
    """
    if not hasattr(conn, 'recv_msg') or hasattr(conn, 'packed_names'):
        return conn                     # a test's stand-in, or already followed
    if ask is None:
        def ask():
            if not getattr(conn, 'filename', None):
                conn.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                           0, TUNNEL, 1e6, 0, 0, 0, 0, 0)
    names, waiting = Names(), collections.deque()
    receive, asked = conn.recv_msg, [-ASK_EVERY_S]

    def recv_msg():
        if waiting:
            msg = waiting.popleft()
            # pymavlink's own way in: it keeps every name's last value beside the newest, and fails for
            # good on the next plain value if they are missing (BUGS.md B-198).
            mavutil.add_message(conn.messages, 'NAMED_VALUE_FLOAT', msg)
            return msg
        msg = receive()
        if msg is None or msg.get_type() != 'TUNNEL' or msg.payload_type not in (VALUES, NAMES):
            return msg
        missed = names.unknown
        for stamp, name, value in names.read(msg.payload_type, bytes(msg.payload[:msg.payload_length])):
            one = mavutil.mavlink.MAVLink_named_value_float_message(stamp, name, value)
            one._header, one._timestamp = msg.get_header(), msg._timestamp
            waiting.append(one)
        now = time.monotonic()
        if names.unknown > missed and now - asked[0] >= ASK_EVERY_S:
            asked[0] = now
            ask()
        return msg

    if hasattr(conn, 'skip_to_type'):   # a log goes straight to the next message of the type asked for
        skip = conn.skip_to_type

        def skip_to_type(wanted):
            if not waiting:             # moving on now would step over a frame
                skip(wanted | {'TUNNEL'} if 'NAMED_VALUE_FLOAT' in wanted else wanted)
        conn.skip_to_type = skip_to_type
    conn.recv_msg = recv_msg
    conn.packed_names = names
    return conn
