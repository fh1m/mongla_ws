"""A line put on the board: the standard mission upload, answered request by request. Mixed into `SrotFC`.

The board asks for each point (MISSION_REQUEST_INT) and says at the end whether it took them (MISSION_ACK). Both are read by the reader
thread, which hands them to `note_line_answer`; this side answers from the thread of the move.
"""
from __future__ import annotations

import math
import queue
import time

from . import srot_protocol as sp

_ANSWER_S = 1.0             # without a word for so long the count is sent again
_TRIES = 4
_WAYPOINT, _FRAME_LOCAL_FRD, _ACCEPTED = 16, 20, 0


class SrotLine:
    """`put_line`; mixed into `SrotFC`."""

    _line_answers = None    # a queue while an upload runs

    def note_line_answer(self, msg) -> None:
        """Reader-thread hook: MISSION_REQUEST_INT, MISSION_REQUEST and MISSION_ACK, those for us."""
        q = self._line_answers
        if q is not None and getattr(msg, 'target_system', sp.SOURCE_SYSID) in (0, sp.SOURCE_SYSID) \
                and getattr(msg, 'target_component', sp.SOURCE_COMPID) in (0, sp.SOURCE_COMPID):
            q.put(msg)

    def put_line(self, items, abort_fn=None) -> str:
        """`items` (`line.items`) on the board. '' when it took them, else why not. Nothing moves."""
        q = self._line_answers = queue.Queue()
        try:
            for _ in range(_TRIES):
                self._line_send('mission_count_send', len(items))
                heard = time.monotonic()
                while time.monotonic() < heard + _ANSWER_S:
                    if abort_fn is not None and abort_fn():
                        return 'aborted before it started'
                    try:
                        msg = q.get(timeout=0.05)
                    except queue.Empty:
                        continue
                    heard = time.monotonic()
                    if msg.get_type() == 'MISSION_ACK':
                        if msg.type == _ACCEPTED:
                            return ''
                        return f'the board did not take the line (MAV_MISSION_RESULT {msg.type})'
                    if 0 <= msg.seq < len(items):
                        self._line_point(msg.seq, items[msg.seq])
            return 'the board did not ask for the points of the line'
        finally:
            self._line_answers = None

    def _line_send(self, name, *args) -> None:
        with self._tx_lock:
            getattr(self.master.mav, name)(self.master.target_system, self.master.target_component, *args)

    def _line_point(self, seq, item) -> None:
        from ..line import NONE
        self._line_send('mission_item_int_send', seq, _FRAME_LOCAL_FRD, _WAYPOINT, 0, 1, 0.0, item.slow_mms / 1000.0, 0.0,
                        math.nan if item.bow_cdeg == NONE else item.bow_cdeg / 100.0, item.x, item.y,
                        math.nan if item.down_mm == NONE else item.down_mm / 1000.0)
