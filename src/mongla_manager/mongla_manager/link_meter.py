"""What the SROT link is carrying now: bytes and frames per second, per type.

A count divided by uptime answers "how much since boot" and hides a stream
that stopped; a sliding window answers "what is arriving now". The reader
thread, the one place every frame passes, feeds it with `note`; a 1 Hz timer
reads it into `/mongla/board_link`.

The line is SROT_BAUD, 8N1: ten bits a byte, so a tenth of the baud in bytes/s
is all it can carry. The board's own view of the link (SYS_STATUS drop rate and error
count) is kept beside ours, as it last arrived; absent until it does.

That view is the board's RECEIVE side. Its transmit side is ours to count:
every MAVLink frame carries its sender's sequence number, so a jump in it is
frames the board sent that never reached the parser here (a bad frame, an
overrun buffer, a dropped USB transfer). Without it a gap in a stream cannot
be told from a board that stopped sending.
"""
from __future__ import annotations

import collections
import math
import threading

from .connection_config import SROT_BAUD

WINDOW_S = 4.0
LINE_BYTES_PER_S = SROT_BAUD / 10
# The MAVLink sequence is 8 bits: at the board's 150 to 200 frames a second it
# wraps in about 1.3 s, so after a longer silence it cannot say what was lost. A
# reboot (which restarts it) and an unplugged cable are both that long.
SEQ_SILENCE_S = 1.0
# A frame this far BEHIND the newest arrived late (UDP), it was not sent 250 later.
REORDER_FRAMES = 16


class LinkMeter:
    def __init__(self, window_s: float = WINDOW_S):
        self.window_s = window_s
        self._hits = collections.deque()          # (monotonic, type, bytes)
        self._loss = collections.deque()          # (monotonic, frames lost before this one)
        self._last_seq = {}                       # (sysid, compid) -> (newest sequence, when)
        self._lock = threading.Lock()
        self.drop_pct = math.nan
        self.errors = math.nan

    def note(self, msg, now: float) -> None:
        """One frame off the wire. Called on the reader thread: never raises."""
        kind = msg.get_type()
        try:
            nbytes = len(msg.get_msgbuf())
        except Exception:                          # noqa: BLE001 -- a bad frame has no buffer
            nbytes = 0
        if kind == 'SYS_STATUS':
            self.drop_pct = getattr(msg, 'drop_rate_comm', math.nan) / 100.0
            self.errors = float(getattr(msg, 'errors_comm', math.nan))
        try:
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            seq = int(msg.get_seq())
        except Exception:                          # noqa: BLE001 -- a bad frame has no header
            src = None
        with self._lock:
            if src is not None and kind != 'BAD_DATA':
                self._note_seq(src, seq, now)
            self._hits.append((now, kind, nbytes))
            self._trim(now)

    def _note_seq(self, src, seq: int, now: float) -> None:
        """File one frame's gap. Called with the lock held."""
        last, heard = self._last_seq.get(src, (None, now))
        if last is None or now - heard > SEQ_SILENCE_S:
            self._last_seq[src] = (seq, now)
            self._loss.append((now, 0))
            return
        ahead = (seq - last) % 256
        if ahead == 0:                             # the same frame again, not a new one
            self._last_seq[src] = (last, now)
            return
        if ahead >= 256 - REORDER_FRAMES:          # late: it was counted lost when skipped
            self._last_seq[src] = (last, now)
            self._loss.append((now, -1))
            return
        self._last_seq[src] = (seq, now)
        self._loss.append((now, ahead - 1))

    def read_loss(self, now: float) -> tuple[int, int]:
        """(frames lost, frames sent) over the window, INFERRED from the sequence.

        A gap means frames we never parsed. No gap does not prove the board took
        a given sensor sample, and a silence over `SEQ_SILENCE_S` is not counted
        at all: sample age is the evidence for both.
        """
        with self._lock:
            self._trim(now)
            loss = list(self._loss)
        lost = max(0, sum(n for _, n in loss))     # the skip may have left the window
        return lost, lost + len(loss)

    def read_bad(self, now: float) -> int:
        """Frames that arrived and failed to parse, over the window."""
        with self._lock:
            self._trim(now)
            hits = list(self._hits)
        return sum(1 for _, kind, _ in hits if kind == 'BAD_DATA')

    def read(self, now: float) -> tuple[float, dict]:
        """(bytes per second, {message type: frames per second}) over the window."""
        with self._lock:
            self._trim(now)
            hits = list(self._hits)
        rates = collections.Counter(kind for _, kind, _ in hits)
        return (sum(n for _, _, n in hits) / self.window_s,
                {kind: n / self.window_s for kind, n in sorted(rates.items())})

    def _trim(self, now: float) -> None:
        cut = now - self.window_s
        while self._hits and self._hits[0][0] < cut:
            self._hits.popleft()
        while self._loss and self._loss[0][0] < cut:
            self._loss.popleft()
