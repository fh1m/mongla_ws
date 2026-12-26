"""Receive and heartbeat service for an exclusively owned standalone SROT link.

The ROS manager supplies these services itself. Bench tools using SrotFC directly
must keep both alive for the entire operation, including cleanup: SrotFC only
reads caches and cannot receive its own confirmations.
"""
from __future__ import annotations

import threading
import time

from arati_control.fc import packed_names


class SrotStandaloneLink:
    """Opt-in link worker; never start alongside another reader on this master.

    The caller owns the port guard and connection lifetime. This context owns one
    nonblocking reader and sends companion heartbeats at 2 Hz. A bounded batch
    keeps a continuously busy receive stream from starving heartbeat or shutdown.
    """

    def __init__(self, fc):
        self.fc = fc
        packed_names.follow(fc.master)
        self._stop = threading.Event()
        self._thread = None
        self._error = None

    def __enter__(self):
        if self._thread is not None:
            raise RuntimeError('standalone link context cannot be reused')
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='srot-standalone-link')
        self._thread.start()
        return self

    def _run(self):
        try:
            hooks = {name: getattr(self.fc, hook) for name, hook in (
                ('NAMED_VALUE_FLOAT', 'note_named_value'),
                ('NAMED_VALUE_INT', 'note_named_value'),
                ('BATTERY_STATUS', 'note_battery'),
                ('STATUSTEXT', 'note_statustext'),
                ('PARAM_VALUE', 'note_param_value'),
                ('UNKNOWN_291', 'note_esc_status'),
                ('ESC_STATUS', 'note_esc_status'),
                ('COMMAND_ACK', 'note_command_ack'),
                ('MISSION_REQUEST_INT', 'note_line_answer'),
                ('MISSION_REQUEST', 'note_line_answer'),
                ('MISSION_ACK', 'note_line_answer'))}
            next_heartbeat = 0.0
            while not self._stop.is_set():
                now = time.monotonic()
                if now >= next_heartbeat:
                    self.fc.send_gcs_heartbeat()
                    next_heartbeat = now + 0.5
                for _ in range(64):
                    msg = self.fc.master.recv_match(blocking=False)
                    if msg is None:
                        break
                    msg._mono = time.monotonic()
                    hook = hooks.get(msg.get_type())
                    if hook is not None:
                        hook(msg)
                self._stop.wait(0.01)
        except Exception as exc:
            self._error = exc
            self._stop.set()

    def check(self):
        if self._error is not None:
            raise RuntimeError('standalone SROT receive/heartbeat worker failed') from self._error

    def __exit__(self, exc_type, exc, tb):
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            raise RuntimeError('standalone SROT link worker did not stop')
        if exc_type is None:
            self.check()
        return False
