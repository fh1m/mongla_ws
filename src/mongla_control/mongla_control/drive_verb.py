"""`drive`: one leased compound leg on MANUAL_CONTROL (#614).

Surge, sway, heave and yaw rate leave in ONE MANUAL_CONTROL frame, so the
board never sees half a command. The leg is a lease: it ends at `duration`
(at most `DRIVE_MAX_LEASE_S`), on abort, or the moment the mode it was
admitted in is lost, and it always ends neutral. A longer route is a script
of legs, each admitted again.

What the board does with each axis (task_control_loop.cpp, depth_control.cpp):

    DEPTH_HOLD  surge, sway, yaw rate as given; heave moves the depth TARGET
                (depth::update, at up to MAX_CLIMB_MS), it is not thrust
    STABILIZE   surge, sway, yaw rate; heave is open-loop thrust, no depth loop

In both, attitude::stabilize holds roll and pitch level: MANUAL_CONTROL
carries no roll or pitch, so stock firmware has no streamed roll or pitch
and this verb does not pretend otherwise.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

from .errors import MovementError
from .motion_vision.srot_drive import _srot_drive
from .vision_verbs import _require_srot_vision_mode

# A lease, not a measurement: the longest one leg may run before it must be
# admitted again. Long enough for a pool leg, short enough that a mission bug
# cannot hold a demand on for a lap of the pool.
DRIVE_MAX_LEASE_S = 10.0
DRIVE_PERIOD_S = 0.05            # 20 Hz, the rate the other MANUAL_CONTROL loops send

DONE, ABORTED, LOST = 0, 4, 1    # the vision verbs' codes for the same outcomes
_NAMES = {DONE: 'DONE', ABORTED: 'ABORTED', LOST: 'LOST'}

_HONOURED = {
    'DEPTH_HOLD': ('surge, sway and yaw rate as given; heave moves the depth target '
                   '(a climb rate), the board holds the depth'),
    'STABILIZE': ('surge, sway and yaw rate as given; heave is open-loop thrust, '
                  'no depth loop'),
}
_NO_ROLL_PITCH = ('roll and pitch held level by the board: no streamed roll or pitch '
                  'on stock firmware')


def honoured_axes(mode: str) -> str:
    """What the board does with each axis of this leg, in words."""
    return f'{mode}: {_HONOURED.get(mode, "unknown mode")}; {_NO_ROLL_PITCH}'


def drive_demand(*, surge, sway, heave, yaw_rate, gain) -> dict:
    """Unit axes times the gain cap, in percent. Out of range is refused, not clamped."""
    gain = float(gain)
    if not (math.isfinite(gain) and 0.0 < gain <= 100.0):
        raise ValueError(f'drive: gain must be in (0, 100] %, got {gain}')
    axes = {'surge': surge, 'sway': sway, 'heave': heave, 'yaw_rate': yaw_rate}
    for name, v in axes.items():
        v = float(v)
        if not (math.isfinite(v) and -1.0 <= v <= 1.0):
            raise ValueError(f'drive: {name} must be in [-1, 1], got {v}')
    k = gain
    return {'fwd_pct': float(surge) * k, 'lat_pct': float(sway) * k,
            'up_pct': float(heave) * k, 'yaw_pct': float(yaw_rate) * k}


def lease_refusal(duration) -> str:
    d = float(duration)
    if not (math.isfinite(d) and 0.0 < d <= DRIVE_MAX_LEASE_S):
        return (f'drive: duration must be in (0, {DRIVE_MAX_LEASE_S:g}] s, got {d}; '
                'a longer route is several legs')
    return ''


@dataclass
class DriveOutcome:
    code: int
    reason: str
    elapsed_s: float

    @property
    def name(self) -> str:
        return _NAMES[self.code]


def drive_loop(*, send, demand, duration, abort_fn, guard,
               clock=time.monotonic, sleep=time.sleep) -> DriveOutcome:
    """Send the same four-axis frame until the lease ends, an abort, or a lost mode."""
    t0 = clock()
    while True:
        if abort_fn():
            return DriveOutcome(ABORTED, 'aborted', clock() - t0)
        why = guard()
        if why:
            return DriveOutcome(LOST, why, clock() - t0)
        if clock() - t0 >= duration:
            return DriveOutcome(DONE, f'lease of {duration:g} s ended', clock() - t0)
        send(**demand)
        sleep(DRIVE_PERIOD_S)


class DriveVerb:
    """`drive`; mixed into `Mongla`."""

    def drive(self, surge=0.0, sway=0.0, heave=0.0, yaw_rate=0.0, duration=2.0,
              gain=30.0, keep_mode=False):
        """One compound leg: every axis in one frame, for a bounded lease.

        Unspecified axes are zero. Enters DEPTH_HOLD itself unless `keep_mode`
        (then STABILIZE is kept, without depth hold); SURFACE is never left.
        `success` is a leg that ran its whole lease; the message says what the
        mode did with each axis.
        """
        try:
            demand = drive_demand(surge=surge, sway=sway, heave=heave,
                                  yaw_rate=yaw_rate, gain=gain)
        except (TypeError, ValueError) as exc:
            return self._make_result(False, str(exc), final_value=math.nan)
        why = lease_refusal(duration)
        if why:
            return self._make_result(False, why, final_value=math.nan)
        duration = float(duration)
        with self._command_scope('drive'):
            try:
                mode = _require_srot_vision_mode(self.fc, self.log, 'drive',
                                                 self._abort_fn,
                                                 keep_mode=bool(keep_mode))
            except MovementError as exc:
                return self._make_result(False, str(exc), final_value=math.nan)
            guard = (self.fc.depth_hold_refusal if mode == 'DEPTH_HOLD'
                     else lambda: self.fc.mode_kept_refusal(mode))
            why = guard()
            if why:
                return self._make_result(False, f'drive REFUSED: {why}',
                                         final_value=math.nan)
            axes = honoured_axes(mode)
            self.log.info(f'[CMD  ] drive {duration:g} s at gain {float(gain):g}%: '
                          f'{demand}; {axes}')
            fc = self.fc

            def send(**d):
                # Raw demand: the operator set each axis, so nothing is refitted.
                _srot_drive(fc, prioritise=False, **d)

            try:
                out = drive_loop(send=send, demand=demand, duration=duration,
                                 abort_fn=self._abort_fn, guard=guard)
            finally:
                self._send_neutral_and_settle()
            # Two call sites: rclpy refuses one site that changes severity.
            if out.code == DONE:
                self.log.info(f'[CMD  ] drive {out.name}: {out.reason}')
            else:
                self.log.warning(f'[CMD  ] drive {out.name}: {out.reason}')
            return self._make_result(out.code == DONE,
                                     f'drive {out.name}: {out.reason}. {axes}',
                                     final_value=float(out.code),
                                     elapsed_s=out.elapsed_s)
