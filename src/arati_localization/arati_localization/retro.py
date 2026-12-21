"""Apply every filter event at the instant it describes, not the instant it arrived.

The defect this fixes. The invariant filter predicted on the IMU at its board
stamp but applied flow, depth, fixes and headings ON ARRIVAL. Flow is stamped at
the exposure midpoint and lands 30-60 ms later; a prop fix is computed from a
detection and lands later still. Applying either to the CURRENT state compares a
measurement of the past against a prediction of the present, and the motion in
between becomes innovation the filter believes is error.

THE METHOD, and why this shape. Standard retrodiction for delayed measurements:
restore the state as it was at the measurement's time, apply it, re-propagate
forward (FusionCore, arXiv 2605.25239; the Stone Soup OOSM example). The usual
form re-propagates buffered IMU only. That is NOT enough here: the node also
applies the board's attitude on every IMU sample, and ZUPT and depth between
them, so dropping those on replay would release attitude and diverge (measured on
the vehicle without the attitude update: 7.1e6 m in 35 s). So this buffers EVERY
event -- predicts and updates alike -- each with the filter snapshot taken just
before it ran, and a late event is inserted at its time and the tail replayed in
order.

The cost is proportional to how LATE a measurement is, not to the horizon: a flow
sample 50 ms late replays ~2-3 IMU steps and their attitude updates. The horizon
only bounds memory and how late a fix may still arrive and be used.

Pure Python + the filter. No ROS.
"""
from __future__ import annotations

import bisect
import math
from dataclasses import dataclass
from typing import Callable, List, Optional


@dataclass
class _Event:
    t: float
    fn: Callable
    before: dict           # filter snapshot taken just before `fn` ran
    # A PROPAGATION over (t - span, t], and how to rebuild it over any other
    # duration -- so a late measurement can land INSIDE it (see `run`). None
    # for an update, which happens at an instant.
    span: float = 0.0
    make: Optional[Callable] = None


def snapshot(filt) -> dict:
    """Everything an update can change, including the gate's own counters --
    a replay must not count one measurement's rejection twice. The filter
    names the list (`RIEKF.REPLAY_STATE`), so it cannot drift from here."""
    return filt.replay_state()


def restore(filt, snap: dict) -> None:
    filt.set_replay_state(snap)


class Retrodictor:
    """Event log over `horizon_s` of filter time, with replay on a late event."""

    def __init__(self, filt, horizon_s: float = 2.0):
        self.filt = filt
        self.horizon_s = float(horizon_s)
        self._events: List[_Event] = []
        self.replayed = 0          # events re-run because something arrived late
        self.late = 0              # events inserted behind the newest
        self.refused = 0           # older than the horizon: not applied

    def run(self, t: float, fn: Callable, *, span: float = 0.0,
            make: Optional[Callable] = None) -> bool:
        """Apply `fn(filter)` as of time `t`. False if `t` is too old to reach.

        A propagation passes `span` (its duration, ending at `t`) and `make`
        (`make(duration) -> fn`), which is what lets a later, late measurement
        split it.
        """
        if not math.isfinite(float(t)):
            # A non-finite time cannot be ordered: refuse it before it touches
            # the log rather than let bisect fail half way through a replay.
            self.refused += 1
            return False
        ev = self._events
        # A propagation covers [t - span, t]; a measurement is the instant t.
        start = t - span if make is not None else t
        if make is not None and ev and 0.0 < ev[-1].t - start <= math.ulp(t):
            # Subtracting a duration can land one floating-point step below
            # the previous interval's end. That boundary is not an overlap.
            start = ev[-1].t
        if not ev or start >= ev[-1].t:
            self._exec_append(t, fn, span, make)
            self._prune()
            return True
        # Bisect on the events themselves: building a list of every time first
        # made each late arrival cost the whole retained log (issues #369, #395).
        i = bisect.bisect_right(ev, start, key=lambda e: e.t)
        if make is not None and ev[i].t - start <= math.ulp(t):
            start = ev[i].t
            i = bisect.bisect_right(ev, start, key=lambda e: e.t)
        if start < ev[0].t:
            self.refused += 1
            return False
        # A propagation can contain measurements delivered before it (#547).
        # They are replayed between pieces of THIS propagation, as a late
        # measurement splits one already in the log. Two overlapping
        # propagations would integrate the same time twice: refused.
        if make is not None and any(e.make is not None and e.t - e.span < t
                                    for e in ev[i:]):
            self.refused += 1
            return False
        # A late event that raises must leave the log and the filter exactly
        # as they were; otherwise the tail it cut out is lost (issue #418).
        # Only ev[i:] is cut and re-appended, so only it is saved: a copy of
        # the whole log would cost what the bisection saves.
        saved = (snapshot(self.filt), ev[i:], self.late, self.replayed)
        try:
            restore(self.filt, ev[i].before)
            tail = ev[i:]
            del ev[i:]
            self.late += 1
            first = tail[0]
            if make is not None:
                cursor = start
                for e in tail:
                    end = min(e.t, t)
                    if end > cursor:
                        self._exec_append(end, make(end - cursor), end - cursor, make)
                        cursor = end
                    self._exec_append(e.t, e.fn, e.span, e.make)
                if cursor < t:
                    self._exec_append(t, make(t - cursor), t - cursor, make)
                self.replayed += len(tail)
                self._prune()
                return True
            if make is None and first.make is not None and first.t - first.span < t:
                # The late event lands inside a propagation (issue #31). Applying
                # it before that step evaluated it at the PREVIOUS IMU sample, up
                # to one step (20 ms at 50 Hz) earlier than it happened. Split the
                # step at `t`: propagate to `t`, apply, propagate the rest. The
                # IMU sample is held across both halves, exactly as the unsplit
                # step held it, so this introduces no new approximation.
                head = t - (first.t - first.span)
                self._exec_append(t, first.make(head), head, first.make)
                self._exec_append(t, fn, span, make)
                rest = first.t - t
                self._exec_append(first.t, first.make(rest), rest, first.make)
                tail = tail[1:]
                self.replayed += 1
            else:
                self._exec_append(t, fn, span, make)
            for e in tail:
                self._exec_append(e.t, e.fn, e.span, e.make)
            self.replayed += len(tail)
            self._prune()
            return True
        except Exception:
            state, tail, self.late, self.replayed = saved
            ev[i:] = tail
            restore(self.filt, state)
            raise

    def newest_t(self):
        return self._events[-1].t if self._events else None

    def _exec_append(self, t: float, fn: Callable, span: float = 0.0,
                     make: Optional[Callable] = None) -> None:
        before = snapshot(self.filt)
        try:
            fn(self.filt)
        except BaseException:
            # A measurement that raises part-way must not leave a half-applied
            # update behind for the next one to build on (the in-order half of
            # #418; the late path restores its whole transaction in run()).
            restore(self.filt, before)
            raise
        self._events.append(_Event(t, fn, before, span, make))

    def _prune(self) -> None:
        ev = self._events
        cutoff = ev[-1].t - self.horizon_s
        k = 0
        while k < len(ev) - 1 and ev[k].t < cutoff:
            k += 1
        if k:
            del ev[:k]
