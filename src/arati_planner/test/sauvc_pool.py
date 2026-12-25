"""A stand-in for `arati` in the SAUVC missions: it remembers what it was asked, and finds what `sees` allows."""
import contextlib
import logging
import math

from arati_planner.client import TaskAbandoned
from arati_planner.dsl_detections import Where
from arati_planner.vision_dsl import VisionResult


class Pool:
    """`sees`: `{name: how many searches it takes, or None for never}`; `misses`: names whose vision move fails so many times."""

    def __init__(self, sees=(), misses=None, order=None, abandon=(), breaks=None):
        self.sees, self.misses, self.abandon, self.breaks = dict(sees), dict(misses or {}), set(abandon), breaks
        self.calls, self.notes, self.known, self.heading, self.order = [], [], set(), 0.0, order
        self.log, self.clear, self.vision = logging.getLogger('t'), None, self

    @property
    def sent(self):
        return [c[0] for c in self.calls]

    def did(self, name):
        return [c for c in self.calls if c[0] == name]

    def __getattr__(self, name):
        if name.startswith('_'):
            raise AttributeError(name)

        def call(*a, **k):
            self.calls.append((name, a, k))
            if name == self.breaks:
                raise RuntimeError(f'{name} broke')
            return True
        return call

    def search(self, name, how='look', seconds=30.0, camera=None):
        self.calls.append(('search', (name,), {'how': how, 'seconds': seconds}))
        left = self.sees.get(name)
        if left is None:
            return False
        self.sees[name] = left - 1
        if left <= 1:
            self.known.add(name)
        return left <= 1

    def where(self, name, **_k):
        out = Where('unknown')
        out.known = name in self.known
        return out

    def _see(self, verb, name, k):
        self.calls.append((verb, (name,), k))
        if name not in self.known and not (k.get('search') and self.search(name, k['search'])):
            return VisionResult(False, 'LOST')
        if self.misses.get(name, 0) > 0:
            self.misses[name] -= 1
            return VisionResult(False, 'TIMEOUT', saw_target=True)
        return VisionResult(True, 'ESTIMATED_CROSSING', saw_target=True)

    def through(self, name, **k):
        return self._see('through', name, k)

    def touch(self, name, **k):
        return self._see('touch', name, k)

    def over(self, name, **k):
        return self._see('over', name, k)

    def held_heading(self):
        return self.heading % 360.0

    def yaw_right(self, deg, **k):
        self.calls.append(('yaw_right', (deg,), k))
        self.heading += deg

    def yaw_left(self, deg, **k):
        self.calls.append(('yaw_left', (deg,), k))
        self.heading -= deg

    def travel(self):
        return None

    def around_now(self):
        return {}

    def around(self, *_a, **_k):
        return []

    def flare_order(self, timeout=0.0):
        return self.order

    def note(self, name, msg, success=True):
        self.notes.append((name, msg, success))

    @contextlib.contextmanager
    def task(self, name, deadline_s=None):
        self.calls.append(('task', (name, deadline_s), {}))
        assert deadline_s and math.isfinite(deadline_s)
        if name in self.abandon:
            raise TaskAbandoned(name)
        yield
