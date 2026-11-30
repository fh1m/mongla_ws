"""Capture-ordered model generations, shared by every detection consumer.

A generation is meaningful only within one producer lifetime. The UUID keeps a
restarted producer's counter separate, while the capture watermark prevents a
delayed first-seen writer from replacing newer evidence. Clock resets require a
consumer restart/recovery; they never silently turn an old frame into a new one.
No ROS imports: the contract applies equally to empty frames and recorded data.
"""
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class StreamDecision:
    accepted: bool
    changed: bool = False
    reason: str = ''
    observed: bool = True


class StreamGate:
    """Reject stale generations before they can touch a consumer's caches."""

    def __init__(self, *, retired_limit: int = 32):
        self.identity = None
        self.model_identity = ''
        self.stamp = None
        self._retired = deque(maxlen=max(1, int(retired_limit)))

    def check(self, msg) -> StreamDecision:
        try:
            producer = str(msg.producer_id)
            generation = int(msg.generation)
            model = str(msg.model_identity)
            sec, ns = int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)
        except (AttributeError, TypeError, ValueError, OverflowError):
            return StreamDecision(False, reason='missing stream metadata')
        if (not producer or not model or generation < 1
                or sec < 0 or not 0 <= ns < 1_000_000_000
                or (sec, ns) == (0, 0)):
            return StreamDecision(False, reason='invalid stream metadata')
        observed = bool(getattr(msg, 'observed', True))
        if not observed and getattr(msg, 'detections', ()):
            return StreamDecision(False, reason='reset contains detection evidence')
        stamp = (sec, ns)
        identity = (producer, generation)
        changed = identity != self.identity
        if self.identity is not None:
            old_producer, old_generation = self.identity
            if producer in self._retired:
                return StreamDecision(False, reason='retired producer')
            if producer == old_producer:
                if generation < old_generation:
                    return StreamDecision(False, reason='older generation')
                if generation == old_generation and model != self.model_identity:
                    return StreamDecision(False, reason='model changed without generation')
                if stamp < self.stamp or (not changed and stamp == self.stamp):
                    return StreamDecision(False, reason='old or duplicate capture')
            elif stamp <= self.stamp:
                return StreamDecision(False, reason='older producer capture')
            else:
                self._retired.append(old_producer)
        self.identity, self.model_identity, self.stamp = identity, model, stamp
        return StreamDecision(True, changed=changed, observed=observed)


def copy_identity(source, target):
    """Carry the producing detector's identity through a derived rung."""
    target.producer_id = source.producer_id
    target.generation = source.generation
    target.model_identity = source.model_identity
    return target
