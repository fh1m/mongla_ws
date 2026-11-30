"""Pure goal-acceptance policy for the /mongla/move action server.

Extracted from `auv_manager_node.goal_callback` so the safety-bypass rule is
unit-testable without spinning a live ROS2 node. The rule (CLAUDE.md §8, safety):
the **safety verbs** (`disarm` / `stop` / `surface`) bypass the `command_active`
gate so they always execute even while another command runs — and accepting one
while busy signals a cooperative abort to the running loop so it releases the lock.
"""
from __future__ import annotations

SAFETY_VERBS = frozenset({'disarm', 'stop', 'surface'})


def goal_acceptance(cmd, command_active, safety_verbs=SAFETY_VERBS):
    """Decide whether to accept an incoming goal. Returns ``(accept, signal_abort)``.

    - **idle** (``command_active`` False): accept any verb; no abort.
    - **busy + non-safety verb**: reject (one command at a time).
    - **busy + safety verb**: accept AND signal abort (pre-empt the running loop).
    """
    if not command_active:
        return True, False
    if cmd in safety_verbs:
        return True, True
    return False, False


# ── the gate that enforces the policy above ──────────────────────────────────
#
# Why this is an object and not a bool. `goal_acceptance` is the right rule and
# it was always correct; the defect was that applying it took TWO steps in two
# different callbacks:
#
#     goal_callback(B)     read  node.command_active        -> False, ACCEPT
#     execute_callback(A)  write node.command_active = True
#
# On a ReentrantCallbackGroup under a MultiThreadedExecutor nothing holds a lock
# across that gap, so both goals were accepted and two motion loops drove the
# board at once. REPRODUCED 40/40 at hand-off delays of 20, 5 and 1 ms.
#
# A test-and-set has to be ONE operation, so the state and the rule live together
# and the rule is applied while the lock is held. There is no public setter.
#
# The lock is held only ACROSS the decision. It never wraps a MAVLink write, a
# motion loop, or anything that can block -- a gate that can deadlock the action
# server is worse than the race it replaces.
import threading
import time

# How long an unconfirmed claim may stand before it is treated as leaked. Well
# above any plausible ACCEPT -> EXECUTING hand-off (measured in milliseconds) and
# well below an operator's patience.
COMMAND_GATE_STALE_S = 5.0


class _AdmissionToken:
    """One admission's cancellation lifetime, including admitted async work."""

    def __init__(self):
        self.revoked = False


class _CommandGate:
    """One request owns the gate until its execute callback finishes.

    The request object, not its verb name, identifies the claim. Cancellation
    retains that claim while the loop drains; safety verbs can still pre-empt it.
    Abort callbacks must only signal cooperative cancellation, never perform I/O.
    """

    def __init__(self, stale_s: float = COMMAND_GATE_STALE_S) -> None:
        self._lock = threading.Lock()
        self._owner = None        # the exact request handed to execute_callback
        self._token = None        # immutable admission identity, never reused
        self._claimed_at = 0.0    # monotonic, for the leak reaper
        self._confirmed = False   # execute_callback was reached
        self._stale_s = stale_s

    @property
    def active(self) -> bool:
        with self._lock:
            return self._owner is not None

    def claim(self, request, policy, signal_abort=None):
        """Apply `policy(request.cmd, busy)` and atomically take the gate.

        Returns the policy's own ``(accept, signal_abort)`` unchanged, so the rule
        stays exactly the one `goal_acceptance` states and this adds only atomicity.
        """
        with self._lock:
            accept, abort = policy(request.cmd, self._owner is not None)
            if accept:
                if self._token is not None:
                    self._token.revoked = True
                # Signal before publishing the new owner. A delayed callback for
                # an older acceptance must not abort a newer command's context.
                if abort and signal_abort is not None:
                    signal_abort()
                self._owner = request
                self._token = _AdmissionToken()
                self._claimed_at = time.monotonic()
                self._confirmed = False
            return accept, abort

    def confirm(self, request):
        """The claim reached execute_callback: return its token, or None.

        None means the gate does not hold an unconfirmed claim for this request -- it
        was reaped, or a later claim took it over (a second `stop` arriving
        before the first one started). Running anyway would drive the board
        unguarded, so the caller refuses the goal instead.
        """
        with self._lock:
            if self._owner is not request or self._confirmed:
                return None
            self._confirmed = True
            return self._token

    def owns(self, token) -> bool:
        """Whether an execution still holds the active gate claim."""
        with self._lock:
            return token is not None and token is self._token

    def revoked(self, token) -> bool:
        """Sticky cancellation, distinct from normal completion of the verb.

        An admitted payload sequence may finish after its align goal returns.
        Normal release therefore does not cancel it. Pre-emption, cancellation
        and stale-claim reaping permanently revoke the admission; a new safety
        goal finishing cannot make the old admission valid again.
        """
        with self._lock:
            return token is None or token.revoked

    def cancel(self, request, signal_abort) -> bool:
        """Signal only this owner, retaining its claim through execute's finally."""
        with self._lock:
            if self._owner is not request:
                return False
            self._token.revoked = True
            signal_abort()
            return True

    def signal_if_current(self, token, signal_abort) -> bool:
        """Signal recovery only for this still-current admission.

        A safety facade must not let an old callback increment the abort epoch
        of a newer owner. This operation checks and signals under one short
        lock, without revoking the safety command's own admission. The callback
        must never perform wire I/O.
        """
        with self._lock:
            if token is None or token is not self._token or token.revoked:
                return False
            signal_abort()
            return True

    def release(self, token) -> bool:
        """End the claim `token` names, including its drain. False if not ours.

        A pre-empted loop must not free its pre-emptor's claim. Before the
        token, `release()` cleared whatever held the gate: `disarm` pre-empts a
        `move_forward`, the move's `finally` runs, and the gate is empty while
        `disarm` is still executing -- so an ordinary verb could start beside it.
        """
        with self._lock:
            if token is None or token is not self._token:
                return False
            self._owner = None
            self._token = None
            self._confirmed = False
            return True

    def reap_stale(self):
        """Release and return a claim that was never confirmed. None if nothing leaked.

        Only UNCONFIRMED claims. A long-running command is confirmed and must
        never be timed out here -- a `move_forward 120` is not a leak.
        """
        with self._lock:
            if self._owner is None or self._confirmed:
                return None
            if time.monotonic() - self._claimed_at < self._stale_s:
                return None
            leaked, self._owner = self._owner.cmd, None
            self._token.revoked = True
            self._token = None
            return leaked
