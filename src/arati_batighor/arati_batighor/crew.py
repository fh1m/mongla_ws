"""Who is at a browser, and what each of them may do: rules with no ROS in them.

One team runs the vehicle in its slot, and all of it drives (owner, 2026-12-24): nobody claims,
asks or gives.

  * Anyone who has typed a name may send any verb, start a mission and choose the live camera.
    The log says who. Two verbs at once are the manager's to settle, as for two terminals.
  * `disarm`, `stop`, `surface` and aborting a mission need no name.
  * A browser beats once a second for its name. A name quiet for `LOST_S` is away, and a verb it sent
    by hand that is still running is cancelled: a closed laptop must not leave a hull swimming. Whoever
    comes back is on a new visit, so a verb from before is not theirs again. A mission is not cancelled.
  * Arming needs both safety confirmations ticked.
  * The detectors' live settings are closed while a mission runs (owner, 2026-11-12): a run must see
    what it started with.

`operate.py` is the node around this; it owns the clock and the vehicle.
"""
from __future__ import annotations

from dataclasses import dataclass, field

LOST_S = 3.0              # a browser beats every second; three missed is gone
ANYONE = frozenset({'disarm', 'stop', 'surface'})
ARM_CONFIRMS = frozenset({'propellers_clear', 'kill_switch_manned'})
CAMERAS = ('forward', 'downward')
# The detector settings an operator may change, with the type each holds.
# Each one the detector applies live (detector_setup._on_parameter_change).
TUNABLE = {'conf': float, 'nms_floor': float, 'nms_iou': float,
           'active_model': str, 'classes': str}
NAME_FIRST = 'type your name first'


@dataclass
class Verdict:
    ok: bool
    message: str


@dataclass
class Crew:
    here: dict = field(default_factory=dict)     # name -> when last heard
    visits: dict = field(default_factory=dict)   # name -> how many times it has come
    events: list = field(default_factory=list)   # what changed, for the log

    def heard(self, operator: str, now: float) -> Verdict:
        """A beat or a request from this name."""
        if not operator:
            return Verdict(False, NAME_FIRST)
        self.tick(now)
        if operator not in self.here:
            self.visits[operator] = self.visits.get(operator, 0) + 1
            self.events.append(f'{operator} is here')
        self.here[operator] = now
        return Verdict(True, 'here')

    def tick(self, now: float) -> bool:
        """Advance the clock. True when somebody just went away."""
        gone = [who for who, last in self.here.items() if now - last > LOST_S]
        for who in gone:
            del self.here[who]
            self.events.append(f'{who} is away: silent for {LOST_S:.0f} s')
        return bool(gone)

    def visit(self, operator: str) -> int:
        """Which visit this name is on now; 0 while it is away."""
        return self.visits[operator] if operator in self.here else 0

    def may_send(self, operator: str, cmd: str, confirms=()) -> Verdict:
        if cmd in ANYONE:
            return Verdict(True, 'open to everyone')
        if not operator:
            return Verdict(False, f'{NAME_FIRST}: the log says who sent {cmd}')
        if cmd == 'arm':
            missing = sorted(ARM_CONFIRMS - set(confirms))
            if missing:
                return Verdict(False, 'arm needs both confirmations: ' + ', '.join(missing))
        return Verdict(True, 'ok')

    def may_tune(self, operator: str, mission: str) -> Verdict:
        if not operator:
            return Verdict(False, NAME_FIRST)
        if mission:
            return Verdict(False, f'tuning is closed while mission {mission} runs')
        return Verdict(True, 'ok')
