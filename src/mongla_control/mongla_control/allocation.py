"""What the board will deliver of a demand, computed before it is sent.

When a demand drives any thruster past full, the board scales every axis down
together and puts no per-command answer on the wire. A host that does not know
keeps asking, sees no response, and winds its integrator against the limit: at
close range, exactly where a vision alignment integrates a lateral error.

The demand is ours and the hull's geometry is known, so the cut is computed
here first. The geometry and the solve are `geometric_allocation`; this module
only speaks the board's language, six demands in -1..1 where 1 is the most one
axis can do alone (the firmware's `allocator::authority`).

What shares a limit on this hull (FRAME_CLASS 4): sway and yaw use the same two
tunnels, so they compete. Surge is the stern unit alone and competes with
nothing. Roll, pitch and heave share the four vertical units.

Caution: the board's cut reaches further than the thrusters that ran out. Its
default policy (ALLOC_PRIO 0) scales all six axes by one number, so a sway and
yaw demand that overfills the tunnels also weakens the depth and level hold.
Fitting the demand here first keeps that from happening.

Two approximations. The stick is compared as if it were the allocator's input,
though the board shapes yaw through its rate loop first, and the board's own
attitude and depth efforts are not known here.

`tools/bench/control_bench/test_frame4_allocation.py` holds this against the
firmware's compiled allocator.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Tuple

from .geometric_allocation import AXES, BOARD_AXIS, GeometricAllocator

# The board's order: the arguments of `mixer::mix`.
DEMAND_AXES = ('roll', 'pitch', 'yaw', 'throttle', 'forward', 'lateral')

# The CAD frame has the bow at -z and y up, so forward is -z and roll about the
# forward axis changes sign. Positive board yaw turns the bow right, which is
# negative about up (the firmware's `yaw_sign` -1 on frame 4).
_SIGN = {'sway': 1.0, 'heave': 1.0, 'surge': -1.0,
         'pitch': 1.0, 'yaw': -1.0, 'roll': -1.0}

_HULL = GeometricAllocator()
# Wrench per unit of board demand, signed, for each CAD axis.
_WRENCH = {axis: _SIGN[axis] * _HULL.authority(axis) for axis in AXES}


@dataclass(frozen=True)
class Allocation:
    scale: float                   # 1.0 = delivered in full, 0.5 = half of every axis
    delivered: Dict[str, float]    # the demand as the hull will feel it

    @property
    def saturated(self) -> bool:
        return self.scale < 1.0 - 1e-9


def _solve(demand: dict, *, prioritise: bool) -> Tuple[float, Dict[str, float]]:
    unknown = set(demand) - set(DEMAND_AXES)
    if unknown:
        raise KeyError(f'not a board axis: {sorted(unknown)}')
    if not all(math.isfinite(v) for v in demand.values()):
        raise ValueError(f'demand must be finite: {demand}')
    # The board clamps each demand to -1..1 before it allocates.
    wrench = {axis: _WRENCH[axis] * max(-1.0, min(1.0, float(demand.get(BOARD_AXIS[axis], 0.0))))
              for axis in AXES}
    got = _HULL.allocate(**wrench, prioritise=prioritise)
    return got.scale, {BOARD_AXIS[axis]: got.achieved[i] / _WRENCH[axis]
                       for i, axis in enumerate(AXES)}


def allocate(**demand: float) -> Allocation:
    """What the board will do with this demand: one scale for all six axes."""
    return Allocation(*_solve(demand, prioritise=False))


def prioritise(demand: dict) -> dict:
    """Fit a demand inside the hull by giving up the least important axis.

    Yaw comes first: a heading error points the tool at the wrong place, and a
    slower approach is only late. The order is `geometric_allocation`'s. A
    demand that already fits comes back unchanged, and no axis is ever raised
    or reversed.
    """
    out = {name: float(demand.get(name, 0.0)) for name in DEMAND_AXES}
    if not allocate(**demand).saturated and all(abs(v) <= 1.0 for v in out.values()):
        return out
    _, fitted = _solve(demand, prioritise=True)
    return {name: math.copysign(min(abs(fitted[name]), abs(want)), want)
            for name, want in out.items()}
