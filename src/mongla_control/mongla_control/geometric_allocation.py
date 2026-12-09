"""Allocate a wrench to thrusters using the hull's real geometry.

Why this exists, and why it is not `allocation.py`. That module mirrors the
BOARD's mixer -- an 8x6 matrix of +-1 for a vectored-6DOF frame -- to predict
what the firmware will do to a demand we already composed. This module does the
opposite job for a different vehicle: given a wrench we WANT, it solves for the
thruster commands that produce it, on the seven thrusters of the final Mongla
hull (`config/hull_geometry.yaml`, read from Mongla.step). A cached SVD handles
redundant and rank-deficient geometries without normal equations; the seven
have rank 6 and one null direction (the four verticals span three rows).

The two describe different vehicles and both are correct about theirs. Keeping
them apart is deliberate; merging them would produce one matrix that is wrong
about both. The board flies its own mixer until firmware PR #39 replaces it.

What a +-1 mixer costs. Used as a force sum, +-1 entries overstate surge and
sway by 1/cos(45 deg) = 41 %, they carry no moment arms at all, and they cannot
express a dead thruster. Here the moment arms are measured: 0.177 / 0.176 m for
yaw, 0.259 / 0.261 m for pitch and 0.116 m for roll, read off the CAD.

The units are not newtons, and this module will not pretend otherwise.
`thrust` is a signed fraction of one thruster's full output, -1..1. Converting
that to force needs `k_n_per_rpm2`, which has no value anywhere in this tree on
purpose, and predicting motion needs a mass the CAD cannot give (no material is
assigned to any part). So the wrench rows are "force-like" and "moment-like" in
consistent units, exact in DIRECTION and RATIO, and silent about magnitude.

The frame is the STEP's: z the long axis with the axial unit at +z, y up, x
across. The axial unit pushes from the stern, so the bow is -z and starboard
+x (`hull_geometry.yaml` `frame`, the firmware's frame 4); each motor's
polarity on its channel is the vehicle's to settle.

Every axis is actuated on this hull, so nothing is refused. An axis whose
thrusters are disabled becomes unactuated, computed from the live geometry,
and a demand on it is then REFUSED rather than silently dropped: rounding an
impossible request to zero would let a caller believe the vehicle holds an
attitude it cannot hold.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

# One truth, two copies -- handled the way `MIXER` handles it. These mirror
# `config/hull_geometry.yaml`, read from Mongla.step on 2026-12-03. The file is
# not parsed at runtime; its regression asserts the two agree instead of
# trusting them to. Positions are each propeller's hub, in metres from the hull
# axis at mid-length; axes are the CAD's positive direction.
#
#   name          position (m, STEP frame about the origin)   axis
THRUSTERS: Tuple[Tuple[str, Tuple[float, float, float], Tuple[float, float, float]], ...] = (
    ('lateral_a',  (0.008350, -0.001061,  0.177358), (1.0, 0.0, 0.0)),
    ('lateral_b',  (0.008350, -0.001061, -0.175699), (1.0, 0.0, 0.0)),
    ('vertical_a', (0.0,       0.007450,  0.258500), (0.0, 1.0, 0.0)),
    ('vertical_b', (0.0,       0.007450, -0.260500), (0.0, 1.0, 0.0)),
    ('axial',      (0.0,       0.0,       0.323550), (0.0, 0.0, 1.0)),
    ('roll_a',     (-0.115941, 0.005482,  0.001383), (0.0, 1.0, 0.0)),
    ('roll_b',     (0.115571,  0.005802,  0.002222), (0.0, 1.0, 0.0)),
)

# Wrench rows, in the STEP frame. Named for what they physically are so a
# diagnostic can say WHICH authority ran out rather than printing an index.
AXES: Tuple[str, ...] = ('sway', 'heave', 'surge', 'pitch', 'yaw', 'roll')
#                          Fx      Fy       Fz      Mx      My     Mz

# An axis is unactuated when no thruster contributes to it at all. Computed,
# never declared: if a thruster moves or dies, this follows it.
_UNACTUATED_TOL = 1e-6

# The most passes the priority fit makes; it stops as soon as one changes nothing.
_MAX_PASSES = 64


def _cross(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


# Moments are taken about this point, in the STEP frame.
#
# It is the construction origin (the hull axis at mid-length) because the
# centre of mass is unknown, not because the two are the same (issue #9).
# Onshape has no material on any part, so `hull_geometry.yaml` holds
# `unknown.centre_of_mass_m: null`, and a test keeps this constant at the
# origin until that entry gets a value -- then requires the two to agree. What
# it moves when set: a CoM `h` below the thrust lines adds `h` times the sway
# row to the roll row, so pure sway rolls the hull; and every arm shifts by the
# offset. Measure it (a float test and a tilt test), do not estimate it.
REFERENCE_M: Tuple[float, float, float] = (0.0, 0.0, 0.0)


def build_b(thrusters=THRUSTERS, reference=REFERENCE_M) -> Tuple[Tuple[float, ...], ...]:
    """The 6xN allocation matrix: force rows then moment rows.

    Column j is what thruster j produces at unit output -- its axis as a force,
    and `(r - reference) x axis` as a moment. That is the whole model, and it
    is why the moment arms are real distances instead of signs.
    """
    if len(reference) != 3 or not all(math.isfinite(v) for v in reference):
        raise ValueError('reference must contain three finite coordinates')
    rows = [[0.0] * len(thrusters) for _ in range(6)]
    for j, (_name, pos, axis) in enumerate(thrusters):
        if (len(pos) != 3 or len(axis) != 3
                or not all(math.isfinite(v) for v in (*pos, *axis))):
            raise ValueError('thruster position and axis must have three finite entries')
        n = math.hypot(*axis)
        if n == 0.0:
            raise ValueError('thruster axis must be nonzero')
        unit = tuple(c / n for c in axis)
        moment = _cross(tuple(p - c for p, c in zip(pos, reference)), unit)
        for i in range(3):
            rows[i][j] = unit[i]
            rows[i + 3][j] = moment[i]
    return tuple(tuple(r) for r in rows)


B = build_b()


def unactuated_axes(b=B) -> Tuple[str, ...]:
    """Which wrench axes this geometry cannot produce, at all."""
    return tuple(AXES[i] for i in range(6)
                 if max((abs(v) for v in b[i]), default=0.0) <= _UNACTUATED_TOL)


UNACTUATED = unactuated_axes()


# ── who wins when the thrusters run out ─────────────────────────────────────
#
# One law, two vocabularies. The ORDER is `allocation.HORIZONTAL_PRIORITY`
# and `allocation.VERTICAL_PRIORITY` -- yaw before lateral before forward, and
# attitude before throttle -- renamed into this module's axes. It is restated
# rather than imported because `tools/bench/control_bench` loads this file without
# the package (importing `mongla_control` pulls in ROS), and
# `test_geometric_allocation.py` fails the moment the two disagree.
#
# Why yaw first is written beside the board's table: heading error points the
# tool at the wrong place; a slightly slow approach does not.
BOARD_AXIS = {'yaw': 'yaw', 'sway': 'lateral', 'surge': 'forward',
              'roll': 'roll', 'pitch': 'pitch', 'heave': 'throttle'}
HORIZONTAL_PRIORITY: Tuple[str, ...] = ('yaw', 'sway', 'surge')
VERTICAL_PRIORITY: Tuple[str, ...] = ('roll', 'pitch', 'heave')


def priority_order(unactuated: Sequence[str] = UNACTUATED) -> Tuple[str, ...]:
    """The order axes are granted authority in, for one geometry.

    An unactuated axis is dropped BEFORE ranking (issue #9): with the roll pair
    dead, roll heads the vertical ladder, and leaving it there would make it a
    rank nothing can fill. The two ladders are then interleaved by rank -- yaw and
    pitch, then sway and heave, then surge -- because they share thrusters
    wherever the geometry couples them (the axial unit's offset puts surge into
    pitch), and running one ladder to completion first would let ITS last axis
    outrank the other's first.
    """
    ladders = [[a for a in ladder if a not in unactuated]
               for ladder in (HORIZONTAL_PRIORITY, VERTICAL_PRIORITY)]
    order = []
    for rank in range(max(len(l) for l in ladders)):
        order += [l[rank] for l in ladders if rank < len(l)]
    return tuple(order)


@dataclass(frozen=True)
class Allocation:
    """What the allocator decided, and what it could not do.

    `residual` is the part of the request the geometry cannot produce. It is
    reported rather than hidden because an unachievable component is exactly
    what a controller must know: integrating against it is windup with no
    actuator behind it.
    """
    thrusts: Tuple[float, ...]
    achieved: Tuple[float, ...]
    residual: Tuple[float, ...]
    scale: float                       # 1.0 = nothing was scaled back
    refused: Tuple[str, ...]           # axes asked for that cannot be produced
    disabled: Tuple[str, ...]
    clamped: Tuple[str, ...] = ()      # thrusters pinned at a limit
    rank: int = 0
    span_residual: Tuple[float, ...] = ()  # unachievable before output limits
    thruster_names: Tuple[str, ...] | None = None

    @property
    def saturated(self) -> bool:
        return self.scale < 1.0 or bool(self.clamped)

    @property
    def names(self) -> Tuple[str, ...]:
        return (self.thruster_names if self.thruster_names is not None
                else tuple(t[0] for t in THRUSTERS))


class GeometricAllocator:
    """Least-squares allocation over the measured geometry.

    A dead thruster is a LIMIT, not a rewrite: `disable('lateral_a')` removes
    its column and the remaining six re-solve. A +-1 mixer cannot express that
    at all, which is the single strongest argument in the literature for
    allocating over geometry.
    """

    def __init__(self, thrusters=THRUSTERS, disabled: Sequence[str] = (), *,
                 rcond: float = 1e-10, characteristic_length_m: float = 1.0):
        if not math.isfinite(rcond) or not 0.0 < rcond < 1.0:
            raise ValueError('rcond must be finite and between zero and one')
        if not math.isfinite(characteristic_length_m) or characteristic_length_m <= 0:
            raise ValueError('characteristic_length_m must be finite and positive')
        self._thrusters = tuple(thrusters)
        names = [t[0] for t in self._thrusters]
        if len(names) != len(set(names)):
            raise ValueError('thruster names must be unique')
        self._disabled = tuple(disabled)
        self._rcond = rcond
        self._row_scale = (1.0,) * 3 + (1.0 / characteristic_length_m,) * 3
        self._rebuild()

    # ---- configuration --------------------------------------------------- #

    def _rebuild(self) -> None:
        names = [t[0] for t in self._thrusters]
        for d in self._disabled:
            if d not in names:
                raise KeyError(f'no thruster named {d!r}; have {names}')
        self._live = tuple(i for i, t in enumerate(self._thrusters)
                           if t[0] not in self._disabled)
        live = [self._thrusters[i] for i in self._live]
        self._b = build_b(live) if live else tuple(() for _ in range(6))
        self._unactuated = unactuated_axes(self._b)
        # Factorization is configuration work, never repeated per demand.
        # rcond is a numerical cutoff, not a measured authority threshold.
        import numpy as np
        a = np.asarray(self._b, dtype=float) * np.asarray(self._row_scale)[:, None]
        left, values, right = np.linalg.svd(a, full_matrices=True)
        cutoff = self._rcond * values[0] if len(values) else 0.0
        self._rank = int(np.count_nonzero(values > cutoff))
        self._singular_values = tuple(float(v) for v in values)
        rank = self._rank
        pinv = ((right[:rank].T / values[:rank]) @ left[:, :rank].T
                if rank else np.zeros((len(live), 6)))
        self._pinv = tuple(tuple(float(v) for v in row) for row in
                           pinv * np.asarray(self._row_scale)[None, :])
        self._nullity = len(live) - rank
        # One-direction interval allocation covers final7 and its failure masks.
        # Higher nullities retain a conservative minimum-norm allocation.
        self._null = tuple(float(v) for v in right[rank]) if self._nullity == 1 else ()

    def disable(self, *names: str) -> 'GeometricAllocator':
        """Mark thrusters dead. Returns self so it reads as one statement."""
        known = {t[0] for t in self._thrusters}
        if any(name not in known for name in names):
            raise KeyError('unknown thruster in failure mask')
        self._disabled = tuple(dict.fromkeys(self._disabled + names))
        self._rebuild()
        return self

    def enable_all(self) -> 'GeometricAllocator':
        self._disabled = ()
        self._rebuild()
        return self

    @property
    def b(self):
        return self._b

    @property
    def unactuated(self) -> Tuple[str, ...]:
        """Axes this geometry cannot produce IN ITS CURRENT STATE -- so killing
        a thruster can add to this list, which is the point of reporting it."""
        return self._unactuated

    @property
    def rank(self) -> int:
        """Rank of the live, explicitly row-scaled wrench matrix."""
        return self._rank

    @property
    def singular_values(self) -> Tuple[float, ...]:
        return self._singular_values

    @property
    def nullity(self) -> int:
        return self._nullity

    # ---- the allocation -------------------------------------------------- #

    def _least_squares(self, want):
        """Minimum-norm solve in the configured wrench-row metric."""
        return [sum(row[k] * want[k] for k in range(6)) for row in self._pinv]

    def _fit(self, current, direction, maximum, limit):
        """Largest bounded increment, preserving the already allocated wrench.

        With one null direction z, a candidate is current + step*direction
        + t*z. Each motor supplies linear bounds on t. Requiring every lower
        bound <= every upper bound eliminates t and gives scalar bounds on
        step. There is no iterative optimizer or fresh factorization here.
        """
        step = maximum
        if not self._null:
            for old, change in zip(current, direction):
                if abs(change) > 1e-12:
                    stop = limit if change > 0 else -limit
                    step = min(step, (stop - old) / change)
            step = max(0.0, step)
            return step, [old + step * change for old, change in zip(current, direction)]
        lower, upper = [], []
        for old, change, z in zip(current, direction, self._null):
            if abs(z) <= 1e-12:
                if abs(change) > 1e-12:
                    stop = limit if change > 0 else -limit
                    step = min(step, (stop - old) / change)
                continue
            lo, hi = (-limit - old) / z, (limit - old) / z
            lower.append((min(lo, hi), -change / z))
            upper.append((max(lo, hi), -change / z))
        for lo, slope_lo in lower:
            for hi, slope_hi in upper:
                coefficient = slope_lo - slope_hi
                if coefficient > 1e-12:
                    step = min(step, (hi - lo) / coefficient)
        step = max(0.0, min(maximum, step))
        low = max(lo + slope * step for lo, slope in lower)
        high = min(hi + slope * step for hi, slope in upper)
        offset = min(max(0.0, low), high)
        return step, [old + step * change + offset * z
                      for old, change, z in zip(current, direction, self._null)]

    def allocate(self, *, sway=0.0, surge=0.0, heave=0.0,
                 pitch=0.0, roll=0.0, yaw=0.0,
                 limit: float = 1.0, prioritise: bool = True) -> Allocation:
        """Solve for thruster outputs producing the requested wrench.

        An unactuated axis is refused, not silently dropped. Asking for roll
        with the roll pair dead is not a small request -- it is an impossible
        one, and a caller that cannot tell the difference will integrate
        against it forever.

        On saturation the axes are granted authority in `priority_order` --
        yaw first -- so the axis that comes up short is the one the stack
        ranked last, and `residual` says by how much. `prioritise=False` scales
        the whole solution uniformly instead, keeping the wrench's direction
        and losing magnitude on every axis alike; it is kept as the baseline
        the priority fit is measured against.
        """
        asked = {'sway': sway, 'surge': surge, 'heave': heave,
                 'pitch': pitch, 'roll': roll, 'yaw': yaw}
        want = [asked[a] for a in AXES]
        if not all(math.isfinite(v) for v in want):
            raise ValueError('wrench must be finite')
        if not math.isfinite(limit) or not 0.0 <= limit <= 1.0:
            raise ValueError('limit must be finite and between zero and one')

        refused = tuple(AXES[i] for i in range(6)
                        if AXES[i] in self._unactuated and abs(want[i]) > 1e-9)

        n = len(self._live)
        names = tuple(t[0] for t in self._thrusters)
        if n == 0:
            zeros = (0.0,) * 6
            return Allocation((0.0,) * len(self._thrusters), zeros, tuple(want),
                              1.0, refused, self._disabled, rank=0,
                              span_residual=tuple(want), thruster_names=names)

        u = self._least_squares(want)
        span_residual = tuple(want[i] - sum(self._b[i][j] * u[j] for j in range(n))
                              for i in range(6))

        scale = 1.0

        if max((abs(v) for v in u), default=0.0) > limit:
            step, bounded = self._fit([0.0] * n, u, 1.0, limit)
            if step >= 1.0 - 1e-12:
                u = bounded
            elif prioritise:
                u = self._prioritise(want, limit)
            else:
                # Uniform scale: keeps the wrench's DIRECTION and loses its
                # magnitude on every axis alike.
                scale, u = step, bounded

        # Remove only roundoff overshoot. Recompute achieved/residual below
        # from the exact bounded outputs actually returned to the caller.
        if not all(math.isfinite(v) and abs(v) <= limit + 1e-8 for v in u):
            raise ArithmeticError('allocation violated finite output bounds')
        u = [max(-limit, min(limit, v)) for v in u]

        full = [0.0] * len(self._thrusters)
        for slot, idx in enumerate(self._live):
            full[idx] = u[slot]

        achieved = tuple(sum(self._b[i][j] * u[j] for j in range(n))
                         for i in range(6))
        residual = tuple(want[i] - achieved[i] for i in range(6))
        clamped = tuple(self._thrusters[self._live[s]][0] for s in range(n)
                        if abs(u[s]) >= limit - 1e-9)
        return Allocation(tuple(full), achieved, residual, scale, refused,
                          self._disabled, clamped, self._rank, span_residual, names)

    # ---- priority ------------------------------------------------------ #

    def _prioritise(self, want, limit):
        """Grant each axis the most it can have, in `priority_order`.

        Why not least squares over the saturated set (issue #44). The first
        version pinned the thrusters that ran out and re-solved the rest for
        minimum TOTAL error. Total error over these rows adds a force-like
        residual (fraction of one thruster) to a moment-like one (fraction x
        metres), so with a 0.175 m yaw arm a unit of yaw error cost 1/33 of a
        unit of sway error -- and the solver kept sway and dropped heading:
        sway 1.9 + yaw 0.2 delivered 11 % of the yaw, worse than the uniform
        scale it was written to beat. There is no weighting that is "right" in
        mixed units; there is only an ORDER, and the order is a control
        decision already made in `allocation.py`.

        Where the live thrusters exactly span the actuated rows (five, with
        the roll pair dead) the system is square. For one redundant direction
        (all seven: the four verticals span three rows), each grant also uses the
        available nullspace interval. Higher nullity remains conservative.
        On rank loss the projected axis directions may couple: this is not
        a general lexicographic optimizer or a physical authority certificate.

        The solve is linear, so each axis's own thruster vector is fixed and
        granting it a fraction `lam` of its request, with any nullspace shift,
        imposes bounds on every thruster: the largest `lam` in [0, 1] keeping all of them inside the
        limit, with what higher axes were granted already in place. That is the
        same sequential fit `allocation._fit_group` does on the board's mixer.
        """
        n = len(self._live)
        u = [0.0] * n
        order = [AXES.index(a) for a in priority_order(self._unactuated)
                 if abs(want[AXES.index(a)]) > 1e-12]
        dirs = {}
        for k in order:
            single = [0.0] * 6
            single[k] = want[k]
            dirs[k] = self._least_squares(single)
        granted = {k: 0.0 for k in order}

        # More than one pass, and why. Where the geometry couples axes, a
        # LOWER axis can move a thruster AWAY from its stop: any off-axis
        # thruster's moment compensation, or the cross-terms a dead tunnel
        # leaves behind, can pull a pinned pair inward after a higher axis
        # pinned it. One pass would leave that room unspent and short the
        # higher axis while its thrusters had it.
        # Each pass only ADDS to a grant, highest rank first, so a later pass
        # can never take from an axis what an earlier one gave. The passes run
        # until nothing moves. A cap of one pass per axis was enough while no
        # thruster served two attitude axes; the roll pods sit 1-2 mm off the
        # pitch plane, so pitch and heave nudge them off the stop roll pinned
        # them at, by less each pass. Seven passes left them 0.2 % short with
        # no thruster clamped. The cap only bounds the worst case.
        for _ in range(_MAX_PASSES):
            moved = False
            for k in order:
                du = dirs[k]
                lam, candidate = self._fit(u, du, 1.0 - granted[k], limit)
                if lam > 1e-12:
                    granted[k] += lam
                    u = candidate
                    moved = True
            if not moved:
                break
        return u
