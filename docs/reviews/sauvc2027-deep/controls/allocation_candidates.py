"""Offline allocation references; no runtime, ROS, serial or hardware integration.

`B` maps per-station signed reference force fractions to a construction-datum
wrench. Row scaling is explicit because force and moment are different units.
The solvers do not manufacture force calibration, body signs, or health states.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.linalg import lstsq
from scipy.optimize import linprog, lsq_linear


DATA = Path(__file__).resolve().parent / "data" / "final7_geometry.json"
ROW_SCALE = np.array([1., 1., 1., 4., 4., 4.])  # characteristic length = 0.25 m
RCOND = 1e-10  # numerical comparison threshold, not a hardware rank threshold


def geometry(path=DATA):
    document = json.loads(Path(path).read_text())
    b = np.array([t["allocation_column"] for t in document["thrusters"]]).T
    return document, b


def _array(value, shape, name):
    x = np.asarray(value, dtype=float)
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return x


def _problem(b, want, scale):
    b = np.asarray(b, dtype=float)
    if b.ndim != 2 or b.shape[0] != 6 or not np.isfinite(b).all():
        raise ValueError("B must be a finite 6 by N matrix")
    want = _array(want, (6,), "want")
    scale = _array(scale, (6,), "row scale")
    if np.any(scale <= 0):
        raise ValueError("row scales must be positive")
    return b, want, scale


def rank_projection(b, want, scale=ROW_SCALE, rcond=RCOND, driver="gelsd"):
    """Minimum norm LS and reachable projection in the scaled wrench metric.

    GELSD uses SVD; GELSY uses rank-revealing complete orthogonal factorization.
    The same explicit tolerance is used for the diagnostics. The returned rank
    is the solve driver's own estimate; singular values are independently given.
    """
    b, want, scale = _problem(b, want, scale)
    if not np.isfinite(rcond) or rcond <= 0:
        raise ValueError("rcond must be finite and positive")
    a, y = scale[:, None] * b, scale * want
    if b.shape[1] == 0:
        return {"u": np.zeros(0), "achieved": np.zeros(6), "residual": want.copy(),
                "rank": 0, "singular_values": np.zeros(0), "threshold": 0.}
    u, _, rank, _ = lstsq(a, y, cond=rcond, lapack_driver=driver)
    singular = np.linalg.svd(a, compute_uv=False)
    return {"u": u, "achieved": b @ u, "residual": want - b @ u,
            "rank": int(rank), "singular_values": singular,
            "threshold": float(rcond * singular[0])}


def uniform_scaled(b, want, scale=ROW_SCALE, driver="gelsd"):
    """Reference baseline: minimum-norm output followed by uniform scale-down."""
    result = rank_projection(b, want, scale, driver=driver)
    peak = max(1., np.max(np.abs(result["u"]), initial=0.))
    u = result["u"] / peak
    return {**result, "u": u, "achieved": b @ u,
            "residual": want - b @ u, "scale": 1. / peak}


def bounded_ls(b, want, lower, upper, scale=ROW_SCALE):
    """Convex box-constrained LS reference, including fixed/failed stations.

    This is equivalent to a convex QP with Hessian A.T@A, but BVLS solves the
    least-squares subproblems directly. It never inverts normal equations.
    It is weighted error minimization, not strict lexicographic priority.
    """
    b, want, scale = _problem(b, want, scale)
    n = b.shape[1]
    lower, upper = _array(lower, (n,), "lower"), _array(upper, (n,), "upper")
    if np.any(lower > upper):
        raise ValueError("inconsistent station bounds")
    fixed = lower == upper
    free = ~fixed
    u = lower.copy()
    a = scale[:, None] * b
    target = scale * want - a[:, fixed] @ u[fixed]
    if np.any(free):
        result = lsq_linear(a[:, free], target, bounds=(lower[free], upper[free]),
                            method="bvls", tol=1e-12, max_iter=200)
        if not result.success or not np.isfinite(result.x).all():
            raise RuntimeError(f"allocation refused: {result.message}")
        u[free] = result.x
        iterations = int(result.nit)
    else:
        iterations = 0
    if np.any(u < lower - 1e-10) or np.any(u > upper + 1e-10):
        raise RuntimeError("allocation refused: solver violated a station bound")
    residual = want - b @ u
    gradient = a.T @ (a @ u - scale * want)
    # Independent KKT test: at a lower bound gradient >= 0, at upper <= 0.
    violations = []
    for i in np.flatnonzero(free):
        if u[i] <= lower[i] + 1e-9:
            violations.append(max(0., -gradient[i]))
        elif u[i] >= upper[i] - 1e-9:
            violations.append(max(0., gradient[i]))
        else:
            violations.append(abs(gradient[i]))
    return {"u": u, "achieved": b @ u, "residual": residual,
            "scaled_error": float(np.linalg.norm(scale * residual)),
            "kkt_violation": float(max(violations, default=0.)),
            "iterations": iterations}


def command_bounds(lower, upper, previous, rate_down, rate_up, dt, failed=()):
    """Intersect absolute and command slew bounds, then enforce failed=zero.

    The rates are declared normalized fractions per second in offline tests.
    Zero command on a failed station is a command policy; residual rotor thrust
    requires a separately measured actuator model. Failure overrides the slew.
    """
    previous = np.asarray(previous, dtype=float)
    if previous.ndim != 1:
        raise ValueError("previous must be a vector")
    shape = previous.shape
    previous = _array(previous, shape, "previous")
    lower, upper = _array(lower, shape, "lower"), _array(upper, shape, "upper")
    down, up = _array(rate_down, shape, "rate_down"), _array(rate_up, shape, "rate_up")
    if np.any(lower > upper):
        raise ValueError("inconsistent absolute station bounds")
    if not np.isfinite(dt) or dt <= 0 or np.any(down < 0) or np.any(up < 0):
        raise ValueError("positive finite dt and nonnegative finite rates required")
    lo, hi = np.maximum(lower, previous - down * dt), np.minimum(upper, previous + up * dt)
    for index in failed:
        if index < 0 or index >= len(previous):
            raise ValueError("invalid failed index")
        lo[index] = hi[index] = 0.
    if np.any(lo > hi):
        raise ValueError("absolute and slew limits have no common command")
    return lo, hi


def max_direction_scale(b, want):
    """Independent LP oracle: max s with B*u=s*want, |u|<=1, 0<=s<=1."""
    b, want, _ = _problem(b, want, ROW_SCALE)
    n = b.shape[1]
    result = linprog(np.r_[np.zeros(n), -1.], A_eq=np.c_[b, -want],
                     b_eq=np.zeros(6), bounds=[(-1., 1.)] * n + [(0., 1.)],
                     method="highs", options={"primal_feasibility_tolerance": 1e-9,
                                              "dual_feasibility_tolerance": 1e-9})
    if not result.success:
        raise RuntimeError(result.message)
    if (np.max(np.abs(result.x[:-1]), initial=0.) > 1. + 1e-8 or
            np.linalg.norm(ROW_SCALE * (b @ result.x[:-1] - result.x[-1] * want)) > 1e-8):
        raise RuntimeError("LP reference failed an independent primal-feasibility check")
    return {"u": result.x[:-1], "scale": float(result.x[-1])}
