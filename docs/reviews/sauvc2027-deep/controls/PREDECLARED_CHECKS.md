# Checks declared before numerical runs

The fixture is the final seven-thruster CAD matrix at a construction datum, with arbitrary CAD-positive force signs. Unit actuator bounds are a mathematical normalization, not measured N, DShot or RPM limits. No mass, drag or actuator dynamics are inferred.

1. The unchanged host implementation must be exercised: its five-thruster control accepts a small reachable request; its final seven-column input reports `degenerate`.
2. SVD and rank-revealing QR must agree on the reachable projection within 1e-10 for this well-scaled fixture. Expected nominal rank 6; single-loss ranks [5,6,6,5,5,6,6]. Disabled columns command zero. The least-squares residual must be orthogonal to every retained column in the declared scaled metric.
3. Rank loss with every wrench row nonzero must be detected. A zero-row test alone must not pass as a rank test.
4. For every feasible target generated as B*u with |u|<=1, a bounded candidate must reproduce the wrench within 1e-8; minimum-norm plus uniform scale is allowed to lose a feasible target and that loss must be measured.
5. The constrained candidate must enforce asymmetric bounds, per-step rate limits, equal fixed bounds and a disabled mask; all returned values must be finite. Nonfinite/inconsistent input must raise a visible refusal. Verify KKT signs independently for box least-squares.
6. Board PR #39/#84 must be run from their actual C++ source with a geometry-only native fixture. No test fixture registers a flight frame, channels or physical command sign. Compare uniform saturation against an independent linear-program optimum; do not compare unlike objectives as if they should agree.
7. A synthetic near-dependent matrix must demonstrate that rank depends on an explicit relative tolerance, and that normal equations square the condition number. It is a numerical stress fixture, not Mongla geometry.
8. A simple synthetic timing identity must show why equal filters do not repair unequal acquisition delays. It must not be reported as closed-loop vehicle stability.
9. An independent one-step INDI dimensional check must distinguish the current-main units error from recovered PR #508, preserving #469/#470 ownership.

No physical performance ranking of PID versus INDI follows from these checks. No firmware binary, 500 Hz deadline, vehicle or hardware is exercised.
