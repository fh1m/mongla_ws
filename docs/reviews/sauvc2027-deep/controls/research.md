# DFKI underwater INDI / INDI-QP: primary-source review and transfer limits

Retrieved and inspected 30 November 2026 UTC. This document separates publication evidence, author software, Mongla observations and proposed engineering work. It accompanies [the controls report](README.md); it does not nominate an untested control law for the coming water session.

## 1. Exact publications and accessible evidence

### IROS 2024: underwater INDI

**Tom Slawik, Shubham Vyas, Leif Christensen and Frank Kirchner, “Attitude Control of the Hydrobatic Intervention AUV Cuttlefish using Incremental Nonlinear Dynamic Inversion,” IROS 2024, pp. 781–786. DOI: [10.1109/IROS58592.2024.10802674](https://doi.org/10.1109/IROS58592.2024.10802674).** The [DFKI full paper](https://www.dfki.de/fileadmin/user_upload/import/15045_20240704_root.pdf) was read.

The experiment used a 1,200 kg, eight-thruster Cuttlefish for repeated 90° pitch transitions and an upright hold in DFKI's basin. Comparators were linear- and quadratic-drag feedback linearization, not Mongla's PID. Its sensor suite included a fibre-optic INS and DVL. Control ran at 100 Hz; the paper specifies matched 4 Hz first-order filtering and actuator feedback reconstructed from RPM. The measured thruster time constant was 0.672 s. The authors report better upright regulation and note that sensor quality affects the comparison. Actuator-failure tolerance was future work in this paper.

**Transfer implication:** this supports a carefully instrumented Mongla experiment, not a claim that consumer IMU reports and unsigned ESC telemetry inherit that performance. The paper's vehicle gains, force limits, actuator time constant and sensor accuracies are not Mongla calibration values.

### RA-L 2026: underwater INDI-QP

**Tom Vincent Slawik, Shubham Vyas, Bilal Wehbe, Leif Christensen and Frank Kirchner, “Prioritized Motion Control Robust to Actuator Failure for Hovering-Type AUVs Using INDI-QP,” IEEE Robotics and Automation Letters 11(9), pp. 10481–10488. DOI: [10.1109/LRA.2026.3711829](https://doi.org/10.1109/LRA.2026.3711829).** The [DFKI publication entry](https://robotik.dfki-bremen.de/de/forschung/publikationen/17697) and current author software were inspected. DFKI's metadata lists July; the journal issue and author citation list September. These are not contradictory evidence of a different paper.

The primary abstract describes a 360° inspection on eight-thruster Cuttlefish, prioritizing sensor pointing under failures at the cost of position tracking. A parallel thruster model supplies passive fault tolerance without RPM measurements. The [author project page](https://dfki-ric-underactuated-lab.github.io/auv_control_indi/) also advertises simulations over failure combinations and a two-functional-thruster case.

**Evidence boundary:** the complete RA-L PDF and detailed experiment tables were not retrieved. The DOI page exposed no full text; the author-posted short preprint link was inaccessible. We therefore do not claim that a physical vehicle completed every advertised failure combination, that all cases used two functioning thrusters, or that a particular error bound or disturbance limit was demonstrated. The abstract and current code establish the algorithm family and study scope; they do not verify each experiment. This limitation belongs in any public summary of the research.

## 2. Author software inspected at an exact commit

Repository: [dfki-ric-underactuated-lab/auv_control_indi](https://github.com/dfki-ric-underactuated-lab/auv_control_indi), pinned to [`70d5e1e89359bdfd97fa63dec9294d5add189267`](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/tree/70d5e1e89359bdfd97fa63dec9294d5add189267). The repository is BSD-3-Clause; no author implementation is copied into Mongla's runtime by this submission. It is Python/Drake research software. This inspected head is not asserted to be the exact archived binary used in either paper.

| Exact source | Observed implementation | Consequence for a Mongla design |
|---|---|---|
| [indi_twist_controller.py](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/uwdrake/controllers/indi_twist_controller.py) | Converts filtered RPM/model RPM into an operating wrench. Either adds a mass-matrix acceleration correction or calls incremental QP allocation. | An operating-point estimate and correct acceleration/effectiveness units remain necessary. “Model free” would misdescribe this controller. |
| [qp_control_allocation.py](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/uwdrake/controllers/qp_control_allocation.py) | Incremental variable has bounds `[-thrust_limit-u0,+thrust_limit-u0]`; finite `W_x`, `W_u`, `gamma` form a weighted objective. Solver is OSQP through CVXPY, with relative tolerance 0.025 and warm starting. Incremental failure catches `SolverError` and holds the last successful command. | These are final-thrust magnitude bounds. They are not explicit per-second slew or reversal constraints. Finite weights are not strict hierarchy. Holding output needs Mongla's own health/deadline/authority supervisor. |
| [propulsion_model.py](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/uwdrake/physics/propulsion_model.py) | Uses `k*n*abs(n)` and `numpy.linalg.pinv`; rotor dynamics are first-order and acceleration-limited. Loader reads a common coefficient and maximum RPM; optional positive/negative force-limit arrays in model YAML are not consumed there. | Measure Mongla's directional maps. Do not treat a YAML field as an enforced constraint without tracing its consumer. Physical rate limiting in the simulated plant is distinct from a QP command constraint. |
| [orbit_simulation.py](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/uwdrake/systems/orbit_simulation.py) | Actual and parallel modeled thruster systems receive commands through different paths; an explicit delay precedes the simulated actual thrusters. State, acceleration and RPM paths have filters. Fault scheduler operates on the simulated actual thrusters. | This is a particular passive-fault architecture. It is not an instruction to discard available health telemetry, or proof that any delay/model mismatch is harmless. |
| [discrete_filter.py](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/uwdrake/systems/discrete_filter.py) and [orbit_indi.yml](https://github.com/dfki-ric-underactuated-lab/auv_control_indi/blob/70d5e1e89359bdfd97fa63dec9294d5add189267/configs/orbit_indi.yml) | Current orbit demo uses a discrete Bessel filter, default 10 Hz cutoff, 5 ms simulation step and an enabled parallel model. | Current demo settings differ from the 2024 experiment's reported filtering. Keep experiment and software-version provenance separate. |

The QP's direct allocation path and incremental path have different status/error handling; neither is a drop-in flight-safety boundary. This is an integration limitation observed in the research code, not a claim of a reported experiment failing.

The project page's phrase about actuator-rate limits should be qualified in our submission: **rate-limited rotor dynamics exist in the propulsion model; the inspected incremental QP itself only constrains final thrust magnitude.** A new Mongla implementation must explicitly state which of its limits are commanded, modeled, measured and enforced by the ESC.

## 3. Why QR/SVD and a constrained solve address different problems

The [SciPy LAPACK least-squares API](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.lstsq.html) exposes SVD (`gelsd`) and rank-revealing orthogonal (`gelsy`) drivers with an explicit rank cutoff. That is useful for redundant and deficient geometry without forming an inverse. The [bounded least-squares API](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.lsq_linear.html) solves the convex box-constrained problem used by this submission's offline candidate.

Our independent mathematical diagnosis is that normal-equation formation squares the singular-value condition ratio. Changing `BᵀB` into `BBᵀ` repairs the shape assumption only for a full-row-rank matrix. It does not supply missing authority after rank loss. Conversely, the unconstrained pseudoinverse may exceed a station bound while a nullspace-shifted solution is feasible. The final-CAD experiments in [results/study.json](results/study.json) demonstrate both distinctions.

Rank diagnosis should run against the **effective** configuration, using a versioned map and explicit uncertainty. An allocator should report rank, singular margins, achievable projection, bounds and residuals. A runtime failure need not be hidden in a binary `degenerate` flag. The native PR #84 result is worth retaining because this particular nominal hull has one useful redundancy direction; replacing it with a heavier optimizer before measuring a need is not justified by these tests.

For a more general constrained backend, compare objectives fairly. PR #84's uniform-direction optimum is compared to an LP enforcing the same direction. Bounded LS minimizes a declared weighted error and may choose another direction. A weighted QP cannot be advertised as superior by comparing it to a differently prioritized controller without declaring the task and score first.

OSQP has explicit infeasible, inaccurate, maximum-iteration, deadline and error statuses in its [primary documentation](https://osqp.org/docs/interfaces/status_values.html). A production consumer must assess those statuses together with the actual returned constraint residuals and age. Merely receiving a vector, or a warm-started previous solution, is not enough.

## 4. Identification, synchronization and fair comparison

[Fossen's marine craft model](https://www.fossen.biz/html/marineCraftModel.html) distinguishes rigid and added mass, Coriolis, damping and restoring terms. Its [handbook repository](https://github.com/cybergalactic/FossenHandbook) is a useful derivation/reference source; it does not supply Mongla's coefficients. The final vehicle requires measured mass distribution, trim and a consistent origin before any physical inertia matrix is accepted.

The proposed identification order is:

1. Verify geometry, frame rotation, channel identity and physical command sign.
2. Characterize each actual thrust chain in water, with force measurement and timestamped command/RPM/current data, including reversal and failure states.
3. Characterize IMU reporting/noise/delay and the actuator-estimate delay separately; align the operating point and acceleration before fitting effectiveness.
4. Fit an appropriate local acceleration map or physically constrained inertia/effectiveness model. Use independent validation inputs and inspect regression rank/uncertainty. Closed-loop correlation and insufficient excitation can bias a fit; a low training residual is not a validation result.
5. Run PID and INDI in matched experiments: same outer references, force bounds, sensor pipeline, actuator model, disturbance scenario and scoring criteria. Separate nominal tracking, disturbance rejection, noise sensitivity, reversal, rank loss and timing failure.

Current host main passes physical inertia into a normalized torque increment; the exact-source check amplifies the unsaturated represented torque by the declared demand-to-torque scale. Recovered PR #508 gives unit-consistent results at scales 5, 20 and 50 in the synthetic dimensional check. Those are comparison fixtures, not motor calibration data. Existing #469/#470 own the corrections; their historical controller ranking must stay withdrawn until a fair, measured comparison replaces it.

The existing architecture should be retained during research: controller experiments behind the board's established authority and mission-result contract, shadow logging first, validated fallback, and no direct vision-to-ESC shortcut. The safer near-term engineering gain demonstrated here is correct allocation and truthful authority reporting. Whether INDI wins on the completed hardware remains an empirical question.

## Source-access limitations

The accessible 2024 full paper, 2026 DFKI metadata/abstract, current project page and pinned author code were inspected. The 2026 full article, raw experiment logs and any exact experimental deployment branch were not obtained. No independent replay of reported DFKI performance was performed. No publication's measured vehicle constants were reused as Mongla constants. The source manifest identifies inspected local files and hashes so another agent can continue without treating a summary as evidence.
