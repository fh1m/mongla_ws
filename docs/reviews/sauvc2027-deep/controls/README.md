# Final Mongla: rank-aware allocation and an evidence-gated INDI programme

**Target: SAUVC 2027. Readiness priority: the coming water test.** This continuation was performed on 30 November 2026 UTC; the enclosing `audit_deep_20261201` name is the submission identifier. The final seven-thruster geometry supersedes the five-thruster design in current host code and the eight-thruster legacy mixer. Nothing here flashes hardware or enables a new control law.

## Decisions supported by this review

1. **Finish the geometry allocator before trialling INDI.** The host still rejects the final, rank-six 6×7 matrix. A rank-revealing QR/SVD diagnostic and solve is appropriate; simply changing from `BᵀB` to `BBᵀ` does not handle rank loss. Retain [Mongla #495](https://github.com/fh1m/mongla_ws/issues/495), [board PR #39](https://github.com/Compasless/srot-control-board/pull/39), [PR #84](https://github.com/Compasless/srot-control-board/pull/84) and [board #82](https://github.com/Compasless/srot-control-board/issues/82) as owners.
2. **Preserve and extend PR #84's demonstrated improvement.** On the actual final CAD, its one-dimensional nullspace redistribution matched an independent linear-program optimum across 729 signed demand combinations to within `8.0e-8` of uniform command scale. PR #39 unnecessarily sacrificed up to `0.166879` of scale on the same objective. This is native arithmetic evidence, not an MCU timing or water result.
3. **Treat final-thrust constraints as part of allocation.** The candidate reference solves a bounded least-squares problem, including asymmetry, failed stations and explicit command increments. QR/SVD alone does not enforce these constraints, and finite priority weights do not provide strict priority guarantees.
4. **Keep the existing mission language and one board owner.** Controller selection and allocator health belong behind Hengla's existing motion contract. A mission should continue to request a turn, approach or measured translation; it should receive a truthful refusal or partial result when authority is lost. Introducing INDI must not create a second direct-thruster path from Kutum.
5. **INDI is a research candidate with concrete prerequisites.** The DFKI results justify investigation; they do not establish that Mongla's present sensors, ESCs or custom thrusters meet the required timing, effectiveness or reversal conditions. The original host verdict against INDI had unit errors. PR #508 already corrects those errors and withdraws that verdict; this audit confirms the correction without inventing a new winner.

Primary research and exact author-code findings are in [research.md](research.md). Machine-readable source identities are in [source_manifest.json](source_manifest.json). Reproduction commands are below.

![Final CAD rank, independent allocation comparison, and constrained redistribution](results/allocation_comparison.png)

## 1. What was actually examined

| Evidence | Pinned input | Finding and boundary |
|---|---|---|
| Host main | `b112893ee5ae35587038a8e892e27bb26b6c735c` | Read and executed `geometric_allocation.py` and the bench `IndiRate`; traced board-mirroring allocation, bench units and deferred status. The geometric solver and INDI candidate are not a deployed seven-thruster controller. |
| Recovered host PR #508 | `c4cbaedd6c83fc40a18930dd1d037e498afb4bef` | Verified explicit torque normalization and the withdrawal of obsolete comparative assertions. No new full simulation verdict is asserted. |
| Hengla main | `db3004740a2a509f9cf39f7a74219f4a6fff8eae` | Read mixer, PID, attitude/control dispatch, sensor publication and relevant existing safety findings. Production control remains the PID cascade and legacy eight-output mixer. |
| Board PR #39 | `7b445a011722534b7144a7f8731b8f2be2f224ee` | Executed unchanged allocator C++ with a native geometry provider; reviewed frame selection and failure handling. |
| Board PR #84 | `18225f6d9c0164c4137ee4a1a754055162b4985a` | Same source-level execution; examined the one-null-direction saturation algorithm and added a small native CAD regression patch. |
| Final STEP-derived matrix | STEP SHA-256 `8ca3353b13bc8c8e222f825bc54e07870ecb40ce0f708237940b1337530275b0` | Reused the prior exact-solid audit's action lines. No new CAD material, CG, inertia, thrust or displacement claim is made. |
| DFKI author software | `70d5e1e89359bdfd97fa63dec9294d5add189267` | Read controller, QP, propulsion, filtering and orbit wiring/configuration. The Drake simulation and its real-hardware experiments were not run here. |

The source STEP has two propeller/duct alignment findings already owned by [#507](https://github.com/fh1m/mongla_ws/issues/507). A physical or CAD correction can change an action line and therefore this matrix. The matrix must be regenerated and versioned after correction. This analysis does not approve the affected assembly for powered testing.

## 2. Geometry, coordinates and achievable authority

The fixture uses the **original right-handed CAD XYZ**, with moments about the midpoint datum documented in [data/final7_geometry.json](data/final7_geometry.json). That datum is not a measured centre of gravity or centre of buoyancy. Positive force directions are the arbitrary positive CAD axes, not verified motor-command polarities. The original STEP's long axis is CAD Z. The old host/PR frame descriptions use a different long-axis convention; copying these columns into named body axes without a measured proper rotation would be incorrect.

For each thruster, the geometric column is

\[
B_i=\begin{bmatrix}a_i\\(r_i-r_O)\times a_i\end{bmatrix},\qquad \tau_O=Bf.
\]

Rows are `[Fx,Fy,Fz,Mx,My,Mz]`; columns are `[part_01,part_03,part_04,part_07,part_53,part_54,part_61]`. Nominal rank is **six**, with one null direction. Removing one column gives:

| Removed motor instance | Remaining instantaneous wrench rank | Meaning in this CAD frame |
|---|---:|---|
| `part_01` | 5 | The sole CAD-Z force source is lost. |
| `part_03` | 6 | Full linear wrench span remains; available magnitudes change. |
| `part_04` | 6 | Full linear wrench span remains; available magnitudes change. |
| `part_07` | 5 | CAD-X force and CAD-Y moment become coupled; every row still has a nonzero entry. |
| `part_53` | 5 | Same type of coupling as the other transverse-unit loss. |
| `part_54` | 6 | Full linear wrench span remains; available magnitudes change. |
| `part_61` | 6 | Full linear wrench span remains; available magnitudes change. |

These are instantaneous linear authority statements. They are not proofs of nonlinear controllability, stable recovery, sufficient ascent force, or task completion after failure.

With characteristic length `L=0.25 m`, the declared row scaling is `D=diag(1,1,1,1/L,1/L,1/L)`. The nominal scaled singular values are approximately `2.00001, 1.46799, 1.41423, 1, 0.99860, 0.65481`, giving condition number `3.05435`. This describes the geometry under that metric. Unknown force gains, inertia, flow interaction and actuator lag can make the acceleration-control problem very different.

For an explicit metric, let `A=DB` and write its SVD as `A=UΣVᵀ`. Retain singular directions above a documented threshold. Then

\[
f_{\rm LS}=V_r\Sigma_r^{-1}U_r^TD\tau_d,\quad
\tau_{\rm span}=D^{-1}U_rU_r^TD\tau_d,\quad
e_{\rm span}=\tau_d-\tau_{\rm span}.
\]

This reports the requested component outside the current span. It must not silently turn an unachievable command into success. A rank threshold used to avoid floating-point failure is different from an authority threshold justified by measurement uncertainty. The offline comparisons use `rcond=1e-10`; that is **not** a recommended hardware threshold. A useful physical gate compares singular margins with the uncertainty in the scaled effectiveness matrix, plus required task authority.

Even at rank six, bounded thrusters only produce the set `Z={Bf : f_min≤f≤f_max}`. Projection into the linear span does not establish membership in this bounded set. It also does not decide which task should yield when the request is infeasible.

## 3. Confirmed code behavior and numerical results

### Host solver: the existing #495 defect now has measured geometry

[`GeometricAllocator._least_squares`](https://github.com/fh1m/mongla_ws/blob/b112893ee5ae35587038a8e892e27bb26b6c735c/src/mongla_control/mongla_control/geometric_allocation.py) builds and solves the `N×N` matrix `BᵀB`. For `N=7` and six wrench rows that matrix is necessarily singular. The unchanged module accepts the five-thruster control fixture but returns seven zeros and `refused=('degenerate',)` for a small reachable row-zero request on the final CAD. Adding the roll-pair entries alone is insufficient.

Use rank-revealing QR with complete orthogonal factorization or SVD; do not write a hand-coded inverse of normal equations as the extension. This is an integration decision: the host module currently avoids NumPy dependencies, so the offline SciPy reference must not be imported into the flight path incidentally. A production implementation needs its own dependency, timing and failure contract.

### Firmware proposals: useful progress with remaining boundaries

[PR #39's allocator](https://github.com/Compasless/srot-control-board/blob/7b445a011722534b7144a7f8731b8f2be2f224ee/src/control/allocator.cpp) removes rows that are entirely zero and then requires the remaining rows to be independent. Its wide-matrix branch forms `BBᵀ`; this works for the well-conditioned nominal matrix, but it still assumes full row rank after zero-row removal. The native probe confirms that losing `part_07` or `part_53` causes build refusal, although no row is individually zero. A rank-aware layer must report the coupled missing direction, not merely a list of zero rows.

PR #39's [frame-selection failure path](https://github.com/Compasless/srot-control-board/blob/7b445a011722534b7144a7f8731b8f2be2f224ee/src/control/mixer.cpp) also chooses the legacy eight-thruster mixer and emits an error. That fallback is not an acceptable final-seven-hull recovery merely because the old matrix once flew on another vehicle. A failed requested geometry must prevent unverified allocation from reaching motors, or retain a previously validated profile only under an explicit disarmed, generation-consistent transition contract. Track this in the existing geometry PR and #82; it is not a new production-main finding.

PR #84 successfully uses the single null direction to improve **uniform** scaling under symmetric unit station bounds. It leaves the attitude-priority branch and old frame registrations unchanged. It does not add a general failure mask, asymmetric/reversal constraints, a QP, or QR/SVD rank handling.

| Offline experiment | Observed result | Interpretation |
|---|---|---|
| QR versus SVD, all 128 availability masks | Same ranks and projected wrench within `1e-10`; projected residual orthogonal to retained columns in the chosen metric | Reference algebra handles rank loss explicitly. |
| All 128 feasible unit-box corners `τ=Bf` | Bounded LS reaches every target within `1e-8`; plain minimum-norm plus scaling reduces 96 corners | Minimum total squared force and maximum feasible authority are different objectives. |
| Worst feasible corner | Plain scaled result keeps `0.666680485` of the requested wrench; bounded solution reaches the full request | A one-dimensional nullspace can recover significant headroom. No physical force bound is inferred. |
| PR #39 versus LP on 729 signed normalized demands | Worst scale `0.502305329` versus optimum `0.669184717` | The open #84 change resolves a real unnecessary reduction. |
| PR #84 versus the same LP | Largest scale shortfall `7.97e-8`; returned bounds and wrench consistency checked | Strong evidence for the narrow nominal, symmetric, one-null-direction algorithm. |
| Synthetic ill-conditioned matrix, not CAD | Condition about `1e7`; `BBᵀ` about `1e14`; float32 normal-equation residual `1.61124`, float64 SVD residual `2.30e-9` | Motivates rank-revealing direct solves; not evidence that the nominal CAD has this conditioning. |
| Synthetic asymmetric and slew-limited case | Bounds satisfied and independently checked box-LS KKT violation `0` | The reference enforces declared constraints; it is not a model of the custom thrusters. |

The native regression [patch](patches/native_final7_regression.patch) is **stacked on PR #84**. It adds one native test and registers it in the existing runner. It adds no runtime frame, actuator channel or physical sign. All three native executables passed; disabling nullspace redistribution makes the new test fail. This is the bounded code submission from this pass. Root can publish it through Mongla for transfer if canonical repository permissions remain unavailable.

## 4. What a constrained controller should optimize

Separate three quantities in names and telemetry: **requested wrench**, **allocated/model-predicted wrench**, and **estimated applied wrench**. `B*f_command` is not a measurement of actual thrust. RPM-derived force is also a model-based estimate, with age, direction validity and uncertainty. The current board `achieved()` proposal computes the geometric prediction; it is a useful anti-windup input but not a replacement for actuator-state feedback.

For a validated local effectiveness `G_f=M^{-1}B`, an incremental acceleration target can use

\[
e_a=a_d-\hat{\dot\nu}_0,\qquad
\min_{\Delta f}\frac12\|W_a(G_f\Delta f-e_a)\|^2
+\frac12\|W_f(f_0+\Delta f-f_{\rm bias})\|^2
+\frac12\|W_\Delta\Delta f\|^2.
\]

All matrices need documented units/scales. The regularizers choose effort or movement among alternatives; they must not be mistaken for hard safety priority. One possible constraint intersection is

\[
\max(f_{\min}-f_0,\ f_{c,prev}-\dot f_{down}\Delta t-f_0)
\le\Delta f\le
\min(f_{\max}-f_0,\ f_{c,prev}+\dot f_{up}\Delta t-f_0).
\]

Here `f0` is the aligned estimated operating point and `f_c,prev` is the previous requested force. Their distinction matters when the motor lags. Actual measured limits may belong in RPM, duty or current coordinates instead. Reversal neutral intervals, startup and spin floors can be discrete actuator states; an ordinary convex box cannot honestly represent disconnected allowable regions. Resolve the actuator mode before the continuous solve, then validate its predicted effect and uncertainty.

The runnable candidate uses bounded least squares, which is a convex QP, without adding an online QP dependency. It tests normalized command bounds and increments only. A production QP may use a fixed-size implementation or generated solver, but must check solver status, primal feasibility, finite outputs, residuals and deadline on every result. `optimal_inaccurate`, an iteration limit, or a stale warm start is not an automatic authorization to use the answer. A hard failure mask overrides a slew preference; remaining rotor spin is a separate physical state.

For strict priority, preserve a higher-priority optimum through explicit constraints or a hierarchical solve; large finite weights merely penalize its loss. Priority should be derived from the actual task: recoverable depth/attitude and obstacle clearance first, then the sensing/approach objective and secondary translation. DFKI's yaw sacrifice is not a universal camera rule. For a static target with unit bearing `b_C` and range `ρ`,

\[
\dot b_C=-\omega_C\times b_C-(I-b_Cb_C^T)v_C/\rho.
\]

Camera extrinsics and target bearing determine the two pointing directions that matter. Rotation about that bearing is different from a fixed named hull yaw axis. A front stereo rig and an inspection sensor mounted differently need different task Jacobians. This is a design proposal, not an implemented visual servo.

## 5. Prerequisites for incremental inversion

The Fossen model gives `M ν̇+Cν+Dν+g=τ`. Over a sufficiently short, validated increment, slowly varying terms can be absorbed into measured acceleration, leading to `ν̇≈ν̇0+G_f(f−f0)`. The approximation has conditions: control effectiveness, actuator response, acquisition timing and changing hydrodynamics still matter. INDI does not cancel arbitrary disturbances instantaneously and does not identify every unknown automatically.

**Measure effectiveness and actuator state.** First obtain signed force versus command/RPM for each real motor/ESC/prop/duct combination, separately forward and reverse, across the intended voltage and operating range. Record deadband, startup, reversal, coast-down, lag, current and temperature. Keep board #28/#62 and Mongla #509/#510 as owners. A direction inferred from an unconfirmed command is insufficient during reversal. A blocked motor, missing RPM and an unplugged sensor are different states.

Then identify either physically consistent effective mass/inertia and actuation, or a local acceleration-effectiveness map using independently excited and time-aligned input/output data. Use QR/SVD diagnostics to expose insufficient excitation and parameter uncertainty. Validate on held-out excitations rather than scoring the fitted data. A free-decay trace alone commonly identifies damping-to-inertia ratios; it does not supply absolute inertia without additional known forces/restoring information. The final CAD has no assigned mass distribution that could fill this gap.

**Use acquisition time, not the 500 Hz task tick, for acceleration.** The [current BNO configuration](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/drivers/bno085.cpp) requests rotation/gyro reports at 400 Hz, while the control loop uses fixed 2 ms updates. [Sensor publication](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/tasks/task_sensor_read.cpp) uses aggregate IMU freshness rather than distinct new-gyro identity. An INDI derivative must process actual new rate samples with their acquisition intervals; repeated samples, dropped packets and report-family age cannot be hidden by a faster task. Existing [#502](https://github.com/fh1m/mongla_ws/issues/502) owns measurement-family acquisition age.

**Match complete delays, not just filter coefficients.** The synthetic test uses a 3 Hz unit signal, a 4 Hz first-order filter and an extra 20 ms acquisition delay. Identical filters still leave RMS mismatch `0.211046`; matching the underlying ages removes it in this deterministic identity. Those values are a declared signal example, not Mongla measurements. Align IMU/report delay, actuator reconstruction delay, filtering, communication and sampling phase; record their uncertainty. Do not back-date a sample to make it appear fresh.

**Define the acceleration origin and gravity convention.** If an accelerometer supplies specific force `f_s` at a lever arm `r` from the controlled origin, transform it into the body frame, add gravity once, and remove `α×r+ω×(ω×r)`. If the sensor already publishes gravity-compensated linear acceleration, do not add gravity again. The inertial acceleration expressed in body axes differs from the derivative of body-frame velocity by `ω×v`. Six-DOF INDI needs these semantics, extrinsics and uncertainty explicitly; a three-axis angular trial still needs gyro and actuator alignment.

**Use saturation feedback in both controller families.** [Current PID conditional integration](https://github.com/Compasless/srot-control-board/blob/db3004740a2a509f9cf39f7a74219f4a6fff8eae/src/control/pid.h) watches its own scalar output limit, not loss in the downstream mixer/shaping path. Existing [board #20](https://github.com/Compasless/srot-control-board/issues/20) owns achieved-allocation feedback. For the final geometry, feed back the relevant achieved or feasible acceleration/wrench residual in consistent coordinates. Avoid letting an unavailable coupled direction wind up merely because each individual PID remains below its own scalar limit.

## 6. Integration, fallback and the one-week boundary

Keep fast stabilization and actuator ownership on SROT/Hengla. Kutum supplies bounded mission intent and timestamped navigation observations through the one manager. Preserve verb identifiers, the DSL, abort behavior, authority leases, freshness gates and exactly one terminal result. A vision thread or experimental optimizer must not create another motor-command writer. New internal control selection can use the existing configuration/typed-operation work (#501/#503), with a coherent calibration and allocation generation.

A proposed rollout has three stages:

| Stage | Deliverable | Gate before advancing |
|---|---|---|
| **Before water / current submission** | Final body-frame/channel/sign contract; geometry allocation that rejects mismatches; existing safety fixes; reproducible logs and qualified outputs | Correct #507 interference, verify each physical force sign and unused slot, actuator/kill tests, target firmware build and measured worst-case control-loop time. Existing bench tests alone do not pass this gate. |
| **First controlled water sessions** | Conservative PID on the verified seven-thruster allocation; calibration and system-identification records | Demonstrated depth/attitude response, stop/abort/reversal behavior, validated sensor/actuator ages, bounded saturation response and basic motion under the actual housing load. |
| **Research after prerequisites** | Shadow INDI, then a bounded angular-control trial, then constrained multi-axis INDI only if justified | Held-out effectiveness validation; timing/noise budgets; repeated PID/INDI comparisons with identical actuators/outer goals; injected stale data, rank loss, solver timeout and recovery; full rollback and mission-contract tests. |

For a controller transition, seed the incoming state from the current validated actuator/wrench estimate and current measurements. For a PID, translate the current desired output into its integral contribution only if the gains and limits allow it; otherwise use a bounded tracking transition. For INDI, seed the filter histories and operating-point estimate. Keep a PID fallback warm in shadow, or explicitly track its state, so failure does not reveal an old integrator. A new actuator bound can require an immediate command change; “bumpless” must not override disarm, a hard kill or a failed station.

Trigger fallback on stale/invalid acceleration or actuator state, excessive model residual, rank/required-task-authority loss, solver failure, missed deadline or invalid calibration generation. **Do not simply hold the last command indefinitely.** Equally, a blind switch to PID is not adequate if the gyro it requires is also invalid. The existing safety supervisor decides the validated recovery mode according to available sensing, actuation and buoyancy. A degraded controller must publish reason, generation, remaining authority and residual; mission completion remains conditional on its original measured goal.

This plan intentionally does not require replacing the mission DSL or changing task scripts to understand INDI internals. See the existing measured-navigation owner [#521](https://github.com/fh1m/mongla_ws/issues/521), rather than adding duplicate navigation actions in this controls review.

## 7. Reproduction and exact coverage

Requirements for the offline reference: Python, NumPy, SciPy and a C++17 `g++`. The executed environment was Python 3.12.14, NumPy 2.3.5, SciPy 1.17.0; this is an isolated audit environment, **not a proposed change to Kutum's NumPy pin**. No ROS, Drake, CVXPY or OSQP installation is needed for these checks.

```bash
python -m unittest discover -s tests -v
python run_study.py --host /path/to/mongla-main \
  --recovered-host /path/to/mongla-pr508 \
  --board /path/to/srot-control-board
```

The board checkout's object store needs both pinned PR heads; if absent, fetch the read-only PR refs before running. The script uses `git show` to obtain their exact allocator implementation/header and replaces only the native geometry provider. It does not alter the checkout. [results/study.json](results/study.json) contains the observed values; [availability.csv](results/availability.csv) covers all masks, and [board_uniform_comparison.csv](results/board_uniform_comparison.csv) records each normalized-demand comparison. [PREDECLARED_CHECKS.md](PREDECLARED_CHECKS.md) states the criteria fixed before the runs.

Verification: **13 offline unittest cases passed**, plus the two actual-source C++ proposal probes and the three native PR #84 test executables after applying the narrow patch. The new regression was mutation-verified. These counts describe different suites; they are not added to previous host audit totals.

Not performed: target ESP32/RP2350 compilation or deadline measurement; actual sensor timing/noise characterization; signed-thrust/RPM, current, thermal, reverse or load-cell testing; physical inertia/added-mass identification; closed-loop vehicle simulation on measured parameters; hardware-in-the-loop or water trials; replay of raw DFKI experimental data; or execution of the full DFKI Drake stack. The 2026 RA-L full text was not obtainable from the accessible primary pages, so its detailed experimental failure cases and numerical plots remain unverified here. See the research document for the exact evidence boundary.

Publication routing and deduplicated thread updates are in [issues_and_updates.json](issues_and_updates.json). No main-branch or remote writes were made by this controls subtask.
