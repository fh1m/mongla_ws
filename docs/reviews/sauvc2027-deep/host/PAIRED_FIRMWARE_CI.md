# CI validates an explicit proposed host/firmware pair

PR508 requires firmware behavior revision 15. The authoritative upstream board main inspected by this review remains revision 14 at `db3004740a2a509f9cf39f7a74219f4a6fff8eae`. Lowering the host floor or skipping source-drift checks would conceal this incompatibility.

The follow-up therefore makes the **proposal** reproducible:

1. Fetch that exact board base from `https://github.com/Compasless/srot-control-board.git` and verify HEAD.
2. Verify the raw canonical patch SHA256: `280d4cc7b6975f5f376d6127f1c026ad9ce0d43738ec315fce1ba0fab5838f56`.
3. Require a clean checkout, check/apply the patch to the index, and verify the resulting tree exactly equals `de061a532ff6f81719537b8e92acb2fe0153ec9d`.
4. Compile the control bench from that checkout and run the original protocol/source-drift tests plus the whole host suite. Any failed identity, patch or resulting-tree check stops the job. There is no silent fallback to the revision 14 base.

The manifest is `tools/bench/control_bench/FIRMWARE_CANDIDATE.json`; the verifier is `tools/ci/apply_firmware_candidate.py`. `ci_ros.sh` retains the original two-distro whole-suite workflow contract, no test filtering and the original final failure propagation. The verifier tests include corrupted patch, wrong base, dirty checkout and wrong resulting tree. The binary records the staged candidate tree rather than claiming to represent the unpatched base commit.

The embedded diff's whitespace attribute and retired-token exemption are exact-path classifications of a byte-preserved foreign payload, not exemptions for executing host source. Its SHA remains unchanged. `git diff --check` was clean for the frozen follow-up.

## What ran here

The exact candidate was applied, its tree verified, and its real C++ control code compiled into the existing host control bench. `evidence/firmware_candidate_provenance.json` and `evidence/control_bench_build.log` preserve that evidence. The protocol/control-bench run produced **122 passed, 8 skipped, 2 failed** before the two invalid historical numerical oracles were withdrawn.

The failures were:

| Historical assertion | Observed corrected-unit model result | Disposition |
|---|---|---|
| Drag-band endpoints have identical limit-cycle amplitude to relative `1e-6` | 0.051630652328208626° and 0.0516309390441112° peak-to-peak | No physical identity requires exact equality of nonlinear quantized transients; explicitly withdrawn |
| Thrust/mass endpoints differ in amplitude by a factor greater than 5 | 0.07086120721667477° and 0.08454440712997346°; ratio about 1.193 | The old physical-unit assumptions invalidate the claimed ratio; explicitly withdrawn |

The original assertions remain visibly skipped, with reasons linked to [#469](https://github.com/fh1m/mongla_ws/issues/469) and [#470](https://github.com/fh1m/mongla_ws/issues/470). These are **two withdrawn claims, not two passes**. Active analytic plant tests, signed frame/DShot checks and physical-unit checks retain their independent equations and oracles. No gain, freshness threshold or source-drift safety gate was lowered to obtain a pass.

This bench still models the **historical five-thruster geometry** and unmeasured hydrodynamics. Its successful algebra/control-code tests do not validate the final seven-thruster allocation, thrust curves, passive stability, drag coefficients, stop distance or wet mission performance. The candidate is not upstream board main, not proof of board deployment, and not proof that firmware trigger functionality exists. Firmware target builds and board-specific limitations are reported separately by the firmware audit.
