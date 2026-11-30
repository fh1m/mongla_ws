# Host deep integration evidence — SAUVC 2027

**The recovered ROS interface/runtime changes now have a genuine Jazzy build and targeted live ROS evidence. This package does not certify the final vehicle, a complete three-camera graph, or a complete local test-suite pass.** The separate full Ubuntu Humble/Jazzy PR checks remain the required integration gate.

Start with [the deep report](HOST_DEEP_REPORT.md), [validation status](VALIDATION_STATUS.json), and [the exact file manifest](MANIFEST.json). Test counts overlap and must not be added together.

## Published work and source identity

- [PR508](https://github.com/fh1m/mongla_ws/pull/508): recovered host changes plus CI contract/fixture repairs and capture-clock rejection. The tested runtime tree is `ccc6c8af9a584f174fbd1aa177573ca92c417fb2`, published as `e351810fd7a332986f1d11a4d394185a89798591`.
- Latest parent-verified PR508 head at this package snapshot: `77a2026437a19891aec795f12444c0ddb17cf013`. Its additional change classifies only the exact embedded foreign firmware patch for the retired-token guard; runtime code is unchanged from the tested tree.
- [Issue529](https://github.com/fh1m/mongla_ws/issues/529): invalid capture clocks across intake, ladder, fusion and mission evidence. The downstream ladder and both pose-fusion inputs are corrected; physical camera timestamp provenance remains open.
- [Issue533](https://github.com/fh1m/mongla_ws/issues/533): repeated SIGINT interrupts manager disarm confirmation. Reproduced twice; planned correction, not implemented in PR508.
- [PR532](https://github.com/fh1m/mongla_ws/pull/532): the separate receipt-age benchmark. Its endpoint is header event to subscriber receipt, not exposure to actuator application.
- [PR531](https://github.com/fh1m/mongla_ws/pull/531): separate anchor evidence repair; root reported both full ROS distro jobs and integrity/contract passed. That result does not certify PR508 or the final vehicle.

## Contents and boundaries

| Area | Evidence |
|---|---|
| Review | `HOST_DEEP_REPORT.md`, `PAIRED_FIRMWARE_CI.md` |
| Source catalog | `graph/graph_manifest.json`: 279 parsed production Python files, endpoint construction sites, package dependencies and all 16 interface definitions; static expressions remain expressions |
| Reproducible tooling | `tools/graph_manifest.py`, `tools/graph_probe.py` |
| Live graph | `graph/live_graph*/`: actual node/topic/service/action/QoS discovery, raw receipt timestamps, exact launch command/provenance and shutdown logs |
| Negative and positive tests | `evidence/`: original CI failures, real build, pre-fix failures, corrected runs and incomplete whole-suite attempt |
| Publication drafts | `issues/`: retained issue529/533 analysis; the published issues are the current coordination points |
| Provenance | `provenance/`: environment/BOM snapshots, candidate tree, affected-test inventory and two withdrawn numerical claims |

Both graph runs use the repository's explicitly simulated loopback MAVLink peer and disable vision. The first demonstrates that endpoint discovery can succeed with **zero odometry receipts** because no IMU stimulus was sent. The second enables the peer's existing synthetic IMU/tremor and receives **107 state plus 17 odometry messages**. Both expose the manager shutdown exception despite a top-level launch exit of zero. These distinctions are retained rather than collapsed into a “graph passed” claim.

No remote branch was merged, no hardware was actuated by this host audit, and no archived control result is treated as qualification of the final seven-thruster geometry. The manifest excludes downloaded environments, build/install trees, model weights and entire checkouts. It includes the exact curated evidence files used by this report.
