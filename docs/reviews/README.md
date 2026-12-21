# Review evidence, archived

Four draft pull requests held the owner's November 2026 audit evidence: build logs,
CAD reads, ROS graph captures, manifests. They were never meant to merge, because the
evidence is large and its value is provenance, not code. Each one is kept whole at an
`archive/` tag, and the table under it gives every issue and PR it raised, with its
state when this index was written (2026-12-04). An open item is still owed; a closed
one was fixed, moved to the firmware repository, or merged.

Read one with `git fetch origin tag archive/<tag>` and `git show archive/<tag>:<path>`.

## #524: final seven-thruster CAD and the photon-to-thrust integration plan

Tag `archive/review-sauvc2027-final-cad`; the report starts at `docs/reviews/sauvc2027/README.md`.

| item | kind | state | title |
|---|---|---|---|
| [#79](https://github.com/Compasless/arati_ws/issues/79) | issue | closed | [Audit R3][P1 Mission outcome] Gate pass-through declares traversed on target disappearanc |
| [#161](https://github.com/Compasless/arati_ws/issues/161) | PR | merged | feat(vision): which trigger pulse made a frame -- the pairing, settled before the board se |
| [#188](https://github.com/Compasless/arati_ws/issues/188) | PR | merged | study(vision): LiftFeat, STARK and monocular depth, each rejected on its own bar |
| [#495](https://github.com/Compasless/arati_ws/issues/495) | issue | closed | [Audit R4][P2 Design] GeometricAllocator rejects a full-rank seven-thruster geometry as de |
| [#501](https://github.com/Compasless/arati_ws/issues/501) | issue | open | [Audit R4][P2 Design] Apply coherent live configuration generations across firmware tasks |
| [#504](https://github.com/Compasless/arati_ws/issues/504) | issue | open | [Proposal][P2 Provenance] Bind each vision generation to the effective loaded model, calib |
| [#507](https://github.com/Compasless/arati_ws/issues/507) | issue | open | [Pre-water-test] Verify and correct two transverse propeller/duct misalignments in final M |
| [#508](https://github.com/Compasless/arati_ws/issues/508) | PR | merged | Recover Round 4 host safety, perception and interface corrections for review |
| [#509](https://github.com/Compasless/arati_ws/issues/509) | issue | closed | [srot-control-board] [P1] Mark RPM direction unknown when reversal lacks a valid low-speed |
| [#510](https://github.com/Compasless/arati_ws/issues/510) | issue | closed | [srot-esc-firmware] [P1] Qualify the exact custom-thruster release and EDT/reversal lifecy |
| [#511](https://github.com/Compasless/arati_ws/issues/511) | issue | closed | [srot-esc-configurator] [P2] Export a bank-scoped seven-thruster vehicle commissioning man |
| [#512](https://github.com/Compasless/arati_ws/issues/512) | PR | closed | Hengla handoff: recover 64-file runtime patch and specify final seven-thruster camera/nav  |
| [#513](https://github.com/Compasless/arati_ws/issues/513) | PR | closed | SROT ESC handoff: qualify custom-thruster release, reversal, thermal limits and telemetry  |
| [#514](https://github.com/Compasless/arati_ws/issues/514) | PR | closed | SROT configurator handoff: plan bank-scoped commissioning evidence for seven vehicle thrus |
| [#515](https://github.com/Compasless/arati_ws/issues/515) | issue | open | [SAUVC 2027][P1 Integration] Add three physical camera roles and preserve verified stereo  |
| [#516](https://github.com/Compasless/arati_ws/issues/516) | issue | open | [SAUVC 2027][P1 Integration] Add wet-calibrated stereo target XYZ with covariance and prov |
| [#517](https://github.com/Compasless/arati_ws/issues/517) | issue | open | [SAUVC 2027][P1 Mission] Replace downward color-only drum selection with verified front-to |
| [#518](https://github.com/Compasless/arati_ws/issues/518) | issue | open | [SAUVC 2027][P1 Mission] Gate later tasks on navigation evidence and preserve crossing out |
| [#519](https://github.com/Compasless/arati_ws/issues/519) | issue | open | [SAUVC 2027][P1 Geometry] Add measured optical SE(3) frames and validate downward flow und |
| [#520](https://github.com/Compasless/arati_ws/issues/520) | issue | open | [SAUVC 2027][P2 Localization] Fuse stereo aiding at acquisition time with explicit shared- |
| [#521](https://github.com/Compasless/arati_ws/issues/521) | issue | open | [SAUVC 2027][P2 Control] Expose measured-distance and metric-target actions with queryable |
| [#522](https://github.com/Compasless/arati_ws/issues/522) | issue | open | [SAUVC 2027][P2 Validation] Add final-rig dataset and whole-pipeline latency/perception re |
| [#523](https://github.com/Compasless/arati_ws/issues/523) | issue | open | [SAUVC 2027] Freeze a manufacturable, repeatable stereo housing and optical baseline |

## #534: deep audit: builds, ROS graph, output faults, timing and controls

Tag `archive/review-sauvc2027-deep`; the report starts at `docs/reviews/sauvc2027-deep/README.md`.

| item | kind | state | title |
|---|---|---|---|
| [#508](https://github.com/Compasless/arati_ws/issues/508) | PR | merged | Recover Round 4 host safety, perception and interface corrections for review |
| [#512](https://github.com/Compasless/arati_ws/issues/512) | PR | closed | Hengla handoff: recover 64-file runtime patch and specify final seven-thruster camera/nav  |
| [#525](https://github.com/Compasless/arati_ws/issues/525) | issue | closed | [P1 Hengla] Calibration mutex miss reverses calibrated motor direction while armed |
| [#526](https://github.com/Compasless/arati_ws/issues/526) | issue | open | [P2 ESC build provenance] External assembler is falsely attributed to the Windows archive |
| [#527](https://github.com/Compasless/arati_ws/issues/527) | issue | closed | [P2 Build provenance] ESC builder records the Windows archive for an external assembler |
| [#528](https://github.com/Compasless/arati_ws/issues/528) | issue | open | [Research][SAUVC 2027] Qualify bounded INDI/INDI-QP behind the existing mission contract |
| [#529](https://github.com/Compasless/arati_ws/issues/529) | issue | open | [P1 Vision evidence] Reject invalid capture time before ladder and pose-fusion state chang |
| [#530](https://github.com/Compasless/arati_ws/issues/530) | issue | closed | [P2 Vision] Explicit anchor HEF load failure skips the available ONNX fallback |
| [#531](https://github.com/Compasless/arati_ws/issues/531) | PR | merged | Fix explicit anchor HEF fallback without changing the perception ladder |
| [#532](https://github.com/Compasless/arati_ws/issues/532) | PR | merged | Measure vision receipt age without overstating capture-to-decision evidence |
| [#533](https://github.com/Compasless/arati_ws/issues/533) | issue | closed | [P2 Manager] Repeated SIGINT interrupts disarm confirmation during launched shutdown |

## #535: both firmware backends built and the integrated Bondor application exercised

Tag `archive/review-rmt-build`.

| item | kind | state | title |
|---|---|---|---|
| [#75](https://github.com/Compasless/arati_ws/issues/75) | issue | closed | [Audit R3][P0] Mission target-class switch retains old LK follower / anchor pose and previ |
| [#85](https://github.com/Compasless/arati_ws/issues/85) | issue | open | [SAUVC Video][P1 evidence] Prove gate crossing and 40–45 s control-only film with timed-le |
| [#86](https://github.com/Compasless/arati_ws/issues/86) | issue | closed | [SAUVC Video][P1] settle= silently ignored by SROT MOVE; 180° turn/depth transitions lack  |
| [#532](https://github.com/Compasless/arati_ws/issues/532) | PR | merged | Measure vision receipt age without overstating capture-to-decision evidence |

## #541: qualification fixes, builds and integration evidence

Tag `archive/review-sauvc2027-qualification`; the report starts at `docs/reviews/sauvc2027-qualification/README.md`.

| item | kind | state | title |
|---|---|---|---|
| [#534](https://github.com/Compasless/arati_ws/issues/534) | PR | open | SAUVC 2027 deep audit: builds, ROS graph, output faults, timing and control research |
| [#535](https://github.com/Compasless/arati_ws/issues/535) | PR | open | Build both firmware backends and exercise the integrated Bondor application |
| [#536](https://github.com/Compasless/arati_ws/issues/536) | PR | merged | Prepare final-geometry allocation and three-camera capture evidence |
| [#542](https://github.com/Compasless/arati_ws/issues/542) | PR | merged | Stop later mission tasks when navigation is unconfirmed or abandoned |
