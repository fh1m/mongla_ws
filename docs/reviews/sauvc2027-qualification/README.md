# SAUVC 2027 qualification follow-up — 1 December 2026

User date: **1 December 2026, Asia/Dhaka**. Raw records retain their original
UTC timestamps, including 30 November. This is a durable evidence package,
not a claim that the assembled vehicle is qualified.

**Latest verified outcomes:** the actual Bondor desktop launch and the final
seven-entry firmware matrix passed at the exact sources recorded in
[FINAL_RESULTS.md](FINAL_RESULTS.md). The compiler/tooling PR also passed full
Humble and Jazzy. The native host's final correction also passed both
distributions with 6,556 tests and 81 skips each; its first and second failed
runs remain preserved.
[Publication and organization access](PUBLICATION_AND_ACCESS.md) now record the
working signed-in route, canonical issue updates and native ESC draft PR.

## Review and implementation references

- This follow-up is published as draft [PR #541](https://github.com/fh1m/mongla_ws/pull/541).
  Its initial publication head `5703eb33374679fc6a3c701baa53d4d2bca8766e`
  matches local report commit `f46977113c675110c3dbd8a2aae5107909f564d5`
  at tree `19d33ce8a3a50469ec3c69c6753336d08bb2d783`. Later append results
  retain their own evidence cutoffs.
- This report branch starts exactly at [PR #534](https://github.com/fh1m/mongla_ws/pull/534),
  commit `5a4d5533c5e6e3d03e8183e14c8019f3c4820888`. The earlier evidence remains
  in [sauvc2027-deep](../sauvc2027-deep/README.md).
- Host implementation: [PR #536](https://github.com/fh1m/mongla_ws/pull/536),
  based on [PR #532](https://github.com/fh1m/mongla_ws/pull/532), commit
  `c01a27c9e1266a9216501e36adf1de88f72cd24a`. The retained initial publication
  snapshot records candidate `92b6faad20637af06d420eb35d85057f7177775e`; see
  [publication metadata](integration/host-publication-summary.json).
- Compiler workflow and transfer tooling: [PR #535](https://github.com/fh1m/mongla_ws/pull/535).
  Initial RMT records below identify the actually built host candidate
  `5ca4836bafd7bcc4ba3f715405edeaacde61cd22`; do not assign that result to a later SHA.
- Bondor: `Compasless/srot-ground-station`, baseline
  `444f29a87c4eaaa9370c56784e842e355421de2a`, local candidate
  `200b15e70e38c999b24fd11d281163c543dd20e6`. Paired board baseline:
  `Compasless/srot-control-board@db3004740a2a509f9cf39f7a74219f4a6fff8eae`.
  See the exact [handoff](bondor/HANDOFF.json) and complete
  [transfer patch](bondor/bondor-integration.patch).
- Navigation prerequisite and trigger-status follow-up:
  [PR #542](https://github.com/fh1m/mongla_ws/pull/542), separately stacked on
  PR #536. Its [source, publication and local test records](integration/mission-prerequisite/README.md)
  distinguish the repaired sequence admission from still-open measured crossing evidence.

PRs are implementation/review references. Their current check status must be
read at their current heads. Historical logs in this directory are evidence
only for the sources and environments they identify.

## What the preserved evidence establishes

| Area | Observed result | Practical limit |
|---|---|---|
| Host regression slice | [405 targeted tests passed](integration/host-targeted-final.txt) | Selected local source tests; this is not the full ROS gate or vehicle execution. |
| Allocation | [729 independent linear-program comparisons and 3,000 bounded random cases](integration/allocation-oracle.json); maximum scale error about `1.33e-15`, wrench error about `8.88e-16` | Mathematical allocation behavior. Desktop Python timing is not Kutum latency, MCU WCET, thrust or water validation. |
| Independent allocation regression | [324 tests passed against exact commit `064bf575ce1669efd03500f3c59f7a6a6ca5e9a7`](integration/allocator-independent-review.log) | A separately extracted source checkout and two selected allocator test files. These overlap the broader host regression slice; do not add their counts as independent coverage. |
| Cameras and flow | [Three defects reproduced and corrected; capture provenance and explicit three-role capture added](perception/PERCEPTION_REVIEW.md) | Source regressions and import/message stubs are labelled. Capture-only launch does not implement stereo depth, Hailo or a final mission graph. |
| Bondor | [Actual built desktop launch, production build, typecheck, native binding and 15 behavioral cases passed](integration/bondor-desktop/README.md); unchanged baseline fails 13 and passes 2 | The same 15 cases repeat under Node and Electron. Actual Dive, Parameters and Inspector captures are retained. Xvfb, no sandbox and software GPU rendering; no physical serial/radio or vehicle qualification. Unknown telemetry and horizon semantics remain open. |
| Initial non-default RMT compilation | Main and recovered variant jobs report successful `esp32-rmt` builds; [main result](integration/rmt-main/result.json) also records linked-symbol verification and image hashes | Compilation/link evidence only. No firmware was flashed or its pulse timing/stop response measured by these records. |
| Final target-build matrix | [All seven final builds passed, with downloaded image bytes checked against their recorded hashes](integration/rmt-final/README.md): original main/recovered RMT, both composed candidates on default and RMT backends, and the Bondor bridge | Final main includes the additive cold-start correction. Exact trees, PR head, tested merge and artifacts are preserved. Builds and host-native tests do not measure MCU timing or physical stop response. |
| Full ROS compiler/tooling gate | [Humble and Jazzy each passed 6,227 tests with 80 skips](integration/ros-follow-up/README.md) at the final PR #535 head | This branch does not contain the separate native host changes in PR #536. |
| Full ROS native host gate | [Final Humble and Jazzy each passed 6,556 tests with 81 skips](integration/host-final/README.md) | Earlier runs with two and three failures per distribution remain preserved. The separate mission follow-up has its own CI. No physical camera/vehicle qualification. |
| Firmware behavior | [Output permission, calibration snapshots, RMT readiness/error handling and first-zero construction](firmware/FIRMWARE_REVIEW.md) have focused source regressions; nine targeted mutations are detected | Host-modeled RTOS/I/O boundaries and exact SDK-function reproduction. No measured MCU scheduling, electrical waveform, ESC response or thrust result. |
| Native ESC provenance/build | [Native PR #2 CI passed Ubuntu/Windows unit tests and a new Windows build of all 1,008 targets; every packaged HEX digest was verified](firmware/supplemental/README.md) | Exact head/test-merge and assembler provenance retained. No installed ESC identification, flash, motor operation or physical qualification. |
| Mission navigation prerequisite | [Separate PR #542 passed full Humble/Jazzy: eight packages, 6,564 passed and 81 skipped each](integration/mission-final/README.md) | Boolean/typed evidence, internal DSL policies and independent whole-hull crossing remain distinct work. |
| Report packaging | [Initial full report CI failed one source-text assertion per distribution; the two raw stdout destinations are corrected to .log without changing bytes](integration/report-initial/README.md) | Original failure receipts remain. Local guard/integrity results are in PACKAGE_VALIDATION.json; fresh full report CI follows publication. |
| Installed identity tooling | [Passive collection executed](integration/identity-local-host.json) and honestly reports unavailable/not-supplied vehicle inputs | This record describes an x86 Debian development host. It is not Kutum, a camera identity readback, or a board/ESC inspection. |

## Firmware compositions and CI identity

The [firmware report](firmware/FIRMWARE_REVIEW.md),
[reproduction commands](firmware/TARGET_BUILD_COMMANDS.md) and
[patch manifest](firmware/evidence/PATCH_MANIFEST.json) now preserve the complete
follow-up. Eight transfer patches include the recovered 64-file proposal and
the additive `cold-zero-main.patch`; the earlier seven patch hashes are unchanged.
Final composed source trees are main
`58186a2241d6e2a52ce6448150909f9ecaae7b0e` and recovered
`731ca3cf4667d4cd74e32df34abaacbd17205aef`.

The expanded [run 46511106600](https://github.com/fh1m/mongla_ws/actions/runs/46511106600)
passed all seven build entries at PR head
`9dc1d6040005402daead67d394b04388e338a082`, with GitHub's tested merge commit
`242eaec6f0ccf434bbc144af45ed54158a9c7895`. Its main candidate tree is
`9cf902c9374c777485194ed43f2d8fd34657f3ec`, before the cold-start correction.
The recovered candidate tree matches the final recovered composition above.
The [artifact index](integration/rmt-expanded/README.md) identifies each result
and preserves original image hashes without committing build binaries.

The final [run 46512118876](https://github.com/fh1m/mongla_ws/actions/runs/46512118876)
passed all seven entries, including the main cold-start correction, at PR #535
head `5cc6209ce0628679da18778196818ccd2deb78ea` and tested merge
`234c6d0cdfeebcbe1d6ee468972e235d2bd18073`. The actual Bondor desktop
[run 46512118978](https://github.com/fh1m/mongla_ws/actions/runs/46512118978)
passed at that same PR revision and merge, with Bondor tree
`befd4aa3b2ceeaf27ce5a7575152aba9d42a5ed2`. The
[final results appendix](FINAL_RESULTS.md) explains the runtime observations,
source identities and limits. Earlier records keep their original scope.

Electrical trigger level/skew, MCU worst-case timing, physical stop response
and installed firmware identity remain unmeasured by this package.

## Published follow-up references

The following canonical threads have received the findings or progress updates;
retained draft files are historical copies, not additional unfiled issues:

- Host [#537: YUYV row stride](https://github.com/fh1m/mongla_ws/issues/537),
  [#538: flow floor freshness](https://github.com/fh1m/mongla_ws/issues/538), and
  [#539: corrupt capture buffers](https://github.com/fh1m/mongla_ws/issues/539).
- Host comments on [#495: allocation](https://github.com/fh1m/mongla_ws/issues/495),
  [#515: camera roles](https://github.com/fh1m/mongla_ws/issues/515), and
  [#525: calibration and qualification](https://github.com/fh1m/mongla_ws/issues/525).
- Board [#85: RMT blocking/admission](https://github.com/Compasless/srot-control-board/issues/85)
  and [#86: calibration snapshots](https://github.com/Compasless/srot-control-board/issues/86),
  plus an update to [PR #75](https://github.com/Compasless/srot-control-board/pull/75).
- ESC [#1: assembler provenance](https://github.com/Compasless/srot-esc-firmware/issues/1)
  and native draft [PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2),
  at `62f9bc0bce89b001d69ad8a58e2ff92a89b39e1a`.
- Bondor [#1: persistent bench configuration correction](https://github.com/Compasless/srot-ground-station/issues/1),
  [#5: import/session cancellation](https://github.com/Compasless/srot-ground-station/issues/5),
  [#8: source and ACK recipient checks](https://github.com/Compasless/srot-ground-station/issues/8),
  [#9: renderer status snapshot](https://github.com/Compasless/srot-ground-station/issues/9),
  [#10: capped history](https://github.com/Compasless/srot-ground-station/issues/10),
  [#13: retired connection callbacks](https://github.com/Compasless/srot-ground-station/issues/13),
  [#15: remaining integration concerns](https://github.com/Compasless/srot-ground-station/issues/15),
  and new [#16: occupied UDP port stream theft](https://github.com/Compasless/srot-ground-station/issues/16).

The actual desktop/bridge CI follow-up for
[Bondor #6](https://github.com/Compasless/srot-ground-station/issues/6#issuecomment-7292006143)
is posted and independently read back. Its [actual comment](integration/publication/bondor-6-comment.json)
supersedes the older retained local-only draft for this tested configuration.
The [publication/access snapshot](PUBLICATION_AND_ACCESS.md) records exact
review heads and distinguishes the working signed-in organization route from
the connector's integration restrictions.

## Read and reproduce

- [Perception review and source coverage](perception/PERCEPTION_REVIEW.md),
  [camera reuse and navigation decisions](perception/CAMERA_NAV_DECISIONS.md),
  [source test instructions](perception/REPRODUCE.md), before/after records,
  reproducers, issue drafts and five separate patches.
- [Bondor review](bondor/README.md), [source coverage](bondor/SOURCE_COVERAGE.json),
  [original manifest](bondor/MANIFEST.json), [issue/comment drafts](bondor/GITHUB_UPDATES.json),
  [PR draft](bondor/PR_BODY.md), and complete raw records in [evidence](bondor/evidence/).
- [Firmware report](firmware/FIRMWARE_REVIEW.md),
  [original deliverable manifest](firmware/DELIVERABLE_MANIFEST.json),
  [issue/comment drafts](firmware/issue_drafts.json), and complete selected
  [source, mutation and SDK reproduction records](firmware/evidence/).
- [Native ESC proposal, new all-target CI and artifact verification](firmware/supplemental/README.md)
  retain their own source identities separately from the original audit build.
- [Mission prerequisite proposal and camera/navigation scope review](integration/mission-prerequisite/README.md)
  include the original mission-test snapshot and a separate trigger-registry prose supplement.
- Initial compiler records: [main job](integration/rmt-main-job.txt),
  [recovered job](integration/rmt-recovered-job.txt), [compiler output](integration/rmt-main/compiler.txt),
  [resolved packages](integration/rmt-main/resolved-packages.txt), and
  [linked symbols](integration/rmt-main/linked-symbols.txt).
- [Package manifest](PACKAGE_MANIFEST.json) gives original locations, sizes and
  hashes for byte-for-byte copies. Original manifests and handoffs retain their
  source-repository paths; they are not claims that those paths exist in Mongla.
- Latest [desktop execution](integration/bondor-desktop/README.md),
  [final firmware artifacts](integration/rmt-final/README.md), and
  [initial host failures and correction records](integration/host-initial-failures/README.md)
  are interpreted in [FINAL_RESULTS.md](FINAL_RESULTS.md).

Build binaries, dependency/cache trees, redundant publication API payloads and
ZIP archives duplicating retained evidence were omitted. All three actual
desktop screenshots are included. The expanded and final matrices keep
result, package, native-test and verification records with original artifact
links; duplicate large compiler/symbol text stays in those artifacts. Initial
full ROS logs are represented by exact excerpts, full-log hashes and job links.
The full Bondor patch is kept
even though it contains copies of its report and tests: it is the complete
reviewable transfer artifact. Two exact-file retired-token exemptions preserve
the foreign Bondor transfer patch and recovered board proposal, including their
historical source/instruction text. No review directory is exempted and Mongla's
runtime platform policy is unchanged.

Physical identities, actual exposure/trigger alignment, wet stereo/depth,
the final three-camera/Hailo graph and sustained full-load age, signed thrust
and reversal, power transients, buoyancy/inertia and water trajectories remain
unverified by these records. Each needs its own actual observation and acceptance
result; a build or software regression does not supply that evidence.
