# Verified software results and remaining qualifications

User review date: **1 December 2026, Asia/Dhaka**. CI evidence below was produced
on **30 November 2026 UTC**. This appendix supersedes earlier “GUI unexecuted”
and “final compiler run pending” statements for the exact sources identified
here. Original reports and their raw records remain unchanged.

## Results at this evidence cutoff

| Workstream | Observed result | Evidence |
|---|---|---|
| Bondor production application | Install, typecheck, production build, native SerialPort binding, repeated behavioral cases and actual disconnected desktop launch passed | [Desktop run 46512118978](https://github.com/fh1m/mongla_ws/actions/runs/46512118978), [retained records](integration/bondor-desktop/README.md) |
| Final firmware target matrix | All seven compiler entries passed; parent audit verified downloaded image bytes against the recorded hashes | [Firmware run 46512118876](https://github.com/fh1m/mongla_ws/actions/runs/46512118876), [seven-entry artifact index](integration/rmt-final/README.md) |
| Compiler/tooling PR #535 full ROS | Humble and Jazzy each passed 6,227 tests with 80 skips | [Run 46512118830](https://github.com/fh1m/mongla_ws/actions/runs/46512118830), [retained receipts](integration/ros-follow-up/README.md) |
| Native host implementation, PR #536 | Initial Humble and Jazzy jobs each failed: 2 failed, 6,552 passed, 81 skipped | [Initial run 46510477371](https://github.com/fh1m/mongla_ws/actions/runs/46510477371), [failure excerpts and exact source identity](integration/host-initial-failures/README.md) |
| Native host first correction and retry | Correction published; second full run still failed: 3 failed, 6,552 passed, 81 skipped per distribution | [Run 46513543271](https://github.com/fh1m/mongla_ws/actions/runs/46513543271), [second failure records](integration/ros-follow-up/README.md) |
| Final native host correction | Published at `0748fc892562401793a89ea9bfab78ff73fef33f`; full Humble and Jazzy each passed 6,556 tests with 81 skips | [Run 46516043308](https://github.com/fh1m/mongla_ws/actions/runs/46516043308), [final host receipts](integration/host-final/README.md) |
| Canonical ESC provenance correction | Native CI passed 37 tests on each of Ubuntu and Windows, rebuilt all 1,008 targets on Windows, and every packaged HEX digest was independently verified | [ESC PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2), [new native CI/artifact receipts](firmware/supplemental/README.md) |
| Mission prerequisite follow-up | Separate draft PR #542 passed full Humble/Jazzy: eight packages built, 6,564 passed and 81 skipped each | [Run 46517683831](https://github.com/fh1m/mongla_ws/actions/runs/46517683831), [final mission receipts](integration/mission-final/README.md) |
| Report's initial full ROS run | One packaging assertion failed per distribution; 5,859 passed and 73 skipped after all eight packages built | [Initial report receipts and exact filename correction](integration/report-initial/README.md) |
| Assembled vehicle or water tests | **Not performed** by these software jobs | [Qualification boundaries](#qualification-boundaries) |

The successful compiler and desktop jobs belong to
[PR #535](https://github.com/fh1m/mongla_ws/pull/535), head
`5cc6209ce0628679da18778196818ccd2deb78ea`. They checked out GitHub's generated
`refs/pull/535/merge` commit `234c6d0cdfeebcbe1d6ee468972e235d2bd18073`.
The PR head, tested merge commit and foreign repository source tree identify
different stages of the build; the records preserve all three.

## Bondor: the built application actually ran

The desktop workflow fetched
`Compasless/srot-ground-station@444f29a87c4eaaa9370c56784e842e355421de2a`,
applied the reviewed code/test patch, and verified resulting source tree
`befd4aa3b2ceeaf27ce5a7575152aba9d42a5ed2`. The
[result record](integration/bondor-desktop/result.json) identifies the exact
patch and harness hashes, every command, its outcome and elapsed time.
The applied patch SHA-256 is
`1234c37139e27d907ee80a5fa5f864d7bb7a29f1f79f9205e12ded4ec61eeb40`.

The runner used Node `22.23.5` and npm `10.9.9`. It completed `npm ci`,
typechecking and the production build, then passed the same **15 behavioral
cases** under Node and again under Electron's Node `20.18.3`. Those executions
repeat the same cases; they are not 30 independent tests. The earlier baseline
comparison remains [13 failures and 2 passes](bondor/README.md).

Electron `33.4.11` loaded the compiled main process, preload and renderer. The
instrumentation observed real IPC replies from `bondor:getStatus` and
`bondor:getSettings`, checked the disconnected state, and visited
**Dive → Parameters → Inspector → Dive**. Its
[JSON observations](integration/bondor-desktop/electron-smoke.json) contain no
renderer console or smoke errors. This was the actual application, with no
replacement renderer or synthetic telemetry.

The native SerialPort module loaded with Electron ABI `130`. It enumerated
four runner ports and opened **zero**; see the
[native binding record](integration/bondor-desktop/native-binding.json).
The smoke harness did not connect, arm, open a device, write parameters or send
vehicle commands.

The three retained PNGs are actual `1280 × 820` window captures:

- [Dive, offline](integration/bondor-desktop/01-dive-offline.png).
- [Parameters, offline](integration/bondor-desktop/02-parameters-offline.png).
- [Inspector, offline](integration/bondor-desktop/03-inspector-offline.png).

![Actual Bondor Dive page, disconnected, from the successful CI run](integration/bondor-desktop/01-dive-offline.png)

This closes the earlier **production GUI launch** gap. It does not establish
correct semantics for every instrument. The offline screenshot still displays
Depth `0.00 m`, heading `0°` and Leak `dry` despite the absence of live telemetry.
The artificial horizon also retains the previously identified layout concern.
Unknown/stale telemetry and horizon work therefore remain open; a successful
render is not evidence that those displayed values are measurements. Existing
[telemetry freshness issue #2](https://github.com/Compasless/srot-ground-station/issues/2)
and [session/source issue #15](https://github.com/Compasless/srot-ground-station/issues/15)
remain relevant.

CI ran under Xvfb with `--no-sandbox` and `--disable-gpu`. This verifies a
software-rendered Linux desktop launch. It does not qualify the deployment
machine's GPU, desktop sandbox configuration, connected vehicle views,
physical serial/radio links, reconnect behavior on real devices, or sustained
operator use.

## Firmware: final compositions compiled on both declared backends

The [final seven-entry matrix](integration/rmt-final/README.md) includes:

- Original main and recovered proposal builds using `esp32-rmt`.
- The composed main candidate using both `esp32-rmt` and
  `esp32doit-devkit-v1`.
- The composed recovered candidate using both of those backends.
- The Bondor radio bridge using `groundstation-esp32`.

The final main candidate source tree is
`58186a2241d6e2a52ce6448150909f9ecaae7b0e`. It **includes**
`cold-zero-main.patch`, whose SHA-256 is
`01d6ec597fd4e493d9770c1836829acbeba4252a63ab76514de4aeb60de7ba3b`.
The final recovered candidate source tree is
`731ca3cf4667d4cd74e32df34abaacbd17205aef`.

The four composed-candidate entries also passed the focused native regressions.
Those repeated executions overlap. Their production target builds and linked
backend checks are separate compiler evidence; the native tests continue to
model RTOS/I/O boundaries on a host. The default ESP32 image uses the Pico
transport backend. Building that image does not compile or execute the separate
Pico microcontroller firmware.

The bridge source tree is `6da61651997827ddbcd786c8d7902fd77b29ca4f`.
Its recorded environment resolved espressif32 `6.13.0`, the ESP32 Arduino
framework `3.20017.241212+sha.dcc1105b`, a RISC-V ESP toolchain, and LoRa
`0.8.0`. The [resolved package record](integration/rmt-final/15422853347/resolved-packages.txt)
preserves the full versions; the build does not demonstrate radio throughput,
packet delivery or queue behavior.

Every final matrix entry has a successful compiler exit, backend symbol checks
and image hashes. The parent audit downloaded the artifact images and verified
their bytes against those hashes; the complete
[verification index](integration/rmt-final/VERIFIED_BUILDS.json) and each
artifact's metadata are retained. Firmware binaries and duplicate large
compiler/symbol logs are available through the original artifact links rather
than duplicated in this report package.

The [earlier expanded run](integration/rmt-expanded/README.md) is preserved as
historical evidence. Its main tree `9cf902c9374c777485194ed43f2d8fd34657f3ec`
predated the cold-start patch; that result has not been relabeled as a result
for the final main tree.

## ESC: new native all-target build and verified provenance

The native [ESC PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2)
now has a successful
[run 46515470623](https://github.com/Compasless/srot-esc-firmware/actions/runs/46515470623).
The PR head is `62f9bc0bce89b001d69ad8a58e2ff92a89b39e1a`. CI actually checked
out test merge `5867e275dff2b08b3278ba9e80ce7245db8e09e6`; both identify
source tree `4e95ad3974598b02090ce1ad8631dd8621c9a875`.

Ubuntu and Windows each passed the same 37 unit tests. Windows also completed
a fresh **1,008-target build**, using the verified native Windows bootstrap.
This is new execution of the published provenance correction, beyond the
previous audit's original all-target build.

The firmware reviewer downloaded
[artifact 15425112282](https://github.com/Compasless/srot-esc-firmware/actions/runs/46515470623/artifacts/15425112282).
All 1,008 packaged HEX files match both the manifest and checksum list, and the
standalone and packaged provenance records match. The original assembler archive
and actual `ASEMW.EXE` hashes were independently compared with the recorded
provenance. The [five compact final receipts](firmware/supplemental/README.md)
retain the exact identifiers, hashes and checks; executable archives are omitted.

The earlier local-only and pending-CI records remain historical snapshots.
This build does not identify the installed ESCs, flash hardware, energize motors
or establish thrust, reversal or thermal behavior.

## Host gate: the failures remain visible

The initial full ROS run for [PR #536](https://github.com/fh1m/mongla_ws/pull/536)
tested head `cb789c87e6840369af09492ca4b6b6efc034212a` through merge commit
`e34692f9b3c3cc76cee6fed445101fa934d1d201`. Both Humble and Jazzy completed
with **2 failed, 6,552 passed and 81 skipped**, and exited with code 1.
These failures are concrete missing inventory entries for the new
`capture_metadata` diagnostic: one operator-view inventory and one
published-topic/consumer inventory. They are not dismissed as infrastructure
failures.

The [retained excerpts](integration/host-initial-failures/README.md) preserve
the exact failure text, source checkout lines and terminal results, with original
full-log hashes, byte sizes, line ranges and job URLs.

The correction is now published at PR #536 head
`ed77f5226ddf752a1e93f0be68809d49afc010d2`, tree
`88b96c93aa710f5107c42fefdf6a906820dae6ca`. The Inspect view exposes capture
metadata for forward, forward-right and downward roles without broadening the
mission roster or waiving the diagnostic from display. The
[first correction records](integration/host-initial-failures/capture-consumer-after.txt)
and [final right-camera correction record](integration/host-initial-failures/capture-right-consumer-after.txt)
each show 36 selected tests passing with one ROS-overlay case deselected.
The preceding failures are retained alongside them. The local final commit and
published commit have the same source tree, recorded in
[RUN_CONTEXT.json](integration/host-initial-failures/RUN_CONTEXT.json).
These selected tests do not replace the full ROS gate.

The second full ROS run,
[46513543271](https://github.com/fh1m/mongla_ws/actions/runs/46513543271), tested
that correction through merge `b319524712de77b4ab72d44a3b69272a14d37b56`.
It still failed, now with **3 failed, 6,552 passed and 81 skipped per
distribution**. The static layout publisher-discovery expression omitted
`forward_right` from its recognized camera namespaces. This caused assertions
for the new diagnostic in three generated layouts. The
[exact failure excerpts](integration/ros-follow-up/README.md) preserve this
separate result. The further one-file source-discovery correction is now
published at `0748fc892562401793a89ea9bfab78ff73fef33f`, with 106 selected tests
passing and one ROS-overlay case deselected. The fresh full ROS recheck,
[46516043308](https://github.com/fh1m/mongla_ws/actions/runs/46516043308), now
passed **6,556 tests with 81 skips and 1,188 warnings on each distribution**.
Both jobs actually checked out merge
`0a509333cefecd39e9d90f35ef364f7c81305e92`. The workflow-contract and integrity
gates also passed. [Final host receipts](integration/host-final/README.md) retain
exact checkout/result lines, complete-log hashes and job links; the earlier
failures stay separately visible.

The compiler/tooling PR's
[run 46512118830](https://github.com/fh1m/mongla_ws/actions/runs/46512118830)
has now passed Humble and Jazzy, each with **6,227 passed and 80 skipped**.
Its exact source is the final PR #535 head and merge recorded above. This
successful result does not establish a pass for the different native host
implementation in PR #536.

## Canonical publication and access

The organization route is now demonstrated: the signed-in owner account created
canonical issues/comments and native
[ESC draft PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2).
The actual desktop/bridge CI result is posted in
[Bondor #6](https://github.com/Compasless/srot-ground-station/issues/6#issuecomment-7292006143).
The [publication/access snapshot](PUBLICATION_AND_ACCESS.md) identifies exact
heads, open review states and the remaining GitHub connector restrictions.
The original raw reports keep their earlier access context. No review proposal
is represented as merged or installed.

## Separate mission follow-up

[PR #542](https://github.com/fh1m/mongla_ws/pull/542) is stacked on the corrected
host PR #536. Its published head is
`dbc61f00834e5c7dd194dc7eceac61355689df18`, matching local combined tree
`24178f06b83ea95f5b0aa4d617c11d455884e4d0`. Its changes have their own CI run, separate from the source qualified by the
host gate.

The full mission now consumes the existing navigation boolean. Negative or
abandoned navigation prevents target acquisition and optional flare tasks and
returns through the existing surface/disarm cleanup. A positive note identifies
an estimated crossing and states that it is not independently verified.
The source-test reproduction had six failures and eight passes before the
correction; 25 selected mission/navigation/port tests pass afterward.
Those local tests substitute ROS import/generated-constant boundaries.

Full ROS [run 46517683831](https://github.com/fh1m/mongla_ws/actions/runs/46517683831)
now passed both distributions: **eight packages built, 6,564 tests passed,
81 skipped and 1,188 warnings each**. Both jobs checked merge
`4018b1f077d694383b92ea6ffb562559d5030f5d`. Workflow contract also passed,
and repository integrity passed 410 tests. The
[final mission receipts](integration/mission-final/README.md) preserve exact
source binding and full-log hashes. The earlier
[mission records](integration/mission-prerequisite/README.md) preserve the
patch, exact source, import boundaries, publication mapping and before/after
logs. The tests of cancellation cover exceptions reaching the full-run boundary;
the patch does not revise the vision DSL's internal failure mapping or its
existing blind-transit policy.

A separate source-prose commit corrects the deferred-trigger registry. It
recognizes the declared camera trigger capabilities while retaining the
downward input's intentionally unwired state and the unmeasured installed
timing/exposure chain. The helper stays deferred and gains no production
caller. Four affected checks pass, with seven deselected. The
[registry supplement](integration/mission-prerequisite/TRIGGER_STATUS_REVIEW.md)
supersedes the stale-text observation in the original scope review without
relabeling the earlier mission tests.

## Report packaging correction

The initial full report run for PR #541 built all eight packages but failed
one source-text assertion per distribution, with 5,859 other tests passing and
73 skipped. Two raw generated stdout files had `.txt` names and contained
checkmarks. Their retained destinations are now `npm-ci.log` and
`production-build.log`; their bytes and hashes are unchanged.

The [original failure receipts](integration/report-initial/README.md) remain,
and an [explicit filename map](integration/bondor-desktop/ARTIFACT_PATHS.json)
preserves the connection to the unchanged raw CI result and artifact index.
No test or policy exemption changed. The actual failed guard, existing package
guards, file hashes and local links are checked for this append in
[PACKAGE_VALIDATION.json](PACKAGE_VALIDATION.json). Fresh full report CI follows
publication; no later report pass is claimed in this source snapshot.

## Qualification boundaries

The [camera reuse and navigation decision record](perception/CAMERA_NAV_DECISIONS.md)
explains the proposed mixed mono/color front pair with a color camera moved
downward. That arrangement can reuse the declared three units; retaining a
matched color front pair while adding downward color needs another color unit.
Neither arrangement has been qualified on the assembled vehicle. The record
also distinguishes trigger timing from color, current MJPG/YUYV support from
unimplemented native GREY/Bayer decoding, and pressure depth from floor height.

No artifact here reads the identities of the installed Kutum, cameras, board
or ESCs from the assembled vehicle. No job measures trigger voltage/skew,
actual exposure timing, MCU worst-case scheduling, physical stop response,
signed thrust/reversal, power transients, buoyancy/inertia or water trajectories.
The final three-camera/Hailo mission graph, sustained full-load age and wet
stereo/depth accuracy also remain unmeasured.

The capture-role work does not complete the downward colored-drum task with a
monochrome camera, tracked in [#517](https://github.com/fh1m/mongla_ws/issues/517).
The separate prerequisite repair addresses the sequence-admission part of
[#518](https://github.com/fh1m/mongla_ws/issues/518); its boolean/typed evidence,
consumed-observation provenance and independent measured whole-hull crossing
requirements remain open alongside physical acceptance.

The desktop and compiler outcomes resolve software execution and build gaps
that were feasible to close remotely. They do not certify the assembled AUV or
prove that every ecosystem defect has been found. Source findings, remaining
operational defects and physical acceptance work remain separately traceable
in the [main package index](README.md).
