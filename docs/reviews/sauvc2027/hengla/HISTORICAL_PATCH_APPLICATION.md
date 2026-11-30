# Local PR review package — Mongla / SROT / Hengla

These are uncommitted local changes prepared under the author's **never push** instruction.
No remote branch, code PR, commit, merge, flash or deployment was created. GitHub issue
publication was authorized separately. All 73 audit issues remain open.

## Exact bases and coherent application

- Mongla: `b112893ee5ae35587038a8e892e27bb26b6c735c`
- SROT/Hengla: `db3004740a2a509f9cf39f7a74219f4a6fff8eae`

| Patch | Repository | Files | Dependency |
|---|---|---:|---|
| `01-control-runtime.patch` | Mongla | 70 | Manager admission API in 03; firmware behavior 15 in 04 |
| `02-vision-localization.patch` | Mongla | 71 | DetectionFrame/HeadingAnchor and consumers in 03 |
| `03-autonomy-interfaces.patch` | Mongla | 77 | Control APIs in 01 and vision producers in 02 |
| `04-hengla-runtime.patch` | SROT/Hengla | 64 | Host revision/result contract in 01 |

The three Mongla patches have disjoint paths and were applied together to a fresh
detached checkout at the pinned base. All 218 resulting files match their reviewed
source hashes. The firmware patch was checked against its pinned base. The JSON
file beside each canonical patch records its SHA256 and every resulting file hash.
The alternative patches under `audit_next/firmware` are review slices already
included in 04; do not apply them again.

For author review, use clean local checkouts at the exact bases. In the Mongla
checkout, first run `git apply --check` for the three canonical host patches, then
apply 01, 02 and 03 together. In the board checkout, check and apply 04. Inspect
`git diff --check` and the complete diff. There is no commit, push, flash or deploy
step in this package. A patch check only establishes source applicability.

Do not deploy a mixed message graph: DetectionFrame and HeadingAnchor are a
coordinated schema migration. Host minimum/known and firmware behavior revisions
are **15**; parameter defaults remain **4**. No gain or physical calibration was
invented or reset.

## Proposed PR 1 — Preserve command authority through cancellation and cleanup

### Problem

The old host command lifecycle could revive canceled work, send delayed STOP after
a newer SURFACE, or leave an accepted move active after an exception. Payload
failures could lose uncertainty before reaching the mission caller. Standalone
tools lacked a continuously owned receive/heartbeat loop through cleanup.

### Change and resulting behavior

The facade captures immutable cancellation context, manager admission revocation
is permanent, and FC writes recheck authorization after acquiring the TX lock.
Safety signaling is atomic with current manager ownership. A local SURFACE intent
protects against obsolete automatic cleanup while deliberate new mode requests
remain possible. MOVE exceptions attempt guarded STOP and preserve the original
exception. Payload activation refreshes role evidence, validates selectors and
distinguishes not-sent, uncertain ON and unconfirmed OFF; the DSL preserves these
outcomes and prevents automatic repeats of a potentially spent channel.

The shared standalone transport owns one receiver and periodic heartbeat until
cleanup finishes. Bench procedures require confirmed final state. Calibration
and telemetry use finite values and monotonic receipt evidence. Kutum backup,
activation rollback, calibration provenance, mDNS selection and literal private
Netplan serialization are corrected. INDI/inertia diagnostic arithmetic and the
misleading passive-drag/RPM instructions are corrected separately from tuning.

### Validation and limits

The combined control suite reports **1,434 passed, 14 skipped, 1 deselected**;
three more real-ROS-only cases are explicitly ignored. The three independent
admission/async payload counterprobes and 25 focused safety checks pass. The
remaining skips and all fixture boundaries are recorded in the report. ACKs
still do not provide electrical or mechanical payload readback. Serial OS-write
blocking and full request-ID correlation remain outside this change.

Suggested review slices: admission/TX; movement/bench cleanup; payload truth;
transport and telemetry; Kutum/tool lifecycle; diagnostic physical units. Shared
files require coordinated review; the canonical patch is the coherent delivery.

## Proposed PR 2 — Preserve capture identity and qualify geometry

### Problem

Out-of-order inference could place old model evidence in new caches. Capture age,
heading replay and range semantics could authorize actions on stale or incorrect
state. Arbitrary reference-image pixels were treated as Euclidean target points,
making oblique targets appear square to the firing gate.

### Change and resulting behavior

DetectionFrame carries producer, generation, model, capture and observation/reset
state through every relevant producer and consumer. Derived geometry retains
identity; resets revoke caches; a negative current pose clears old positive
support. Snapshot banks remain usable for tracking but supply no metric plane
authority. Measured-coordinate positive controls retain PnP capability.

HeadingAnchor carries capture-paired yaw with volatile delivery. Replay preserves
auxiliary reference state and surveyed positions. Tool projection uses explicit
camera Z; prop/survey geometry uses horizontal radial range. Flow fallbacks use
rectified coordinates. FOLLOW advances LK after a single distinct detector seed.
Camera identity, sharpness parsing, holdout refusal and Hailo export provenance
are corrected. ClockMap's extra epoch guard is isolated library hardening because
the current manager writer is serialized.

### Validation and limits

The combined synthetic reference-to-fire chain refuses unqualified 0/30/45-degree
snapshots; measured geometry controls solve correctly. Off-axis tool reprojection
error falls from 11.9887 px to numerical roundoff in the explicit fixture.
Focused estimator/vision runs, all 64 changed Python compilations and the 39-endpoint
inventory pass. No model weights, native Hailo jobs, real camera or DDS graph were
executed. A qualified reference enrollment workflow still needs measured data.

See `audit_next/vision/pr_descriptions.md` for smaller review groups.

## Proposed PR 3 — Make mission and operator outcomes trustworthy

### Problem

Mission cleanup could claim success after failed disarm. Delayed acceptance could
outlive an operator lease. Anonymous browser input inherited someone else's pilot
identity. Arrival-time promotion made old perception/localization look current,
and distance measurement left detectors paused behind a cached live-camera name.

### Change and resulting behavior

Manager ownership is admission-based, explicit revocation crosses the facade/TX
boundary, and normal completion does not cancel already admitted payload work.
Mission cleanup retains truthful failure/keepalive behavior. Direct and vision
payload uncertainty survives the client exception/result path. Named operator
commands retain their seat policy; anonymous movement is refused and removed
from eight shipped layouts. Emergency access remains available.

Interfaces and all downstream consumers migrate with vision. Capture-time checks,
bounded localization freshness, camera restoration, sticky invalid distance,
clock-epoch queue resets and detector health are corrected. Launch parameter files
have private lifetimes across respawn, and direct launch dependencies are declared.

### Validation and limits

The latest ownership/gate run reports 26 passes. Four final composed-source probes
cover localization, camera restoration, operator policy and five actual
client-to-DSL payload cases. They use explicit transport/message fixtures; real
ROSIDL generation, callback scheduling, action terminal transitions and DDS/QoS
must be validated on the intended ROS image.

See `audit_next/autonomy/proposed_prs.md` for eight dependent review groups.

## Proposed PR 4 — Restore firmware output and operation-result invariants

### Problem

Firmware could retain test output after disarm, transmit an unbuilt cold stop
frame, mis-transfer integral effort, report incomplete motor detection as success,
race shared persistence, or keep power ON after an unreadable encoder.

### Change and resulting behavior

The patch applies MS5837 compensation correctly; latches power OFF on invalid
encoder reads; gives disarm final output precedence; constructs initial stop
frames; conserves integral output during CoB transfer; validates actuator selectors;
and preserves explicit movement/detect terminal results. A bounded inbox gives
Task_MAVLink command/NVS ownership, keeping original receive time and peer identity.
Mission transfer replies go to their requester. Behavior revision 15 binds the
companion result contract without resetting parameter defaults.

### Validation and limits

Ten actual-source host behavioral families pass, and five applicable baseline
fixtures fail on their intended assertions. Both PICO/RMT syntax selections pass
for changed complete units. MS5837 improves from 7/9 failing temperature fixtures
to 9/9 passing. No target build, scheduling analysis, waveform capture, electrical
power isolation or water test was performed.

Existing stale-control-output, queued-arming/calibration admission, flash blackout,
coherent live configuration and physical allocation/RPM issues remain open. See
`audit_next/firmware/proposed_PR.md` and `design_review.md` for exact boundaries.

## Required author-controlled validation before use

1. Build all generated host interfaces/dependents together; validate the live
   ROS graph and cancellation/reset/restart transitions.
2. Build/link ESP32 main, Pico and second-board targets with the actual pinned
   toolchains/libraries and inspect their target warnings and resource budgets.
3. Measure sensor/control/output age and worst-case delays under camera load,
   telemetry and explicit flash writes. Resolve the open stale-output/admission
   safety issues before treating heartbeat continuity as control health.
4. Verify wiring, physical kill, motor mapping, payload deenergization and fresh
   sensor behavior on the author's controlled bench; then perform bounded wet
   validation with measured geometry, thrust, optics and timing.

The report's issue ledger and raw evidence preserve unsuccessful baselines and
intermediate integration failures. Earlier failure logs are not silently deleted
or counted as final failures after the corresponding repair and final replay.
