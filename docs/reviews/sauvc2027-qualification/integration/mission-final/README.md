# Final mission follow-up ROS result

The separate [mission PR #542](https://github.com/fh1m/mongla_ws/pull/542)
passed full ROS on both Humble and Jazzy in
[run 46517683831](https://github.com/fh1m/mongla_ws/actions/runs/46517683831).
Each job built all **eight packages** and reported **6,564 passed,
81 skipped and 1,188 warnings**.

- Published head: `dbc61f00834e5c7dd194dc7eceac61355689df18`.
- Actual test merge: `4018b1f077d694383b92ea6ffb562559d5030f5d`.
- Base, host PR #536: `0748fc892562401793a89ea9bfab78ff73fef33f`.
- Shared head/test-merge tree: `24178f06b83ea95f5b0aa4d617c11d455884e4d0`.

| Distribution | Actual job | Reported test time |
|---|---|---|
| Humble | [142197616466](https://github.com/fh1m/mongla_ws/actions/runs/46517683831/job/142197616466) | 558.26 s |
| Jazzy | [142197615817](https://github.com/fh1m/mongla_ws/actions/runs/46517683831/job/142197615817) | 480.53 s |

The [workflow-contract run](https://github.com/fh1m/mongla_ws/actions/runs/46517683859)
also passed. The
[repository-integrity run](https://github.com/fh1m/mongla_ws/actions/runs/46517683837)
passed 410 tests at this same source. Counts across these runs and the selected
local suites overlap; they are not added as independent coverage.

## Compact immutable receipts

- [Full ROS result and original log hashes](pr542-ros-ci-result.json).
- [Actual source binding](pr542-initial-ci-source.json).
- [Verbatim checkout/build/result excerpts](pr542-ros-ci-extract.log).
- [Workflow and integrity outcomes](pr542-aux-ci-result.json).

The complete four job logs were checked against their recorded hashes and byte
lengths before packaging. Their compact receipts and original job links are
retained here. Earlier [mission source tests and scope snapshots](../mission-prerequisite/README.md)
keep their original identities; this later ROS outcome is separately bound to
the published combined head above.

This passes the software build/regression gates for the narrow navigation
prerequisite repair and trigger-registry prose correction. The boolean API,
internal vision DSL failure/blind-transit policies, typed evidence tiers,
consumed-observation provenance and independent measured whole-hull passage
remain open. No installed hardware, trigger exposure or physical mission
performance is established by these jobs.
