# Final native host ROS result

[PR #536](https://github.com/fh1m/mongla_ws/pull/536) passed full ROS on both
Humble and Jazzy in
[run 46516043308](https://github.com/fh1m/mongla_ws/actions/runs/46516043308).
Both jobs reported **6,556 passed, 81 skipped and 1,188 warnings**.

- Published head: `0748fc892562401793a89ea9bfab78ff73fef33f`.
- Actual tested merge: `0a509333cefecd39e9d90f35ef364f7c81305e92`.
- Base: `c01a27c9e1266a9216501e36adf1de88f72cd24a`.

| Distribution | Job | Retained source/result excerpt | Reported test time |
|---|---|---|---|
| Jazzy | [142191782055](https://github.com/fh1m/mongla_ws/actions/runs/46516043308/job/142191782055) | [Jazzy receipt](jazzy-job-142191782055-excerpt.txt) | 478.49 s |
| Humble | [142191782743](https://github.com/fh1m/mongla_ws/actions/runs/46516043308/job/142191782743) | [Humble receipt](humble-job-142191782743-excerpt.txt) | 487.63 s |

The [workflow-contract run](https://github.com/fh1m/mongla_ws/actions/runs/46516043285)
and [integrity run](https://github.com/fh1m/mongla_ws/actions/runs/46516043230)
also succeeded at this head. [RUN_CONTEXT.json](RUN_CONTEXT.json) records the
source identifiers, original complete-log byte sizes/hashes, selected line
ranges, job URLs and gate conclusions.

The [first failed run](../host-initial-failures/README.md) and
[second failed run](../ros-follow-up/README.md) remain preserved. Their respective
two and three failures per distribution are not rewritten as passes. The final
success belongs to the later published source above.

This verifies the native host branch's software regression gate. It does not
measure the final three-camera/Hailo workload or qualify installed hardware,
trigger exposure, thrust or water operation. The separately stacked mission
[PR #542](https://github.com/fh1m/mongla_ws/pull/542) has its own source and CI
record; its changes are not included in this result.
