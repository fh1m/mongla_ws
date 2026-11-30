# Initial native host ROS failures

Historical first-run evidence: the subsequent full ROS run also failed.
See [follow-up receipts](../ros-follow-up/README.md) for its three layout-source
discovery failures per distribution. The later
[final host run](../host-final/README.md) passed both distributions.

Both jobs in [run 46510477371](https://github.com/fh1m/mongla_ws/actions/runs/46510477371)
failed at PR #536 head `cb789c87e6840369af09492ca4b6b6efc034212a` and tested
merge `e34692f9b3c3cc76cee6fed445101fa934d1d201`. Each reported **2 failed,
6,552 passed, 81 skipped and 1,188 warnings**, with process exit code 1.
The correction is now published; the full ROS retry is pending at this evidence cutoff.

| ROS distribution | Actual job | Preserved failure excerpt | Runtime |
|---|---|---|---|
| Jazzy | [142172123234](https://github.com/fh1m/mongla_ws/actions/runs/46510477371/job/142172123234) | [Jazzy excerpt](jazzy-job-142172123234-excerpt.txt) | 460.21 s |
| Humble | [142172123649](https://github.com/fh1m/mongla_ws/actions/runs/46510477371/job/142172123649) | [Humble excerpt](humble-job-142172123649-excerpt.txt) | 539.17 s |

The failures are:

- `mongla_batighor/test/test_views.py::test_every_topic_the_stack_publishes_is_shown_somewhere`:
  the new `{ns}/capture_metadata` diagnostic is missing from the operator-view inventory.
- `mongla_vision/test/test_no_topic_is_published_and_unread.py::test_no_new_published_and_unread_topic`:
  `/capture_metadata` has no listed in-graph reader or explicit human/tool consumer.

The excerpts contain verbatim selected identity, failure and terminal lines.
They are explicitly not the complete logs. [RUN_CONTEXT.json](RUN_CONTEXT.json)
records the full original log byte lengths and SHA-256 hashes, selected inclusive
line ranges, exact source identifiers and original job URLs. This keeps the
failed evidence reviewable without duplicating two bulky install/build logs.

## Published correction and selected local checks

The correction is published at PR #536 head
`ed77f5226ddf752a1e93f0be68809d49afc010d2`. Its tree
`88b96c93aa710f5107c42fefdf6a906820dae6ca` matches local final commit
`4228c1da5c249bd376285b9d8f4dfa625f726f8e`. The Inspect view exposes capture
metadata exactly once for forward, forward-right and downward. The mission
roster is unchanged, and no `NOT_SHOWN` exemption was added.

- Initial consumer correction: [three reproduced failures](capture-consumer-before.txt)
  and [36 passed, one deselected](capture-consumer-after.txt).
- Follow-up right-camera correction: [missing right-camera diagnostic reproduced](capture-right-consumer-before.txt)
  and [36 passed, one deselected](capture-right-consumer-after.txt).

These checks cover the selected views/layout and topic-wiring files. One
demand-caption case imports the ROS overlay and was left to full ROS CI;
no ROS imports were mocked for these local checks. The two local executions
overlap and are not 72 independent cases. The full ROS retry remains pending.

The separate PR #535 full ROS run
[46512118830](https://github.com/fh1m/mongla_ws/actions/runs/46512118830) was still
pending at this cutoff. It tests the compiler/tooling branch; its result cannot
replace the PR #536 native host gate. No ROS outcome here is a physical vehicle
or water qualification.
