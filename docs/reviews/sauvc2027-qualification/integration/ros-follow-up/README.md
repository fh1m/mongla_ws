# Full ROS follow-up receipts

Historical progression: the later native host run now passed on both
distributions. See [final host receipts](../host-final/README.md). The failed
results and pending-at-the-time correction record below keep their original
source and cutoff.

These results supersede the pending states in the previous evidence append.
They preserve the distinction between the compiler/tooling branch and the native
host implementation. [RUN_CONTEXT.json](RUN_CONTEXT.json) gives exact heads,
tested merge commits, full-log hashes, byte lengths, selected line ranges and
original job URLs.

## Compiler/tooling PR #535: both distributions passed

[Run 46512118830](https://github.com/fh1m/mongla_ws/actions/runs/46512118830)
passed at head `5cc6209ce0628679da18778196818ccd2deb78ea` and tested merge
`234c6d0cdfeebcbe1d6ee468972e235d2bd18073`. Each job reported **6,227 passed,
80 skipped and 1,188 warnings**:

- [Humble job 142177922428](https://github.com/fh1m/mongla_ws/actions/runs/46512118830/job/142177922428),
  [retained excerpt](pr535-humble-job-142177922428-excerpt.txt), 513.14 seconds.
- [Jazzy job 142177923105](https://github.com/fh1m/mongla_ws/actions/runs/46512118830/job/142177923105),
  [retained excerpt](pr535-jazzy-job-142177923105-excerpt.txt), 514.06 seconds.

This is the same PR head as the successful actual Bondor desktop and final
seven-entry firmware matrix. It does not test the separate native host changes
from PR #536.

## Native host PR #536: second full run still failed

After the [initial two failures per distribution](../host-initial-failures/README.md)
and operator-consumer correction,
[run 46513543271](https://github.com/fh1m/mongla_ws/actions/runs/46513543271)
tested head `ed77f5226ddf752a1e93f0be68809d49afc010d2` through merge
`b319524712de77b4ab72d44a3b69272a14d37b56`. Both jobs failed with **3 failed,
6,552 passed, 81 skipped and 1,188 warnings**:

- [Jazzy job 142182943871](https://github.com/fh1m/mongla_ws/actions/runs/46513543271/job/142182943871),
  [failure excerpt](pr536-jazzy-job-142182943871-excerpt.txt), 478.73 seconds.
- [Humble job 142182944261](https://github.com/fh1m/mongla_ws/actions/runs/46513543271/job/142182944261),
  [failure excerpt](pr536-humble-job-142182944261-excerpt.txt), 463.49 seconds.

All three failures are instances of
`test_every_layout_topic_is_published_somewhere` in
`mongla_batighor/test/test_layouts.py`. The static publisher-discovery expression
recognizes templated namespaces for forward and downward cameras but omits
forward-right. It therefore rejects `/mongla/vision/forward_right/capture_metadata`
in `batighor.json`, `batighor_pilot.json` and `inspect.json`.
The failure excerpts preserve the actual expression and assertion.

The preceding 36-test local checks did not include this layout-source discovery
test. Their passing result is retained with its selected scope; it is not
promoted to a full ROS pass. These failures are not hidden, waived, or replaced
by the passing PR #535 jobs.

## Further correction published; fresh full run queued

PR #536 now has head `0748fc892562401793a89ea9bfab78ff73fef33f`.
The parent audit verified that its source tree
`4d3995fbdf0c5f5c79c4cd8b8703b7d0819d77cb` matches local commit
`af9e563217c7b7f7c9b633724e367cea35ff7195`. The one-file correction makes
layout-source discovery recognize configured capture roles through actual
publisher calls. Negative cases still reject missing/renamed publishers,
unconfigured roles and a right-camera semantic detector that is not implemented.

The [before record](capture-layout-discovery-before.txt) preserves the three
reproduced failures. The [after record](capture-layout-discovery-after.txt)
reports **106 passed, one deselected** across the layout discovery, capture-role,
view and topic-wiring tests. The deselected case requires the ROS overlay;
no imports were mocked.

Fresh full ROS [run 46516043308](https://github.com/fh1m/mongla_ws/actions/runs/46516043308)
is queued at this cutoff. Its success is not assumed from the selected local
result. The source/test merge reported by GitHub at readback is
`0a509333cefecd39e9d90f35ef364f7c81305e92`; the final job logs must identify
the checkout actually tested.

All excerpts are explicitly partial records of the complete downloaded logs.
Their original sizes and hashes remain available for later comparison. Neither
ROS outcome establishes installed camera identity, physical trigger alignment,
full-load accelerator performance or vehicle/water qualification.
