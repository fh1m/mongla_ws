# Navigation prerequisite and trigger-status follow-up

This is published as separate draft
[PR #542](https://github.com/fh1m/mongla_ws/pull/542), stacked on native host
PR #536 at `0748fc892562401793a89ea9bfab78ff73fef33f`. The original
mission repair is local commit `1146093a051b25b0b519321319279c6ceef6ec44` on
`af9e563217c7b7f7c9b633724e367cea35ff7195`. The later registry-text correction
is separate commit `7ec356df442cc428e7650d643d06605c04473768`.

Published head `dbc61f00834e5c7dd194dc7eceac61355689df18` matches the local
combined source tree `24178f06b83ea95f5b0aa4d617c11d455884e4d0`. GitHub
reported test merge `4018b1f077d694383b92ea6ffb562559d5030f5d` at readback.
[PUBLICATION.json](PUBLICATION.json) records that mapping. Full ROS
[run 46517683831](https://github.com/fh1m/mongla_ws/actions/runs/46517683831)
now passed both distributions: eight packages built, 6,564 tests passed and
81 skipped each. The [later full ROS receipts](../mission-final/README.md)
retain their exact source independently of the earlier local test selections.

## Bounded mission behavior

The full-run sequencer now consumes its existing boolean navigation result.
A negative result or `TaskAbandoned` prevents target acquisition and optional
flare tasks, returning through the existing surface/disarm cleanup. A positive
note says `estimated crossing` and `not independently verified`.

The [before record](navigation-prerequisite-before.txt) preserves six failing
and eight passing cases. The [after record](navigation-prerequisite-after.txt)
reports 25 passing source tests across full mission, navigation and SROT ports.
The [source harness](run_mission_source_tests.py) imports actual mission and
exception definitions while substituting ROS import/generated-constant
boundaries. It does not launch ROS, an action server or hardware.

Cancellation tests cover exceptions reaching the full-run navigation boundary.
They do not change the vision DSL's internal action-failure mapping or existing
blind-transit policy. The boolean API remains; typed outcomes, consumed
observation provenance and independent whole-hull passage remain open in
[#518](https://github.com/fh1m/mongla_ws/issues/518) and related
[#79](https://github.com/fh1m/mongla_ws/issues/79),
[#516](https://github.com/fh1m/mongla_ws/issues/516) and
[#521](https://github.com/fh1m/mongla_ws/issues/521).

The original [six-file manifest](MANIFEST.json),
[transfer patch](navigation-prerequisite.patch),
[PR description](PR_BODY.md) and
[camera/navigation scope review](FINAL_SCOPE_REVIEW.md) retain their original
source identities.

## Trigger registry wording

The [separate registry supplement](TRIGGER_STATUS_REVIEW.md) corrects stale
source prose about camera trigger capability and the amount of remaining
integration work. The helper stays deferred, and no production caller, trigger
generator or hardware operation is introduced.

Its [manifest](TRIGGER_STATUS_MANIFEST.json),
[patch](trigger-registry.patch) and
[affected-check log](trigger-registry-check.txt) preserve the later source head
and **four passed / seven deselected** result. This supersedes only the stale
registry observation in the original scope review. The earlier mission test
records are not reassigned to the later head.
