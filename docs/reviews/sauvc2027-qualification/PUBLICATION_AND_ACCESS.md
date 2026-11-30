# Publication and organization access

This is a publication snapshot from **30 November 2026 UTC / 1 December 2026
Asia/Dhaka**. The [machine-readable readback](integration/publication/STATUS.json)
identifies the observed PR heads, states and verification route. Earlier raw
reports retain the access limitations that applied when they were written.

## The signed-in organization route works

The canonical organization is [Compasless](https://github.com/Compasless).
The parent audit inspected its signed-in People page and confirmed `fh1m` as an
**Owner**. That account then successfully created and read back canonical issues,
comments, branch/file commits and a native draft PR.

The proof of native code publication is
[Compasless/srot-esc-firmware PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2),
on `audit/assembler-provenance-20261201`, at exact head
`62f9bc0bce89b001d69ad8a58e2ff92a89b39e1a`. Independent connector readback
confirms that it is open, draft and unmerged, with two changed files.

The GitHub connector is a separate authorization route. Earlier branch-creation
attempts returned `403 Resource not accessible by integration`. A fresh
collaborator-permission read also returned that integration error, while PR,
issue and comment reads succeeded. These API restrictions do not negate the
user's organization role or the successful signed-in publications. No new write
probe or permission change was performed for this snapshot.

## Canonical issues and comments now published

| Repository | Published records | Scope |
|---|---|---|
| `Compasless/srot-control-board` | [#85](https://github.com/Compasless/srot-control-board/issues/85), [#86](https://github.com/Compasless/srot-control-board/issues/86), update to [PR #75](https://github.com/Compasless/srot-control-board/pull/75) | RMT admission/error handling, calibration lock-miss polarity, and output freshness/permission follow-up |
| `Compasless/srot-esc-firmware` | [#1](https://github.com/Compasless/srot-esc-firmware/issues/1), native draft [PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2) | Correct attribution of a caller-supplied assembler executable |
| `Compasless/srot-ground-station` | [#1](https://github.com/Compasless/srot-ground-station/issues/1), [#5](https://github.com/Compasless/srot-ground-station/issues/5), [#6](https://github.com/Compasless/srot-ground-station/issues/6#issuecomment-7292006143), [#8](https://github.com/Compasless/srot-ground-station/issues/8), [#9](https://github.com/Compasless/srot-ground-station/issues/9), [#10](https://github.com/Compasless/srot-ground-station/issues/10), [#13](https://github.com/Compasless/srot-ground-station/issues/13), [#15](https://github.com/Compasless/srot-ground-station/issues/15), new [#16](https://github.com/Compasless/srot-ground-station/issues/16) | Bench persistence correction, session/source/cancellation defects, actual desktop/bridge CI, remaining limitations and occupied UDP port ownership |

The actual [Bondor #6 CI comment](https://github.com/Compasless/srot-ground-station/issues/6#issuecomment-7292006143)
was independently read back. Its exact body and comment identity are retained
in [bondor-6-comment.json](integration/publication/bondor-6-comment.json).
The earlier local build-only draft in the raw Bondor report is historical.
Mongla fallback issues [#525](https://github.com/fh1m/mongla_ws/issues/525) and
[#526](https://github.com/fh1m/mongla_ws/issues/526) now link the corresponding
canonical board and ESC owners.

## Review branches remain review branches

| PR | State at readback | Exact head |
|---|---|---|
| [Mongla #534: original deep audit](https://github.com/fh1m/mongla_ws/pull/534) | Open draft, unmerged | `5a4d5533c5e6e3d03e8183e14c8019f3c4820888` |
| [Mongla #535: compiler and Bondor execution](https://github.com/fh1m/mongla_ws/pull/535) | Open draft, unmerged | `5cc6209ce0628679da18778196818ccd2deb78ea` |
| [Mongla #536: native host integration](https://github.com/fh1m/mongla_ws/pull/536) | Open draft, unmerged; final full ROS passed on both distributions | `0748fc892562401793a89ea9bfab78ff73fef33f` |
| [Mongla #541: this qualification follow-up](https://github.com/fh1m/mongla_ws/pull/541) | Open draft, unmerged; initial publication snapshot | `5703eb33374679fc6a3c701baa53d4d2bca8766e` |
| [Mongla #542: navigation prerequisite follow-up](https://github.com/fh1m/mongla_ws/pull/542) | Open draft, unmerged; full ROS and auxiliary gates passed; stacked on #536 | `dbc61f00834e5c7dd194dc7eceac61355689df18` |
| [Board #75: existing safety proposal](https://github.com/Compasless/srot-control-board/pull/75) | Open, unmerged; API reports `mergeable: false` | `69701666b1ee44bd8a4d5161ab768350afa4813d` |
| [ESC #2: native provenance correction](https://github.com/Compasless/srot-esc-firmware/pull/2) | Open draft, unmerged | `62f9bc0bce89b001d69ad8a58e2ff92a89b39e1a` |

Board PR #75 therefore still needs reconciliation before merge. Posting a
follow-up comment does not integrate the newer transfer patches into that PR.
The executable Bondor and board follow-up patches remain reviewable in Mongla
PR #535; successful compiler and desktop jobs do not make them canonical main
or installed firmware.

ESC PR #2 changes only `tools/build.py` and
`tests/test_build_provenance.py`. Its supplemental
[37-test record](firmware/supplemental/esc-provenance-native-tests.log),
[source/hash/result metadata](firmware/supplemental/esc-provenance-native-result.json)
and [PR description](firmware/supplemental/ESC_PROVENANCE_PR.md) are preserved.
The [native publication verification](firmware/supplemental/esc-provenance-native-publication-verification.json)
confirms both published files match the tested candidate byte-for-byte and
canonical main remains `35ba14dc82552187a7e480828ea9adf29e3837b0`.
That local rerun did not rebuild all ESC targets or operate hardware. The later
native [CI run 46515470623](https://github.com/Compasless/srot-esc-firmware/actions/runs/46515470623)
has now passed both 37-test platform jobs and a fresh native Windows build of
all 1,008 targets. The downloaded artifact's 1,008 HEX digests and actual
assembler provenance were independently verified; see the
[final native ESC receipts](firmware/supplemental/README.md).
The earlier local/pending snapshots and original 31-record firmware deliverable
manifest remain unchanged.

Current CI outcomes are recorded separately in
[FINAL_RESULTS.md](FINAL_RESULTS.md) and the
[ROS follow-up receipts](integration/ros-follow-up/README.md). No merge,
main-branch update, flashing or physical actuation is claimed by this publication
snapshot.
