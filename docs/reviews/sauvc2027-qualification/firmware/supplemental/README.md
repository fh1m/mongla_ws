# Native ESC provenance proposal and final CI

The native [ESC draft PR #2](https://github.com/Compasless/srot-esc-firmware/pull/2)
has now passed its own
[CI run 46515470623](https://github.com/Compasless/srot-esc-firmware/actions/runs/46515470623),
including a fresh native Windows build of all **1,008 targets**. The downloaded
artifact's 1,008 HEX files match both its manifest and checksum list.
This supersedes the earlier pending native CI state for the exact source below;
the earlier raw records remain unchanged.

## Source and execution identity

| Identifier | Value |
|---|---|
| Canonical base/main at publication | `35ba14dc82552187a7e480828ea9adf29e3837b0` |
| PR head | `62f9bc0bce89b001d69ad8a58e2ff92a89b39e1a` |
| Actual CI checkout, GitHub test merge | `5867e275dff2b08b3278ba9e80ce7245db8e09e6` |
| Shared head/checkout source tree | `4e95ad3974598b02090ce1ad8631dd8621c9a875` |
| Native CI artifact | [15425112282](https://github.com/Compasless/srot-esc-firmware/actions/runs/46515470623/artifacts/15425112282) |

Both Ubuntu and Windows jobs passed the same **37 unit tests**. Those are
repeated executions of one suite, not 74 independent cases. The Windows build
executed `python tools/build.py --all --output build/release` using the verified
native Windows assembler bootstrap, with no external `--assembler` override.
The build and both test jobs completed successfully.

The firmware reviewer downloaded the resulting artifact and independently
verified the artifact digest, both ZIP CRCs, the standalone/packaged manifest
and checksum equality, all 1,008 HEX digests, and the recorded source/build-tool
hashes against the tested commit. The recorded ASEM archive and actual
`ASEMW.EXE` entrypoint hashes also match the original author's pinned
distribution. This validates the new build's provenance data; it does not
rewrite the original audit's incorrectly attributed baseline manifest.

## Immutable receipts

| Record | Scope |
|---|---|
| [Native CI result](esc-provenance-native-ci-result.json) | Three successful jobs, commands, source identity, artifact metadata and evidence hashes |
| [CI source identity](esc-provenance-native-ci-source.json) | Actual checkout/head trees and parents |
| [Unit-test extracts](esc-provenance-native-ci-test-extract.log) | Actual Ubuntu and Windows checkouts and 37-test outcomes |
| [Build/upload extracts](esc-provenance-native-ci-build-extract.log) | Native Windows all-target build and artifact upload |
| [Downloaded artifact verification](esc-provenance-native-artifact-verification.json) | Exact archive/manifest/toolchain hashes and all 1,008 image digests |
| [Earlier local test log](esc-provenance-native-tests.log) | Original local 37-test rerun |
| [Earlier local result](esc-provenance-native-result.json) | Tested files/hashes; no all-target build in that local invocation |
| [Earlier publication verification](esc-provenance-native-publication-verification.json) | Two remote files match the local candidate, main unchanged, CI still running at that earlier observation |
| [Original PR description](ESC_PROVENANCE_PR.md) | Bounded two-file change and intended behavior |

Only these compact source records are packaged here. The original
31-record firmware deliverable manifest is preserved separately and unchanged.
Downloaded executable/image archives are not committed to the documentation
package. No ESC was identified in the assembled vehicle, flashed, energized
or physically qualified by these jobs.
