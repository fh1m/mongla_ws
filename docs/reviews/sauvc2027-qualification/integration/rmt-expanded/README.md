# Expanded compiler matrix — intermediate evidence

Historical snapshot: the later final matrix, including the main cold-start
correction, has now passed. See [final matrix](../rmt-final/README.md) and
[final software results](../../FINAL_RESULTS.md). The original run scope and
pending-at-the-time statements below are preserved.

All seven entries in [run 46511106600](https://github.com/fh1m/mongla_ws/actions/runs/46511106600) succeeded. The PR head was
`9dc1d6040005402daead67d394b04388e338a082`; the workflow checked out GitHub’s
generated `refs/pull/535/merge` commit
`242eaec6f0ccf434bbc144af45ed54158a9c7895`. The `host_candidate_commit` fields
in the original result records identify that tested merge commit. These are
different identifiers for the PR revision and the source checkout used by CI.

[VERIFIED_BUILDS.json](VERIFIED_BUILDS.json) preserves the parent audit’s download
and image-byte hash verification records. [RUN_CONTEXT.json](RUN_CONTEXT.json)
records the PR/run mapping and original artifact links. Firmware ELF, binary
and map files were downloaded and their hashes checked by the parent audit;
they are deliberately omitted from this source evidence package.

| Variant | Backend | Source tree | Records | Original artifact |
|---|---|---|---|---|
| candidate-recovered | `esp32doit-devkit-v1` | `731ca3cf4667d4cd74e32df34abaacbd17205aef` | [result](15422962355/result.json), [packages](15422962355/resolved-packages.txt), [verification](15422962355/verified-artifact.json), [native tests](15422962355/native-tests.txt) | [15422962355](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422962355) |
| candidate-main | `esp32doit-devkit-v1` | `9cf902c9374c777485194ed43f2d8fd34657f3ec` | [result](15422822371/result.json), [packages](15422822371/resolved-packages.txt), [verification](15422822371/verified-artifact.json), [native tests](15422822371/native-tests.txt) | [15422822371](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422822371) |
| candidate-main | `esp32-rmt` | `9cf902c9374c777485194ed43f2d8fd34657f3ec` | [result](15422712547/result.json), [packages](15422712547/resolved-packages.txt), [verification](15422712547/verified-artifact.json), [native tests](15422712547/native-tests.txt) | [15422712547](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422712547) |
| candidate-recovered | `esp32-rmt` | `731ca3cf4667d4cd74e32df34abaacbd17205aef` | [result](15422697604/result.json), [packages](15422697604/resolved-packages.txt), [verification](15422697604/verified-artifact.json), [native tests](15422697604/native-tests.txt) | [15422697604](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422697604) |
| main | `esp32-rmt` | `2b9e0b4309686d6c6d6501cc1cd6b439c0e98ef2` | [result](15422172791/result.json), [packages](15422172791/resolved-packages.txt), [verification](15422172791/verified-artifact.json) | [15422172791](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422172791) |
| recovered | `esp32-rmt` | `be28b32eec105c75a2f54e63e4ededd31e5065cf` | [result](15422122849/result.json), [packages](15422122849/resolved-packages.txt), [verification](15422122849/verified-artifact.json) | [15422122849](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15422122849) |
| bridge | `groundstation-esp32` | `6da61651997827ddbcd786c8d7902fd77b29ca4f` | [result](15421644013/result.json), [packages](15421644013/resolved-packages.txt), [verification](15421644013/verified-artifact.json) | [15421644013](https://github.com/fh1m/mongla_ws/actions/runs/46511106600/artifacts/15421644013) |

The composed main tree `9cf902c9374c777485194ed43f2d8fd34657f3ec` predates
`cold-zero-main.patch`. The final main composition is
`58186a2241d6e2a52ce6448150909f9ecaae7b0e` and requires a later compiler result.
The recovered candidate tree `731ca3cf4667d4cd74e32df34abaacbd17205aef` is unchanged.
The bridge entry compiles `groundstation-esp32` from the recorded Bondor base;
it does not execute or validate the Bondor desktop UI revision.

Native tests run for the four composed-candidate entries. The repeated matrix
executions overlap; they are not four independent collections of behavioral cases.
The default ESP32 image uses the Pico transport backend; this is not a new build
of the Pico microcontroller firmware. Compiler and linked-symbol transcripts remain
in the original artifacts, alongside the images and the retained compact records.

**Final expanded CI for later sources is pending.** Nothing in these records
measures electrical pulses, installed firmware identity, MCU timing, motor
stopping, radio behavior, or water performance.
