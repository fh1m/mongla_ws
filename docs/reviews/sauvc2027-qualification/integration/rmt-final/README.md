# Final seven-entry compiler matrix

All seven entries in [run 46512118876](https://github.com/fh1m/mongla_ws/actions/runs/46512118876)
passed at PR #535 head `5cc6209ce0628679da18778196818ccd2deb78ea`, tested as
merge `234c6d0cdfeebcbe1d6ee468972e235d2bd18073`. This final run includes the
main cold-zero patch. [RUN_CONTEXT.json](RUN_CONTEXT.json) records the mapping;
[VERIFIED_BUILDS.json](VERIFIED_BUILDS.json) preserves the parent audit's image
hash verification for every artifact.

| Variant | Backend | Source tree | Retained records | Original artifact |
|---|---|---|---|---|
| candidate-recovered | `esp32doit-devkit-v1` | `731ca3cf4667d4cd74e32df34abaacbd17205aef` | [result](15423960126/result.json), [packages](15423960126/resolved-packages.txt), [verification](15423960126/verified-artifact.json), [native tests](15423960126/native-tests.txt) | [15423960126](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15423960126) |
| candidate-main | `esp32-rmt` | `58186a2241d6e2a52ce6448150909f9ecaae7b0e` | [result](15423742189/result.json), [packages](15423742189/resolved-packages.txt), [verification](15423742189/verified-artifact.json), [native tests](15423742189/native-tests.txt) | [15423742189](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15423742189) |
| bridge | `groundstation-esp32` | `6da61651997827ddbcd786c8d7902fd77b29ca4f` | [result](15422853347/result.json), [packages](15422853347/resolved-packages.txt), [verification](15422853347/verified-artifact.json) | [15422853347](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15422853347) |
| recovered | `esp32-rmt` | `be28b32eec105c75a2f54e63e4ededd31e5065cf` | [result](15422533893/result.json), [packages](15422533893/resolved-packages.txt), [verification](15422533893/verified-artifact.json) | [15422533893](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15422533893) |
| candidate-recovered | `esp32-rmt` | `731ca3cf4667d4cd74e32df34abaacbd17205aef` | [result](15422348502/result.json), [packages](15422348502/resolved-packages.txt), [verification](15422348502/verified-artifact.json), [native tests](15422348502/native-tests.txt) | [15422348502](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15422348502) |
| main | `esp32-rmt` | `2b9e0b4309686d6c6d6501cc1cd6b439c0e98ef2` | [result](15422203583/result.json), [packages](15422203583/resolved-packages.txt), [verification](15422203583/verified-artifact.json) | [15422203583](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15422203583) |
| candidate-main | `esp32doit-devkit-v1` | `58186a2241d6e2a52ce6448150909f9ecaae7b0e` | [result](15421864615/result.json), [packages](15421864615/resolved-packages.txt), [verification](15421864615/verified-artifact.json), [native tests](15421864615/native-tests.txt) | [15421864615](https://github.com/fh1m/mongla_ws/actions/runs/46512118876/artifacts/15421864615) |

Each retained result records compiler exit zero, selected backend symbols and
ELF/BIN/MAP byte sizes and hashes. The parent audit downloaded those images and
verified their bytes against the recorded values. The ZIP archives, images and
duplicate large compiler/symbol transcripts are not duplicated here; the original
artifact links identify them. Four composed-candidate entries also passed their
native regressions. These are repeated executions of overlapping behavioral
cases, not four independent test collections.

The default `esp32doit-devkit-v1` ESP32 image uses the Pico transport backend;
this matrix does not build the separate Pico microcontroller firmware. The
`groundstation-esp32` bridge build is from the pinned ground-station base and
checks the LoRa target. It does not establish radio throughput or packet delivery.

The final main source tree `58186a2241d6e2a52ce6448150909f9ecaae7b0e` includes
`cold-zero-main.patch`. The final recovered source tree is
`731ca3cf4667d4cd74e32df34abaacbd17205aef`. The earlier matrix is kept separately
as [intermediate evidence](../rmt-expanded/README.md); its older main source tree
is not reassigned to this result.

No image was flashed and no physical MCU timing, trigger waveform, stop response,
installed identity, ESC behavior or water performance is established by this
compiler matrix. See [FINAL_RESULTS.md](../../FINAL_RESULTS.md) for the combined
software results and remaining qualifications.
