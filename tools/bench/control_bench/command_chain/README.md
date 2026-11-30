# Command-chain proposals and native target qualification

These are two narrow native-repository proposals carried here for review and CI
because this session's GitHub integration returned HTTP 403 on canonical writes
and its browser was signed out. The account's organization ownership does not
grant the integration that missing access. **Neither proposal is published to
its canonical repository or deployed by this transfer.**

| Proposal | Exact source commit | Candidate tree | Native regression |
|---|---|---|---|
| Board: preserve first flare-order receive time across identical retries | `dece2dee484a228ece4954220fc2f16bcddeb5ca` | `a3ead66b0fd330355d09d2e72f1090f4964e840f` | 11 families, including nine flare assertions |
| Bridge: sample slot clock after draining USB | `8a61ecf8d3c4f7b0359a957b7f800069e82f3c59` | `378feed1725c9a86e6936ae03601e7183a87ebc0` | Five actual-loop clock schedules |

`manifest.json` is the machine-readable source/patch/tree contract. The `.patch`
files are full, byte-exact Git diffs, including each native proposal's tests,
documentation and native repository workflow. Candidate commit IDs identify the
prepared local commits; they do not assert those commits exist on GitHub.
`publication.json` contains the intended canonical branch names, PR titles and
bodies, plus the unsubmitted Bondor #9 residual comment.

## What changes

The board previously renewed an old order's timestamp on an identical retry and
used dispatch time rather than receive time. The proposal keeps the first
timestamp for identical digits/nonce, acknowledges valid retries, and permits an
intentional new nonce. It does not authenticate replay, prevent a different
older nonce replacing the latch, or make ACKs carry the nonce. Host coherent
triplet admission is separate work.

The bridge took its decision clock before parsing USB. Crossing a clock tick
made unsigned source age wrap, dropping the current uplink opportunity even
when DISARM had just arrived. The proposal samples after USB draining. Queue
expiry and stop priority remain separate work under Bondor #7.

Baseline regressions fail: five of the nine new board assertions and two of the
five bridge schedules. The proposed native trees pass those cases. They use
actual production source with clock/I/O boundary shims; they do not measure
physical trigger timing, radio delivery, motor stop response or water behavior.

## Reconstruct and test

From the host repository root, with Git, Python and a native C++ compiler:

```bash
python3 tools/ci/build_command_chain_candidate.py board --destination /tmp/mongla-board-candidate --evidence /tmp/mongla-board-evidence
python3 tools/ci/build_command_chain_candidate.py bridge --destination /tmp/mongla-bridge-candidate --evidence /tmp/mongla-bridge-evidence
```

Use new destination directories; existing work is refused. `--source` may point
to a local read-only Git object mirror for offline reconstruction. The source
mirror is never patched or reset. The result's `HEAD` remains the pinned base,
and its index holds the verified proposed tree. The builder records that
distinction in `candidate.json`, then compiles/runs the native regression.

The separate `.github/workflows/command-chain.yml` gate proves manifest
mutations fail, runs the native regressions, and compiles all three targets:

| Candidate | PlatformIO target | Link evidence |
|---|---|---|
| Board | `esp32doit-devkit-v1` | ESP32 image using the Pico link backend |
| Board | `esp32-rmt` | ESP32 image using the on-board RMT backend |
| Bridge | `groundstation-esp32` | ESP32-C3 image with the LoRa implementation |

The RP2350 image and second-board image are outside these changes. CI pins
PlatformIO 6.2.0 and the reviewed checkout/artifact actions, records the checked
host source, exact native source/tree, package resolution and image hashes, and
retains raw logs plus ELF/BIN/map for 30 days. It never flashes. Target build
success must be read from the resulting Actions run; it is not implied by native
regression success.

## Canonical transfer

Create each intended review branch at its manifest's **exact base commit**,
apply the corresponding patch, verify `git write-tree` equals `result_tree`,
then commit and open that candidate's draft PR. Review the current canonical
main's intervening changes through the normal PR merge. Do not paste older
whole-file content onto an advancing main branch.

At this transfer's preflight, board main `c7fecbe81f42f675d365564939b75ca68e43bb14`
merged cleanly with the board candidate in a local merge-tree check; bridge main
remained at its pinned base. That observation is dated source evidence, not a
guarantee about later upstream commits. The original canonical drafts remain
the intended delivery; merging this host transfer does not install native fixes.
