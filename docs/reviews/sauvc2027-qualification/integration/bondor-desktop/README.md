# Bondor actual desktop CI evidence

[Run 46512118978](https://github.com/fh1m/mongla_ws/actions/runs/46512118978)
passed install, typecheck, production build, the same 15 behavioral cases in two
runtimes, native binding loading and actual disconnected application launch.
[RUN_CONTEXT.json](RUN_CONTEXT.json) records the PR/run mapping and
[result.json](result.json) records commands, hashes, source identity and results.

- PR #535 head: `5cc6209ce0628679da18778196818ccd2deb78ea`.
- Tested merge: `234c6d0cdfeebcbe1d6ee468972e235d2bd18073`.
- Canonical Bondor base: `444f29a87c4eaaa9370c56784e842e355421de2a`.
- Patched source tree: `befd4aa3b2ceeaf27ce5a7575152aba9d42a5ed2`.
- [Original artifact 15422998783](https://github.com/fh1m/mongla_ws/actions/runs/46512118978/artifacts/15422998783).

Every extracted artifact record is retained byte-for-byte, including the three
PNG captures. Only the duplicate ZIP archive is omitted. The parent audit's
[artifact verification](artifact-verification.json) is preserved, and all 29
entries in [artifact-hashes.json](artifact-hashes.json) were independently
checked again while packaging.

| Evidence | Record |
|---|---|
| Install and build | [npm install](npm-ci.log), [typecheck](typecheck.txt), [production build](production-build.log), [built bundle hashes](bundle-hashes.json) |
| Repeated behavioral cases | [Node](node-tests.txt), [Electron Node](electron-node-tests.txt) |
| Native module loading without opening ports | [Native binding](native-binding.json) |
| Actual main/preload/renderer launch and IPC | [Smoke observations](electron-smoke.json), [process transcript](electron-desktop.txt) |
| Actual screenshots | [Dive](01-dive-offline.png), [Parameters](02-parameters-offline.png), [Inspector](03-inspector-offline.png) |
| Exact inputs | [Source hashes](source-hashes.json), [source tree](source-tree.txt), [host checkout](host-commit.txt), [full result](result.json) |

Electron 33.4.11 used Xvfb with `--no-sandbox` and `--disable-gpu`.
The application stayed disconnected throughout; no physical serial port was
opened and no vehicle command was sent. A successful GUI launch does not resolve
the known unknown/stale telemetry or horizon display issues and does not qualify
connected operation, the deployment GPU/sandbox or any vehicle hardware.
See [FINAL_RESULTS.md](../../FINAL_RESULTS.md) for the complete interpretation.

## Generated stdout filenames

Two original artifact files are retained with log extensions so raw tool output
is classified as evidence rather than authored source text. Their bytes and
SHA-256 hashes are unchanged. The original `result.json` and
`artifact-hashes.json` retain the filenames used inside the CI artifact.

| Original artifact filename | Retained package filename |
|---|---|
| `npm-ci.txt` | [npm-ci.log](npm-ci.log) |
| `production-build.txt` | [production-build.log](production-build.log) |

[ARTIFACT_PATHS.json](ARTIFACT_PATHS.json) records this exact mapping. All other
artifact filenames are unchanged. No repository test or policy exemption was
changed for this classification correction.
