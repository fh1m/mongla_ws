# Reproduce the review compositions and builds

Use a clean checkout of canonical `Compasless/srot-control-board` at commit
`db3004740a2a509f9cf39f7a74219f4a6fff8eae`. The review does not require changing the
remote default branch, a firmware revision bump, flashing, or operating motors.

## Verify the transfer bundle

From the firmware evidence directory, verify `PATCH_MANIFEST.json` before applying:

```sh
python3 - <<'PYVERIFY'
import hashlib, json
from pathlib import Path
root = Path('.')
manifest = json.loads((root / 'PATCH_MANIFEST.json').read_text())
for name, entry in manifest['patches'].items():
    data = (root / name).read_bytes()
    assert len(data) == entry['bytes'], name
    assert hashlib.sha256(data).hexdigest() == entry['sha256'], name
print('All patch digests match')
PYVERIFY
```

## Main-based candidate

Set `AUDIT_PATCHES` to the absolute evidence directory and `AUDIT_REPO` to the
canonical source checkout. Create a separate new worktree:

```sh
git -C "$AUDIT_REPO" worktree add --detach "$AUDIT_MAIN_WORKTREE" db3004740a2a509f9cf39f7a74219f4a6fff8eae
git -C "$AUDIT_MAIN_WORKTREE" apply "$AUDIT_PATCHES/rmt-build-environment.patch"
git -C "$AUDIT_MAIN_WORKTREE" apply "$AUDIT_PATCHES/output-permission-main.patch"
git -C "$AUDIT_MAIN_WORKTREE" apply "$AUDIT_PATCHES/calibration-snapshot.patch"
git -C "$AUDIT_MAIN_WORKTREE" apply "$AUDIT_PATCHES/rmt-driver-main.patch"
git -C "$AUDIT_MAIN_WORKTREE" apply "$AUDIT_PATCHES/cold-zero-main.patch"
```

## Recovered candidate

Use another new worktree. The 64-file patch is the exact preserved proposal, not a
replacement with selected fragments:

```sh
git -C "$AUDIT_REPO" worktree add --detach "$AUDIT_RECOVERED_WORKTREE" db3004740a2a509f9cf39f7a74219f4a6fff8eae
git -C "$AUDIT_RECOVERED_WORKTREE" apply "$AUDIT_PATCHES/recovered64.patch"
git -C "$AUDIT_RECOVERED_WORKTREE" apply "$AUDIT_PATCHES/rmt-build-environment.patch"
git -C "$AUDIT_RECOVERED_WORKTREE" apply "$AUDIT_PATCHES/output-permission-recovered.patch"
git -C "$AUDIT_RECOVERED_WORKTREE" apply "$AUDIT_PATCHES/calibration-snapshot.patch"
git -C "$AUDIT_RECOVERED_WORKTREE" apply "$AUDIT_PATCHES/rmt-driver-recovered.patch"
```

The additive `cold-zero-main.patch` repairs the known first-zero frame cache defect
in main. Do not apply it to the recovered candidate, which already contains that
initialization correction.

The expected source trees are recorded in `PATCH_MANIFEST.json`. To verify a tree,
run `git add -A` and `git write-tree` only inside the newly created review worktree.
This stages the candidate for inspection; it does not commit or push it. The
main-based expected tree is `58186a2241d6e2a52ce6448150909f9ecaae7b0e`; recovered is
`731ca3cf4667d4cd74e32df34abaacbd17205aef`.

## Source tests

Run these in either final composed worktree with Python 3 and a C++17 host compiler:

```sh
python3 test/output_permission/run.py
python3 test/output_permission/run_calibration.py
python3 test/output_permission/run_rmt.py
```

They operate entirely through host fixtures. For the separate SDK reproducer:

```sh
python3 reproduce_sdk_rmt_wait.py esp-idf-v4.4.7-rmt.c
```

Run that command inside `evidence/`. The result's source and function digests must
match the report; the fixture observes a blocking request without actually hanging.

## Full target images

With PlatformIO 6.2.0 and the resolved dependencies available, run each source
composition for both selected ESP32 output backends:

```sh
PLATFORMIO_SETTING_ENABLE_TELEMETRY=no pio run -e esp32doit-devkit-v1 -j 2
PLATFORMIO_SETTING_ENABLE_TELEMETRY=no pio run -e esp32-rmt -j 2
```

The first image is the normal ESP32 flight core using its Pico UART/e-stop backend;
this is not the Pico microcontroller image. The second compiles the alternate
onboard RMT path. Preserve `.pio/build/<environment>/firmware.elf`, `firmware.bin`,
the linker map if produced, complete build output, resolved package versions and
hashes. Check the ELF symbols to confirm the selected backend actually linked.
In GitHub Actions artifact upload, enable hidden files when including `.pio`.

For comparison with the earlier RMT-only build matrix, apply only the named RMT
patch to main, or recovered64 followed by the RMT patch. Those earlier source sets
have their own build result and must not be substituted for the final candidates.

The user's requested Bondor bridge target is in a different repository:
`Compasless/srot-ground-station@444f29a87c4eaaa9370c56784e842e355421de2a`, environment
`groundstation-esp32`, board `lolin_c3_mini`, platform `espressif32@^6.9.0`.
Its independent job uses the same no-telemetry setting and `pio run -e groundstation-esp32 -j 2`.
It is not a substitute for Bondor native desktop/UI tests or a live LoRa exchange.

No command above performs an upload. Electrical validation, safe harness mapping,
installed identity readback, and physical load/stop qualification remain separate.
