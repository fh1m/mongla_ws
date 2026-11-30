# Bounded ESC build-manifest correction

Target: `Compasless/srot-esc-firmware`, base `35ba14dc82552187a7e480828ea9adf29e3837b0`.

`esc_assembler_provenance.patch` changes only `tools/build.py` and adds `tests/test_build_provenance.py`. The build currently records the pinned Windows ASEM archive digest even when `--assembler` supplies an unrelated executable or wrapper. The patch records the SHA256 and basename of the entrypoint actually executed, labels external entrypoints accurately, and records the Windows archive digest only on the verified bootstrap path. A wrapper's entrypoint hash is explicitly not a claim about the downstream executable it launches.

This does not modify firmware source, image validation, fixed 3D policy, protected-source checks, layout selection or flashing. It does not claim support or qualification for a new assembler. Caller-supplied wrapper/toolchain provenance still needs a sidecar identifying all components; `evidence/esc_actual_toolchain_provenance.json` provides that for this audit.

Validation: all 37 Python unit tests passed, including three new tests covering external attribution, verified-bootstrap attribution, and preservation in the actual generated ZIP. A complete `A_H_5_48` target rebuild passed with the patch, retaining the existing image fingerprint and policy checks. The unchanged main tree separately built all 1,008 targets. No hardware was involved.

Apply in a separate review branch with `git apply --check` followed by `git apply`. Do not apply to main or automatically publish a release. The parent audit has permission to hand the patch off in Mongla because canonical Compasless writes were actually denied403 in the prior publication task.

Logs: `evidence/records/esc-provenance-tests.log`, `evidence/records/esc-provenance-build.log`, and their JSON command records. The native Windows default build was separately attempted and reported its Linux platform blocker; it was not silently counted as a successful Windows build.
