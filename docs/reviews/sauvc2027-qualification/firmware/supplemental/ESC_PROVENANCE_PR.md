The build manifest currently attributes a caller-supplied `--assembler` executable to the pinned Windows ASEM archive, including when the executable is an external wrapper. That gives release consumers incorrect toolchain provenance.

This change records the selected executable's filename, SHA256, and source. The pinned archive digest is retained only when the verified bootstrap selected the assembler. External executables are identified as caller supplied, with no claim about programs a wrapper may launch. The release ZIP preserves the same provenance as the standalone manifest.

Validation: `python3 -m unittest discover -s tests -v` — all 37 tests pass, including external-entrypoint attribution, verified-bootstrap metadata, and packaged-manifest consistency. Only `tools/build.py` and `tests/test_build_provenance.py` change. Firmware source, image policy, and hardware qualification status are unchanged.

Closes #1
