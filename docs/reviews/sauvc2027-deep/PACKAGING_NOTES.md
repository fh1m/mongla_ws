# Packaging corrections after the initial PR534 submission

The original evidence remains addressable at commit `c1bfb1dff8c582b26a4cf2c3a486be4a22708ca2`. The follow-up makes these bounded changes after the full repository-integrity gate:

- The 38 curated firmware command/build records move from `firmware/evidence/logs/` to `firmware/evidence/records/`. The repository reserves `logs` for generated working directories. Every moved record was compared byte for byte to the independently archived original; all 38 are unchanged. Report paths and manifests follow the new location.
- `firmware/evidence/pio_bounded.py` drops an unused `sys` import. `validation/probe_camera_boundaries.py` drops an unused `FrameMeta` import. The exact helpers used for the recorded runs remain in the initial commit. Neither import had a runtime use; no result was rerun or relabeled by these cleanup edits. Recorded original toolchain/source hashes remain unchanged.
- The existing eight-thruster provenance guard recognizes the named **Cuttlefish** research platform alongside its existing firmware/older-vehicle qualifiers. DFKI vehicle attribution was already explicit in the research report. The guard continues to reject an unqualified eight-thruster claim about Mongla; no file or family is excluded.
- The final runtime and benchmark CI results are appended in `validation/CI_FOLLOWUP_PASSED.json`. Earlier failed attempts remain in the package. These results are software checks and do not imply water or installed-hardware qualification.

All package manifests are regenerated and checked against staged Git blob contents. Raw logs, CSV, patches, numerical results and graph receipts are preserved. No production source, mission contract, CI workflow command or required gate is changed by this packaging follow-up.
