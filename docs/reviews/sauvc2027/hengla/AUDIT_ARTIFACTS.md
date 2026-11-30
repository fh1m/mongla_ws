# Firmware-chain audit provenance

`FIRMWARE_CHAIN_REVIEW.md` and `verification.json` preserve the 30 November 2026 current-source audit and its verification boundaries. `existing_work_updates.md` contains all seven complete existing-issue/PR update drafts with canonical URLs. The related new issues are Mongla [#509](https://github.com/fh1m/mongla_ws/issues/509), [#510](https://github.com/fh1m/mongla_ws/issues/510) and [#511](https://github.com/fh1m/mongla_ws/issues/511).

`audit_artifact_hashes.json` is the source audit manifest. Its paths are relative to the original `audit_outputs/firmware/` deliverable directory, not to this transfer directory. For example, its `REVIEW_SUMMARY.md` is preserved here as `FIRMWARE_CHAIN_REVIEW.md`; `board/SAUVC_2027_FIRMWARE_CONTRACT.md` is preserved here as `SAUVC_2027_FIRMWARE_CONTRACT.md`. The ESC and configurator documents are supplied in their separate Mongla review branches. The issue draft JSON remains publication support; its seven existing-work bodies are rendered here without modification.

The source-fragment reproducer and its JSON result are adjacent. It compiles exact selected Pico source blocks without serial hardware and demonstrates stale-sign behavior and EDT rejuvenation of an old RPM sample. It does not determine true physical rotor direction or certify output safety.

The canonical recovered 64-file patch and historical records are distinct from the new audit. Follow the root README for patch identity and transfer; no files in this evidence package should be applied as a patch to Mongla runtime code.
