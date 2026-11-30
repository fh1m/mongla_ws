# Packaged firmware audit provenance

This directory packages the firmware-chain audit prepared on 30 November 2026. It contains the final audit outputs from `audit_outputs/firmware/`, excluding the fetched issue-body cache `existing_board_issues.json`. The repository documentation is a review and implementation plan; neither copying it nor publishing a PR deploys firmware.

## Source and editorial changes

The original source-audit `REVIEW_SUMMARY.md` had SHA-256 `3b18732ca6774cb28fd83cf894bca3fac779ce69ab27d6c673c4f45fb5b4ae2e`. This packaged summary preserves the root agent's clarification that **the final CAD contains seven motor/propeller assemblies, while the physical build was not inspected**. It also describes recovered code as submitted for review, identifies the intended seven-motor configuration without claiming physical inspection, removes the excluded issue cache from the deliverable list, and records confirmed publication links. These editorial updates do not change the source findings, tests or hardware-verification limits.

The other copied audit documents, original issue/comment drafts, exact-source reproducer, its result and verification record retain their source bytes. Proposed acceptance requirements referring to installed units describe the intended commissioned configuration; they are not records of an inspected or water-tested assembly. The preserved draft JSON is publication input, not an independent claim that every drafted canonical comment succeeded.

## Exact package hashes

`artifact_hashes.json` maps paths relative to this directory to SHA-256 digests of the **exact packaged files**. It includes this provenance note and excludes only itself, avoiding a recursive self-hash. Recompute it after any packaged-file edit.

The original source-audit manifest had SHA-256 `4329d8ec85bfe944c2f0f8b1e74568489bd76ab66c9d6f8fae3924ae1bbc1d98`. Its digest for the original summary is not expected to match this clarified packaged summary. Do not use that old source manifest to verify this directory.

The separately submitted Hengla handoff retains its original source manifest as `audit_artifact_hashes.json`; its `AUDIT_ARTIFACTS.md` explains the original paths and transferred filenames. That source manifest was checked against the transferred summary, board contract, reproducer, result and verification record and matches them. No reupload of that handoff was required.

## Confirmed publication references

| Item | Confirmed reference |
|---|---|
| Host recovery | [PR #508](https://github.com/fh1m/mongla_ws/pull/508) |
| Hengla recovery and firmware contract | [PR #512](https://github.com/fh1m/mongla_ws/pull/512) |
| ESC qualification | [PR #513](https://github.com/fh1m/mongla_ws/pull/513) |
| RPM direction provenance | [Issue #509](https://github.com/fh1m/mongla_ws/issues/509) |
| ESC hardware qualification | [Issue #510](https://github.com/fh1m/mongla_ws/issues/510) |
| Configurator commissioning | [PR #514](https://github.com/fh1m/mongla_ws/pull/514) and [issue #511](https://github.com/fh1m/mongla_ws/issues/511) |

Canonical Compasless branch/issue creation returned `403 Resource not accessible by integration`; Mongla publication follows the user's explicit fallback instruction. Publication is distinct from merge, firmware installation, hardware qualification and mission acceptance.
