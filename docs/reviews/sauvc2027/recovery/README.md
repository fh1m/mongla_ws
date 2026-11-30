# Historical work and exact recovery

This directory preserves the earlier work requested for submission. Historical reports and issue drafts describe their original snapshot. Their earlier statements that work was unsubmitted or should not be pushed are historical context; the user subsequently authorized review branches, PRs and issues. Current destinations are in [publication.json](../publication.json).

## Submitted implementation

- [Host draft PR #508](https://github.com/fh1m/mongla_ws/pull/508) contains all 218 recovered host changes from patches 01–03, with exact tree `a38ed723261542c89f9d6f08df7b2faa0244a690` on baseline `b112893ee5ae35587038a8e892e27bb26b6c735c`.
- [Hengla handoff draft PR #512](https://github.com/fh1m/mongla_ws/pull/512) preserves the exact 64-file board patch 04 and the new firmware contract. Its recovered tree is `de061a532ff6f81719537b8e92acb2fe0153ec9d` on board baseline `db3004740a2a509f9cf39f7a74219f4a6fff8eae`. Canonical board writes were rejected; this patch remains a transfer/review deliverable.
- Host behavior revision 15 and the corresponding firmware work require coordinated review; parameter-default revision remains 4. These patches do not implement the newly proposed final stereo/trigger integration or resolve every current board safety defect.

The three host patch sets have disjoint paths but interdependent APIs and generated interfaces. Do not assume they can be deployed independently. `PR_REVIEW_AND_APPLICATION.md` preserves the original application and review guidance. Adjacent patch JSON files retain their original hashes and source metadata.

## Complete original archives

| File | Contents and verified identity |
|---|---|
| `original_round4_review_bundle.zip` | 598 files, including the exact newer HTML report and original review/evidence/reproduction material. SHA-256 `592432ff6788b59da7bc6d1f42633e7134ab67bf5dc2b7d45969e65050f45f01`. All 597 listed manifest entries verified. |
| `original_initial_audit_evidence.zip` | 286 files from the initial audit. SHA-256 `0c156d445a626c0462ad969ad4ca17273175db3839aa8c0214efa477e02f2ff3`. All 285 listed manifest entries verified. |
| `original_initial_audit_report.html` |Standalone copy of the older report for access without extracting the archive. SHA-256 `7ed71cec1a36dca3ef795edeb0e9c0dd8dad2bc0b271da985a2f47f78e20987f`. |

The newer report inside the Round 4 archive has SHA-256 `ddfabc2198ccc7b62c948cd5cf99c2d944d7c76d69a9e786b6709bbcb8b6617a`. The Round 4 archive includes 283 byte-identical members of the earlier archive, but omits the earlier HTML, README and manifest; preserving both archives closes that historical coverage gap without rewriting their identities.

Both archive CRC checks passed. The four canonical patch files match their archive members. Publication checks found no credential/private-key/.env/.git artifacts, path traversal, symlink or encrypted entries; the two broad password-pattern matches were identified as static Wi-Fi escaping test fixtures. This is a targeted publication check, not a claim that every possible secret pattern was exhaustively excluded.

## Evidence limits

The 2,126-file coverage ledger and 1,434-pass control report are historical records, not freshly repeated coverage. Current validation and unresolved environment/vehicle gates are explained in [validation/README.md](../validation/README.md). Original issue/PR drafts can overlap already submitted issues; they are preserved as evidence rather than submitted again automatically. New issues retain their existing owners and do not close prior findings merely because a plan exists.

The supplied STEP is identified by its SHA-256 in [the CAD report](../cad/README.md); raw source CAD is not duplicated in these historical archives. Fresh portable CAD scripts require that supplied input, and regenerate the excluded intermediate render mesh.
