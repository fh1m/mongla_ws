# Carryover reconciliation: explicit XFeat HEF fallback

**Confirmed, bounded defect; local fix and regression patch prepared.** An
explicit `anchor_model` ending in `.hef` bypasses the branch that initializes
`roots`. If constructing `XFeatHailo` raises, the intended ONNX fallback then
raises `UnboundLocalError`. The outer handler catches it and disables the
optional anchor rung. The follower remains available; this is not an uncaught
node crash or evidence of a defective accelerator.

The defect exists in both current main
[`b112893ee5ae35587038a8e892e27bb26b6c735c`](https://github.com/fh1m/mongla_ws/tree/b112893ee5ae35587038a8e892e27bb26b6c735c)
and recovered [PR #508](https://github.com/fh1m/mongla_ws/pull/508), reviewed at
`c4cbaedd6c83fc40a18930dd1d037e498afb4bef`. The historical
`vision/design_report.md` correctly recorded it as an unexecuted conditional
observation. This followup supplies the missing execution evidence.

## Reachable path and result

`LockWiringMixin._setup_rungs` initializes `_anchor = None` and calls
`LockSetupMixin._build_anchor` when the existing `anchor` parameter is enabled.
The builder reads the existing `anchor_model` parameter. With an explicit HEF
path, automatic resolution is skipped. The HEF constructor's exception handler
logs its original cause, then tries to iterate an uninitialized local. The outer
handler logs:

```text
anchor DISABLED: UnboundLocalError: cannot access local variable 'roots'
where it is not associated with a value -- the follower rung still runs
```

The corresponding fallback is in
`src/mongla_vision/mongla_vision/lock_setup.py`, not the object detector's
`detection/factory.py`. The factory and detector HEF loader were inspected to
locate the correct boundary; they do not contain this `roots` failure.

The reproduction imports and executes the real mixin. Only model constructors,
the checkpoint bank, and the small node/logger interface are substituted. Empty
temporary artifact files exercise the real directory search. The HEF constructor
raises a declared `RuntimeError`; the test never opens an accelerator, ONNX
runtime, ROS graph, camera, model weights, or vehicle connection.

## Patch and scope

Apply [patches/anchor_explicit_hef_fallback.patch](patches/anchor_explicit_hef_fallback.patch)
to either reviewed base. It contains one production-file change and the new
regression test. A separate main-based worktree contains exactly those two files
for an independent narrow PR; it does not include unrelated PR #508 changes.

The builder now initializes its model-search roots before either selection
branch. On HEF constructor failure it checks the selected HEF's directory first,
then `MONGLA_HEF_DIR`, then the historical `~/hailo_models` directory. This also
makes the existing promise to try an ONNX “beside it” work for explicit paths
outside the discovery roots. A successful explicit HEF remains selected. An
explicit ONNX remains selected. Automatic directory ordering and backend
preference remain covered by regression tests. If no ONNX exists, the original
HEF load error remains the reason the anchor is disabled.

This is an initialization fallback. Later failures during inference are outside
this patch. File selection still follows the existing sorted `xfeat_*.onnx`
policy; weight compatibility and model quality require separate provenance and
runtime validation. No timing constants, tracking authority, mission verbs,
navigation behavior, model defaults, or hardware configuration are changed.

## Verification

| Revision | New boundary cases | Observed result |
|---|---:|---|
| Current main | 10 | 6 pass, 4 fail with the reported explicit-HEF defect |
| Recovered PR #508 | 10 | 6 pass, 4 fail with the same defect |
| Local patch on PR #508 | 10 | 10 pass |
| Local patch, new cases plus 8 existing adjacent guards | 18 | 18 pass |

The four baseline failures cover an adjacent ONNX, an environment-directory
ONNX, a historical-directory ONNX, and preserving the original load error when
no fallback exists. The passing cases cover successful explicit loading,
explicit ONNX selection, automatic fallback and preference, and no artifact.
The 18-case run includes the 10 new cases; these totals must not be added.

The first attempt to run pytest lacked the pytest module in the selected
interpreter. That environment-only failure is retained in
`results/initial_pytest_missing_dependency.log`. Using the already-installed test
dependency directory resolved it. No production dependency was installed or
changed. Standalone boundary tests use Python's standard-library unittest.

Reproduce with caller-supplied checkouts, after applying the patch to the third:

```sh
python run_validation.py \
  --main /path/to/main-checkout \
  --recovered /path/to/pr508-checkout \
  --patched /path/to/patched-checkout \
  --output-dir /path/to/results
```

If pytest is installed in an isolated dependency directory, add
`--pytest-deps /path/to/test-dependencies`. Recorded source hashes, interpreter,
expected failures and outputs are in [results/verification.json](results/verification.json).
The patch applies cleanly to both reviewed revisions. The executed patched tests
used the PR #508 worktree; the `_build_anchor` method in the prepared main-based
worktree is AST-identical. No test result is claimed for code outside this scope.

## Ownership and previous reports

No exact issue owner was found in the archived 413-item Mongla cache and the two
available snapshots covering #407–506 and #425–524. This is a title/body search
and review of candidate matches, not a claim that every historical comment was
read. The related-looking #277, #275, #185, #181, #179, #138, #47 and #46 cover
other vision fixes or Hailo/model proposals. Details are in
[dedupe.json](dedupe.json). A bounded new issue body is supplied in
[issue_body.md](issue_body.md); publication belongs to the coordinating agent.

The two system reports were reviewed for concrete inaccuracies. The
trigger-driver owner list incorrectly included board #46, which concerns the
old tunnel geometry. The image-motion expression
`f * (v_perp / Z + abs(omega))` needed explicit near-principal-point scope; a
conservative whole-ROI budget needs the full calibrated projection Jacobian.
Both corrections were sent to the coordinating agent, who confirmed they were
applied. No additional concrete error was found in the quick review of
`PERCEPTION_AND_FULL_WORKLOAD.md`.

These followup artifacts are separate from the previously frozen 23-file
controls evidence manifest. No hardware execution, remote write, commit, staging,
or modification of another agent's worktree was performed.
