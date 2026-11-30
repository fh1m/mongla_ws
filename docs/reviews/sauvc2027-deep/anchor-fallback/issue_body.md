## Problem

Selecting an explicit XFeat `.hef` through `anchor_model` can disable the anchor
rung when the HEF constructor raises, even if a usable ONNX fallback is present.
`LockSetupMixin._build_anchor` initializes `roots` only inside automatic model
discovery (`if not p`). Its HEF exception handler later iterates `roots` for both
automatic and explicit selection. The explicit failure path therefore raises
`UnboundLocalError` instead of attempting the intended CPU fallback.

The outer exception handler catches the error and leaves the anchor disabled;
the follower rung continues. This is an availability defect in the optional
anchor, not an uncaught node crash and not evidence that the hardware is faulty.

## Source and execution evidence

- Current main: `b112893ee5ae35587038a8e892e27bb26b6c735c`.
- Recovered [PR #508](https://github.com/fh1m/mongla_ws/pull/508):
  `c4cbaedd6c83fc40a18930dd1d037e498afb4bef`.
- Path: `src/mongla_vision/mongla_vision/lock_setup.py`, `_build_anchor`, reached
  from `LockWiringMixin._setup_rungs` when `anchor` is enabled.
- Both revisions execute the same failing builder path. A stubbed HEF
  constructor raises a declared `RuntimeError`; real temporary filesystem
  discovery then produces `anchor DISABLED: UnboundLocalError` instead of
  loading the available fallback.
- Ten tests execute the actual mixin with only the model/bank/node boundaries
  stubbed. Both unpatched revisions have six passing and four failing cases.
  The proposed patch passes all ten. With eight adjacent existing guards,
  eighteen tests pass; that total includes the new ten.

No accelerator, ONNX inference, ROS graph, real model weights, camera or vehicle
was exercised. The historical vision design report marked this as a conditional
observation; the new boundary reproduction establishes the code defect without
claiming hardware qualification.

## Bounded fix and acceptance

1. Initialize the shared discovery roots for both explicit and automatic paths.
2. On HEF constructor failure, search for `xfeat_*.onnx` beside the selected HEF
   first, then in `MONGLA_HEF_DIR`, then the historical `~/hailo_models` directory.
3. With no ONNX present, keep the original load error in the disabled-anchor
   diagnostic and continue with the existing follower behavior.
4. Keep successful explicit HEF/ONNX selection and automatic selection ordering
   unchanged; exercise them in regression tests.

A small production change and regression patch are prepared against both
reviewed bases, with a clean main-based worktree for a dedicated narrow PR.
Runtime inference recovery, model compatibility/provenance, and measured CPU
fallback timing remain separate work. The mission DSL and navigation interfaces
are unchanged.

## Dedupe and severity

**Medium: lost fallback capability.** No exact owner was found in the archived
413-item issue/PR cache or the available current snapshots (#407–506 and
#425–524). Related-looking #277/#275/#185/#181/#179/#138/#47/#46 cover other
vision or model changes. Existing calibration, timing and perception integration
issues retain their scopes; this issue is only the explicit-HEF initialization
fallback.
