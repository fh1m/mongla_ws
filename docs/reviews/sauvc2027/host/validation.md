# Host audit validation record

Date: 30 November 2026. Source: `fh1m/mongla_ws` at `b112893ee5ae35587038a8e892e27bb26b6c735c`. The baseline checkout was read-only throughout this audit. The proposed integration documents are not runtime implementation.

## Targeted existing mathematical tests

Executed in the matching baseline checkout:

```sh
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=/workspace/scratch/d72739b25af0/test_deps \
python3 -m pytest -q -p no:cacheprovider \
  src/mongla_vision/test/test_trigger_stamps.py \
  src/mongla_vision/test/test_flow_timing.py \
  src/mongla_vision/test/test_flow_math.py \
  src/mongla_vision/test/test_optics.py \
  src/mongla_localization/test/test_camera_lever_arm.py \
  src/mongla_localization/test/test_frame_tree.py
```

Result: **113 passed, 2 skipped, 1 failed to import because `rclpy` is not installed** (1.88 seconds reported by pytest). The affected case is `test_camera_lever_arm.py::test_the_node_passes_its_configured_lever_arm_to_the_filter`, which imports `test_localization_node`, then imports `localization_node.py` and fails at `import rclpy`. This is an environment-blocked node-integration check, not evidence that the lever-arm algorithm failed. It is also not a passing integration check. Run it in the built ROS 2 workspace before release.

The pure tests cover existing optics, flow, timing helpers and geometry, not a production stereo pipeline or final physical timestamps. The current trigger helper is tested but is not imported by a production runtime node. Those tests cannot prove hardware trigger association.

## Mission prerequisite reproduction

Executed `reproduce_mission_gate.py --repo <matching checkout>`. The probe loads the actual `sauvc_full` function bodies and competition constants, replaces only external navigation/acquisition dependencies with a disarmed recorder, and avoids ROS imports and hardware. Both cases—navigation returning false and navigation raising `TaskAbandoned`—logged unsuccessful navigation and still called acquisition. Both completed the finally cleanup ending in disarm. Exact output is in `mission_gate_reproduction.json`.

The existing repository test `test_an_abandoned_navigation_still_attempts_target_acquisition` also expressly expects continuation. This confirms the source behavior rather than a hypothetical missing test. The proposed correction changes that task prerequisite. `--expect-fixed` makes the isolated probe return failure while the undesired continuation still exists; run the proper ROS/planner suite as well when implementing the change.

## Static source checks

- Confirmed baseline commit with `git rev-parse HEAD` against the connector result.
- Searched `src/` and `kutum/` for stereo/disparity/SGBM/AR0234/GXVISION runtime paths and trigger-helper imports; found no implemented three-camera stereo pipeline or production trigger-helper consumer.
- Traced runtime camera profiles, udev identities, launch composition, capture metadata, V4L2 timestamp flags and calibration checks.
- Read flow geometry/timing/scale and localization subscription/frame paths, command registry and board vision-uplink serializers.
- Read qualification/navigation/target-acquisition/full-run mission sequencing and task configuration against the current official rulebook.
- Inventoried recovered changed-file contents separately; old safety fixes and new three-camera integration are not interchangeable.
- Reviewed the latest 100 saved issue entries (407–506) and 413 older saved issue/PR entries (1–427); inspected relevant overlap bodies. Linked #161's trigger helper, #165's prior hardware stereo ask, #79/#121's crossing behavior, #81's visual-servo plan, #209/#222's completed research settlement, #188's rejected model studies, #19/#23/#27/#31/#36's geometry/estimator foundations, and #501–#504's current contracts. The eight new candidate scopes explicitly identify their final-hardware/task delta; this is snapshot deduplication, not a claim to have read every historical discussion comment.

## Not exercised here

No physical Kutum or camera, no board/ESC serial connection, no ROS graph launch, no Hailo compilation/inference, no trigger electronics, no underwater lens/port calibration, no new sensor dataset, no final-vehicle control test and no competition mission were available. Performance numbers in upstream sources or older repository comments were not remeasured. The baseline tests do not validate the recovered implementation branch; the parent review tests that branch separately.

This record intentionally limits every claim to the executed software checks and inspected code. Integration acceptance evidence is defined in the accompanying design and task plan.
