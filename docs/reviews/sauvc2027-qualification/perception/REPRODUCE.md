# Reproducing the perception source regressions

The report branch preserves evidence. The changed production code and new
tests live on the host implementation branch, [PR #536](https://github.com/fh1m/mongla_ws/pull/536).
Run against that source checkout or apply the five retained patches, in order,
to a separate checkout of `c01a27c9e1266a9216501e36adf1de88f72cd24a`.
Do not run the old source checkout and report the results as testing the candidate.

The local runs used Python 3.12, NumPy 1.26.4, OpenCV headless 4.10.0.84 and
pytest 8.4.2. The source callback harnesses substitute only the ROS imports
and message constructors described in their headers. They do not start ROS,
DDS, a camera, Hailo or board hardware.

From the candidate checkout, with the report directory available as `RECORDS`:

```bash
python3 -m pytest -q \
  src/mongla_vision/test/test_capture_roles.py \
  src/mongla_vision/test/test_capture_provenance.py \
  src/mongla_vision/test/test_v4l2_mailbox.py \
  src/mongla_vision/test/test_yuyv_row_stride.py

python3 "$RECORDS/perception/run_flow_source_tests.py" . \
  src/mongla_vision/test/test_flow_floor_position_capture.py \
  src/mongla_vision/test/test_flow_setup_holds_no_stale_input.py

python3 "$RECORDS/perception/run_camera_source_tests.py" . \
  src/mongla_vision/test/test_camera_capture_metadata.py \
  src/mongla_vision/test/test_camera_publish_gate.py \
  src/mongla_vision/test/test_camera_video_is_the_cameras_jpeg.py

python3 "$RECORDS/perception/run_camera_source_tests.py" . \
  src/mongla_vision/test/test_camera_node_takes_what_it_is_given.py \
  -k explicit_non_profile
```

The corresponding retained outputs are `corrupt-buffer-after.txt`,
`flow-after.txt`, `camera-metadata-after.txt`, and `capture-fourcc-after.txt`.
Counts are tied to the staged commits in [PERCEPTION_REVIEW.md](PERCEPTION_REVIEW.md),
not the eventual total on a later branch.

Before/after defect records are retained for YUYV stride, flow floor capture
freshness, and driver corruption. The provenance feature's initial tests also
fail before its new fields/tuple contract exist; that failure is evidence of
the absent feature, not a claim of four separate pre-existing physical faults.

The new launch requires actual ROS launch libraries to render. The local
`capture-integrity.txt` intentionally preserves the missing-module failures;
do not describe it as a passing gate. Use the repository's real Humble/Jazzy
CI for complete build, launch and message-type validation.
