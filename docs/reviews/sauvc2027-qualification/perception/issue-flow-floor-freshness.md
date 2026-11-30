# [Perception audit][P1] Surveyed flow height accepts unusable localization and renews delayed pose on receipt

## Reproduced defect

The flow consumer of `LocalizationState` at PR532 checks anchoring and fix count but does not require `usable`. It stores accepted `x,y` with `time.monotonic()` at callback receipt instead of the original capture instant. The sloped-floor lookup subsequently regards this old or invalid position as fresh for another 0.5 seconds. The resulting floor height scales flow velocity and its uncertainty, so an invalid position can become a confident velocity input to localization.

Sources at `c01a27c9e1266a9216501e36adf1de88f72cd24a`:

- [flow_setup.py](https://github.com/fh1m/mongla_ws/blob/c01a27c9e1266a9216501e36adf1de88f72cd24a/src/mongla_vision/mongla_vision/flow/flow_setup.py), `_on_loc_state`.
- [flow_frame.py](https://github.com/fh1m/mongla_ws/blob/c01a27c9e1266a9216501e36adf1de88f72cd24a/src/mongla_vision/mongla_vision/flow/flow_frame.py), `_floor_depth_now`.
- [LocalizationState.msg](https://github.com/fh1m/mongla_ws/blob/c01a27c9e1266a9216501e36adf1de88f72cd24a/src/mongla_interfaces/msg/LocalizationState.msg), explicit `usable` and capture header.

This is a different consumer from manager navigation issue #493. Fixing `go_to` admission does not repair flow's surveyed-floor lookup.

## Reproduction and correction

`test_flow_floor_position_capture.py` executes the production callback, source-clock mapping, and surveyed floor geometry. It covers an unusable state, a two-second-old state arriving now, a future stamp beyond tolerance, an unstamped state, expiration measured from capture, reordered messages, bounded future-clock lead consuming the age budget, and a current usable state.

At the base: 7 failures and 1 positive-control pass. After correction: the 8 new cases plus 3 existing stale-input cases pass. The local harness stubs only imported ROS message classes; it does not run DDS or claim an on-vehicle trajectory.

Prepared correction: `4edb645bf421bc7bc34d6b01d6de874f366d563b`. Require `usable`, retain the original capture age, reject invalid clock evidence and reordered source stamps, and require `0 <= age <= ODOM_MAX_AGE_S` at consumption. The existing no-position surveyed-floor range fallback remains available, so startup does not require already-aided flow.

Illustrative fixture: a floor sloping from 1.28 m to 2.00 m over 17.5 m. Replayed far-end coordinates previously select 2.00 m as a current floor value; rejecting stale coordinates returns the survey's uncertain 1.64 m midpoint. This is a deterministic test example, not a measured pool result.

## Acceptance

- No usable floor-position claim from an unusable, stale, invalid-clock or reordered state.
- Receipt cannot extend the capture-age budget.
- Fresh correctly anchored states still select the surveyed height and uncertainty.
- The no-position fallback remains usable and visibly distinct.
- Full ROS tests pass; actual flow scale, optical SE(3), and correlated reuse of localization remain tracked under #519/#520.
