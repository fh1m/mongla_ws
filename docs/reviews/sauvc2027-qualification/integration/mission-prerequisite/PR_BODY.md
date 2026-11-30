## Problem

The full SAUVC mission records unsuccessful or abandoned navigation, then still
enters target acquisition and optional flares. A later task can therefore run
without its navigation prerequisite. The success note also calls an estimated
vision crossing `confirmed`.

## Change

Return the existing boolean navigation result to the full-run sequencer. A false
result or `TaskAbandoned` skips later tasks and returns through the existing
surface/disarm cleanup. Explicitly clear a success value if the navigation task
abandons while leaving its context. Other errors and cancellation that leave
navigation propagate through cleanup. Disarm still runs if surfacing raises.

Keep `sauvc_navigation.navigate()` and the mission DSL boolean API unchanged.
A positive navigation note now says `estimated crossing` and `not independently
verified`, matching the existing pass-through success policy.

## Validation

- Before correction: the revised full-mission recorder suite reports 6 failures
  and 8 passes. It observes later task admission after failure/abandonment and
  the misleading success label.
- After correction: 25 source tests pass across the full-mission, navigation
  and SROT-port suites. They cover success exactly once, failure, abandonment
  at entry/during transit/at task exit, cancellation/error propagation, and
  disarm after a surface failure.
- Local execution imports unchanged mission source and actual client exception
  definitions. The harness substitutes the ROS package import boundary and
  parses `Move.Result` constants from the action definition; it does not run ROS,
  an action server, or hardware. Full ROS validation remains a separate gate.

## Remaining scope

Related: #518. This is a narrow prerequisite repair, not complete closure of that
issue. `navigate()` still returns a boolean, so full typed evidence tiers and
consumed-observation provenance remain to be integrated. An estimated crossing
continues to satisfy the existing positive boolean policy; the patch does not
create independent proof that the entire hull crossed the gate. Measured gate
geometry and passage remain #79/#516/#521 work. The camera-color compatibility
issue #517 and wet/physical qualification remain open.

The cancellation tests exercise the full-run boundary. This patch does not
change the vision DSL's internal conversion of action failures or the existing
navigation blind-transit policy.
