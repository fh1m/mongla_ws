# [P2 Wire readiness] Admit odometry before encoding it or mutating position reset history

## Scope and current consequence

Reproduced against Mongla `dbc61f00834e5c7dd194dc7eceac61355689df18` (#542).
`position_uplink` and `velocity_uplink` default to false. The inspected canonical
board revisions `dece2dee484a228ece4954220fc2f16bcddeb5ca` and
`c7fecbe81f42f675d365564939b75ca68e43bb14` have no dispatch consumers for messages
102/103/149/106. This is a **dormant host-to-board wire-readiness defect**, not a
demonstrated active-control or water failure. It should be closed before a board
consumer is enabled and qualified.

## Source

- [`_on_odom_uplink` and `_send_position_uplink`](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_manager/mongla_manager/node_vision.py#L219-L285): admission checks only clock-fit availability and a positive source stamp. `_pos_reset` and `_pos_last` change before the sender validates the payload.
- [`SrotUplink.send_position_estimate`](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_control/mongla_control/fc/srot_uplink.py#L144-L175): checks only covariance diagonals 0,1,2,5, then transmits the entire 21-element upper triangle.
- [`frames.py`](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_localization/mongla_localization/frames.py#L28-L34) declares the actual internal frames: `odom_ned` or `pool`, with body FRD `mongla`. The uplink callback never checks those identifiers.
- [`_setup_uplinks`](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_manager/mongla_manager/node_setup.py#L634-L643) subscribes unconditionally with depth 10 and gates by the parameters per callback.

## Executed reproduction

The probe compiles the manager's unchanged class body from the pinned source AST,
imports the actual `SrotUplink` implementation, encodes with real pymavlink
MAVLink2, then decodes those bytes. ROS message objects, parameters/logging and an
already-fitted host/board clock are controlled boundaries. There is no physical
serial link, ROS executor or firmware consumer in this test.

The desired-admission suite reports **12 failed assertions and 3 positive-control
passes**. The failures are behavioral assertions, not import or collection errors.

| Input | Actual decoded result |
|---|---|
| Stamp 10 seconds old | Both 102 and 103 emitted, source time preserved as board `usec=990000000` while controlled board now is 1000s |
| Stamp 10 seconds in the future | Both emitted with `usec=1010000000` |
| Parent `map`, or child `base_link`, instead of the internal NED/FRD frame contract | Both emitted unchanged; there is no frame field in these packets to recover the lost provenance |
| Duplicate source stamp | Both emitted again: four messages for two identical input instants |
| Older source stamp after a newer one | Both emitted again in decreasing timestamp order |
| NaN in x/y covariance or roll variance; infinity or negative pitch variance | `send_position_estimate` returns true, and the invalid value survives actual encoding/decoding in covariance slots 1,15 or18 |

Two sequences expose the reset-history consequence independently of any future
receiver policy:

1. Send valid x=0; submit x=NaN; send valid x=5 in the same frame. The NaN pose
   itself emits no position packet, but `_pos_last.x` becomes NaN. The next
   jump comparison is consequently false. The two actual position packets carry
   x `[0, 5]` and reset counters **`[0, 0]`**, hiding a jump much larger than the
   declared 0.5m reset threshold.
2. Send valid x=0; submit x=5 with invalid zero position variance; send valid x=0.
   The middle sample emits no position packet, but moves history and increments
   the counter. The two actual position packets carry x `[0, 0]` and counters
   **`[0, 2]`**, inventing reset events from rejected evidence.

Positive controls show that a valid sample emits both real message types, both
disabled switches emit nothing, and an unavailable clock fit emits nothing.

## Required repair and acceptance

Define and apply bounded source-age/future, source-order and frame admission
before send. Use explicit clock/source lifetime handling; a reboot or deliberate
frame transition must not silently revive queued samples. Preserve the existing
documented custom body-frame velocity contract rather than changing wire
semantics on one side.

Validate the complete transmitted covariance and its variance semantics, with an
explicit contract for unobserved roll/pitch. Validate pose/orientation and the
mapped board timestamp before deciding a reset. Compute candidate history from
the last admitted position; commit `_pos_last` and `_pos_reset` only when that
position is actually accepted for transmission. Independent position/velocity
switches must retain their intended behavior.

The real-codec regressions above must pass after repair, including the rejected
sample between two valid samples. A future firmware consumer must independently
check source age/order and state resets before these producers are enabled.

Related: #81 and #521 own the larger timestamped control/metric-action integration.
#19 owns historical frame naming and #30 owns the estimator's covariance
coordinate mapping; neither is this admission/transaction defect. Searches for
`send_position_estimate` and `_pos_last` found no existing issue, and broader
uplink/odometry searches found only those related architecture/semantics owners.
