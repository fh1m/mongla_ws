# Restore firmware output and operation-result invariants

Several runtime paths could report success for incomplete work, retain a test
output after disarm, or corrupt shared persistence state. The physical power
switch also treated an unreadable encoder as a reason to retain its previous ON
state. This local patch makes these behaviors explicit and testable while keeping
the current controller gains, physical thresholds and parameter defaults.

## Changes

- Correct MS5837 second-order compensation order and the 30BA warm branch (#442;
  root's independently implemented/validated driver change).
- Cut and latch second-board thruster power on invalid AS5600 reads. Require a
  valid OFF-zone sample before recovered ON can restore it; retain the six-byte
  packet and add fault reason 2 plus KILL_FAULT telemetry (#447).
- Clear test overrides on disarm and gate both publisher and backend output by
  the disarmed snapshot. Construct initial RMT DShot stop frames correctly
  (#454, #455).
- Transfer CoB integral effort in output units and conserve the already-computed
  current-cycle demand when moving effort into trim (#456).
- Publish sticky motor-detect start/terminal markers with uint32 run ID and a
  conclusive-motor mask. Partial FAIL or ABORT cannot be mistaken for success
  from direction lines alone (#472).
- Serialize UART/LoRa command and NVS work on Task_MAVLink through a bounded inbox.
  Preserve receive time, reject full/expired queued requests without accepted ACKs,
  and retain original source/target identity (#484).
- Address mission transfer replies to their requester and restrict upload items
  to the active peer and intended target (#485). Mission execution is still absent.
- Release the movement admission lock before heartbeat snapshot/TX; suppress
  reports from invalid snapshots; retain sequence-bound reached, timed-out and
  cancelled results through publication and TX retry. DIVE timeout stops the old
  depth goal and adopts measured depth only under existing validity checks
  (existing cross-stack #84 / board #36 and PR #8 discussion).
- Validate finite integral motor/servo/relay selectors before casting, retaining
  existing actuator ranges (separate new cross-stack selector finding).

## Contract and rollout

Behaviour revision is **15**. The companion's expected revision and motor-detect
result parser must change together. Older firmware cannot confirm the new detect
success contract; missing/malformed/mismatched evidence remains unconfirmed.
MV_STATE values, movement type numbers and command IDs are unchanged.
PARAM_DEFAULTS_VER remains **4**, so existing stored tuning is retained.

`JETSON_COMMS.md` and focused protocol notes document the result messages, kill
reason compatibility, command ownership, movement outcomes and delivery limits.
No new gain or physical timeout is introduced.

## Validation

Ten actual-source host behavioral families pass, including both second-board
polarities. The five applicable unchanged-interface fixtures fail on the original
baseline. The selector probe records baseline/fixed outputs using the actual
command bodies. Full modified command/stream/task units pass host syntax checks
for both PICO and RMT. Root's manufacturer-reference MS5837 probe changes from
7/9 failures to 9/9 passes. The full patch applies cleanly to the pinned baseline.

There was no PlatformIO target build, hardware access, flash or deployment.
Host shims do not establish RTOS timing, real library ABI, DShot waveform quality,
sensor calibration, MOSFET wiring or wet vehicle performance. Clean builds of all
three targets and the listed bench measurements remain required.

## Remaining risks

This patch does not solve the control-output watchdog/queued-arming and calibration
admission issues in board #75, the ESP32 flash blackout in #47, all live-parameter
data races, full operation request correlation, or hull geometry/allocator and RPM
control tuning. These limits are recorded in the design report; they should not
be closed based on this patch. UART TX acceptance does not guarantee delivery.

## Logical review groups

| Group | Main paths | Verification |
|---|---|---|
| Driver arithmetic | lib/MS5837 | Root's independent manufacturer-reference probe |
| Power cut and reason | second_board, espnow driver/protocol, LoRa task, sensor field, stream | second_board, espnow |
| Disarm and stop frame | control/output tasks, dshot_out | disarm, dshot |
| Integral transfer | PID, attitude/depth wrappers, feedforward | trim |
| Detect result lifecycle | calibration, shared state, command/stream/control task | calibration_reports |
| Dispatch ownership | command_inbox, commands, MAVLink/LoRa tasks | inbox |
| Mission transfer | mission.cpp/.h | mission |
| Movement/heartbeat outcomes | movement, shared state, commands/stream/control task | movement |
| Selector boundaries | integerInRange and three dispatch cases | channel_selectors, standalone portable probe |

Shared task/state/stream files contain more than one group. The isolated selector
patch is supplied for separate logical review; the full patch remains the coherent
integration deliverable. No commit or remote branch was created.
