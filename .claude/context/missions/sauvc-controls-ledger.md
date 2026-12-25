# SAUVC controls ledger — each leg, its call, and what proves it

> **State of everything below: BUILT, NEVER FLOWN.** The Arati
> hull has been in water once, driven by hand from Bondor in STABILIZE on ropes
> (`docs/evidence/water.json`); none of the calls below ran there. Every "fixture" entry is
> a loopback check against `FakeSrotBoard`; it proves the command path and the refusals,
> never displacement, heading or depth. An ACK is a command accepted, not a vehicle moved.
> Issue #625 asked for this ledger; controls work is tracked in #618.

Each row names the exact callable on current `main`, its units and frame, the feedback the
host consumes, the safe failure that is verified in code, the fixture evidence, and the wet
truth. A link that is missing points at the issue or PR that owns it, never at "ready".

## Launch and controlled submerge

| | |
|---|---|
| Call | `arati.arm()` then `arati.set_depth(target, timeout=30)` (DSL); `/arati/move` verbs `arm`, `set_depth` |
| Units, frame | `target` metres, **negative below the surface** (depth is reported as altitude) |
| Feedback consumed | board HEARTBEAT armed bit and mode; `SROT_MOVE` terminal ACK with detail (`MOVE_DETAIL_REACHED`, `TIMED_OUT`, `NOT_STARTED`); after a reached `set_depth`, the mode must be DEPTH_HOLD, armed (#609, #620) |
| Verified safe failure | `arm` refused on an UNKNOWN kill switch or a firmware below `FW_BEHAVIOUR_REV_REQUIRED`; a `sauvc_*` start refused without a finite positive `shield_max_depth_m`, or one deeper than the mission's `MAX_DEPTH_M` (#622, #640); a reached depth that ends in STABILIZE is FAILED |
| Fixture evidence | `test_manager_end_to_end.py`, `test_move_failure_reason.py`, `test_sauvc_requires_depth_guard.py` |
| Wet truth | 2026-12-15, six runs at a 0.2 m target: mean 0.202 to 0.211 m, sd 1.5 to 2.7 cm, deepest 0.32 m (measured-bars §124). Not shown: deeper water |

## Video legs: straight outbound and inbound

| | |
|---|---|
| Call | `arati.move_forward(duration, gain=…)` / `move_back` — one `SROT_MOVE`, braked on the board |
| Units, frame | `duration` seconds, `gain` percent of thrust; the board holds heading and depth. **No distance**: a timer is not a position |
| Feedback consumed | the terminal ACK and its detail; progress (`MV_PROG`) |
| Verified safe failure | SURFACE refuses a new move before it reaches the wire (`test_srot_move_respects_surface.py`); cancel sends STOP; a stale armed state becomes unknown |
| Fixture evidence | loopback mission probe on 12748a7d: `arm`, the four translations, `stop`, `disarm` sent opcodes 0-3 in order (#625 comments) |
| Wet truth | none. Distance and straightness need external measurement on the day |

## Video clockwise reversal

| | |
|---|---|
| Call | `arati.yaw_right(180)`; optional `yaw_rate_deg_s` (#624, merged) |
| Units, frame | degrees, relative; positive yaw is a turn to the right (FRD) |
| Feedback consumed | terminal ACK per leg; the facade splits a half turn into legs, because a relative 180 has no direction on the board (measured-bars, "A half turn has no direction") |
| Verified safe failure | an unsupported yaw rate is refused before sending (#624); each sub-leg honours cancel |
| Fixture evidence | `test_arati.py` heading verbs; the #624 wire check (p3 = rate, sign kept) |
| Wet truth | none. The final heading must be confirmed externally |

## Qualification gate transit, both directions

| | |
|---|---|
| Call | `sauvc_qualification` mission; the gate-relative vision path waits for controls to pass |
| Units, frame | timed legs on the board's heading hold |
| Feedback consumed | terminal ACKs; no measured distance (native DIST is experimental: srot #110, a draft) |
| Verified safe failure | the lane depth bound `SAUVC_QUAL_MAX_DEPTH_M` is enforced by the preflight (#640) |
| Fixture evidence | `test_the_sauvc_missions_go_as_planned.py` |
| Wet truth | none |

## Finals navigation (the gate)

| | |
|---|---|
| Call | `sauvc_navigation.gate(arati, course)`: `vision.through`, and metres ahead when it was never seen |
| Units, frame | the gate's place on the board, metres; the forward camera's pixels where the board cannot |
| Feedback consumed | the move's outcome: past it, lost, or time up |
| Verified safe failure | a gate never seen is swum blind and noted as unconfirmed; the flares are tried all the same, because only the referee knows |
| Fixture evidence | `test_the_sauvc_missions_go_as_planned.py`, `test_a_gate_or_a_pole_is_one_move.py` |
| Wet truth | none. Whole-hull passage needs #79's independent wet evidence; the 40-45 s film is #85 |

## Blue drum release

| | |
|---|---|
| Call | `sauvc_target_acquisition.acquire(arati)`: forward `vision.over`, downward `vision.align`, a recheck, then `fire(channel)` |
| Units, frame | the downward camera's pixels; `fire(N)` is **board channel N** (1-16) |
| Feedback consumed | the align outcome; the `FireResult` (FIRED, UNCERTAIN, refused) and the owed-OFF ledger |
| Verified safe failure | a channel outside 1-16 refuses before diving; `fire` refuses a SERVO, disabled or unreadable role; an abort cancels a queued shot even after the next verb (#73, closed) |
| Fixture evidence | `test_payload_completion.py`, `test_arati.py` abort tests, `test_the_sauvc_missions_go_as_planned.py` |
| Wet truth | none. No one observes the ball fall; the release is noted as attempted (#604). The front-to-down handoff is #517 |

## Safe surface

| | |
|---|---|
| Call | `arati.surface()` then `arati.disarm()`, in `finally`, in that order |
| Units, frame | the board's SURFACE mode |
| Feedback consumed | the mode reported back; disarm confirmed on the board's HEARTBEAT |
| Verified safe failure | `surface` and `disarm` bypass the busy gate; disarm runs even if surface raises; a cleanup ending `surface(); stop()` is refused by `test_sauvc_srot_port.py`, because a `SROT_MOVE` leaves SURFACE |
| Fixture evidence | `test_the_bench_board_surfaces.py`, `test_missions_disarm_and_end_on_time.py` |
| Wet truth | none. The Surfacing Square bonus is #608, `blocked: water` |

## What this ledger does not authorise

No experiment, auto-tune or powered test. Every row moves from fixture to wet truth only on
the day, with a human on the kill switch and the result recorded in `docs/evidence/water.json`.
