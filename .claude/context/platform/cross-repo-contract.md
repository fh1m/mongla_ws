# Cross-repo contract — mongla_ws ↔ SROT ↔ Bondor

This is `mongla_ws`'s copy of the shared agent instructions. Each sibling repo carries the same
**Shared invariants** section verbatim in its `AGENTS.md`.

## The system

```
Raspberry Pi 5 + Hailo-8  ──USB serial 115200──  SROT board  ──1 Mbaud UART──  RP2350 Pico ── T200s
  mongla_ws (this repo):                          "Hengla"                      thruster/RPM
  ROS 2 Jazzy, Hailo detection,                (srot-control-board)
  missions, payload, mission DSL                      │
                                                       └── LoRa ── Bondor (srot-ground-station)
```

Standard direct USB uses 115200. For disarmed qualification against the optional
SROT `esp32-usb-1m` build, export `SROT_USB_BAUD=1000000` for manager bring-up and
its preflight check. `connect` and `srot_autotune` accept `--baud 1000000`.
Bondor's own serial settings must match when it owns the USB port.
With the standard firmware, unset `SROT_USB_BAUD` and use 115200.

**No router, no network hop.** The Pi 5 connects to the board's USB-C port directly. Bondor is a
parallel, independent link and is **not** in the control path.

> The companion is the Raspberry Pi 5 + Hailo-8 AI HAT (root `CLAUDE.md`;
> [`the-shift.md`](../../../docs/the-shift.md)). The `mongla_ws` and `/mongla/*` names are
> kept for the test vehicle's tooling.

| Repo | Owns |
|---|---|
| **mongla_ws** (here) | perception, mission logic, the action/DSL surface, payload decisions |
| **srot-control-board** | every real-time control loop at 500 Hz, arming, all failsafes |
| **srot-ground-station** | parameters, calibration, tuning, motor test, manual piloting |
| **srot-esc-flasher** | one-time bench tool; Bluejay onto the ESCs (precondition for RPM) |

**The division is deliberate: the Pi does perception; the board does control.** See
[`vision-control-split.md`](vision-control-split.md) for the vision half of that contract.

---

## Shared invariants (identical in every repo's AGENTS.md)

These are **co-owned across repos**. Changing one unilaterally breaks a partner silently — no
exception is raised, the vehicle just behaves wrong.

1. **The wire constants are frozen unless changed on both sides in the same PR.**
   `MAV_CMD_SROT_MOVE = 31000`; the `SROT_MOVE` p1 type codes and their ordering; the
   `FlightMode` integers; `PCA_RELAY_BASE_CH = 8`; `MAVLINK_BAUD = 115200`;
   `GCS_FAILSAFE_MS = 5000`.
   We mirror them in `src/mongla_control/mongla_control/fc/srot_protocol.py` — **our one
   copy** — and `test_srot_protocol_drift.py` reads the firmware headers directly and fails on
   divergence. (The code names it `CMD_SROT_MOVE`, not `MAV_CMD_SROT_MOVE` — same value, cosmetic
   naming difference only, if you go grepping for the doc's exact identifier.)

2. **`movement::Type` is append-only.** The wire mapping is `mv_type = wire + 1`, so inserting
   a value silently renumbers every verb after it — `move_forward` would become a strafe.

3. **Every command reaches exactly one terminal ACK.** `ACCEPTED` / `CANCELLED` / `FAILED` /
   `DENIED`, plus `TEMPORARILY_REJECTED` on a mutex miss. `IN_PROGRESS` is not terminal. An
   action client that never gets a terminal result **hangs** — worse than any error.

4. **Depth sign: `VFR_HUD.alt` is negative below the surface.** `MonglaState.depth_m` carries
   it unchanged (the ROS field is `depth_m`; on the wire it is `VFR_HUD.alt`), and consumers do arithmetic on it — the flow node's height above the floor
   is `pool_depth_m + depth_m` (`flow/flow_math.py`). A sign flip does not error; it makes
   every such number plausible and wrong. We shipped exactly that bug once and it was
   invisible until read.

5. **A heartbeat ≥ 1 Hz is mandatory** or the board surfaces after `GCS_FAILSAFE_MS`.

6. **Never break the contract to fix a bug.** If the right fix changes the wire, say so and
   coordinate — do not add a compensating hack on one side. Both codebases are in active
   development; a clean change on both sides is cheaper than a workaround that outlives its
   reason.

---

## DIST and velocity uplink rollout (proposed)

Coordinate [firmware PR #23](https://github.com/Compasless/srot-control-board/pull/23)
with the companion uplink admission in [#590](https://github.com/fh1m/mongla_ws/pull/590).
The current distance verbs remain refused on SROT while the firmware and captured
velocity stream are verified.

1. Qualify the velocity feed while disarmed, before enabling a distance command.
   The direct companion sends MAVLink 2 `VISION_SPEED_ESTIMATE` (103). The
   Mongla/SROT convention is body FRD: positive X is forward, positive Y is right.
   Values are in m/s, with positive finite horizontal variances in covariance
   entries 0 and 4. Vertical velocity is unavailable from this feed.
2. `usec` is the velocity estimate's capture time on the board clock. Check the
   actual stream after reconnect and board reboot. The receiver must reject
   old, future, repeated and out-of-order captures so a retransmission cannot
   restore motion authority. Confirm source IDs, sign and clock on a disarmed
   replay, including a delayed stream and an interrupted stream. Please provide
   the firmware and companion commits, observed capture age, update interval and
   the board-reported accepted samples. Position estimate (102) can be reviewed
   separately since this move does not consume position packets.
3. Review the append-only command together. Command 31000, p1=10, p2=signed
   metres, p3=speed cap in m/s, p4=0 for surge or 1 for sway, p5=timeout seconds
   are the proposed fields. Confirm limits, defaults and a firmware capability
   signal before registering this mapping in Mongla and Bondor. Bondor's radio
   path should continue to carry operator traffic while the velocity feed stays
   on direct USB.
4. Re-run native and bench scenarios for refusal with no fresh feed, timeout,
   stale feed during motion, cancellation, disarm, mode takeover and failsafe.
   Require one terminal ACK addressed to the move's sender, with the outcome
   bound to its command sequence. Verify accelerometer axes on the board and
   complete a measured wet run before enabling distance commands in missions.

## Rules specific to this repo

**`srot_protocol.py` is the one copy.** Every SROT wire constant lives there and nowhere else.
There are four copies system-wide (firmware `config.h`, `shared/lora_telem_proto.h`, Bondor's
`protocol.ts`, ours) and they are hand-maintained by design — three repos, three languages.
The drift test is what makes that safe. Do not add a fifth copy.

**Read `JETSON_COMMS.md` for the wire, but verify against the firmware source.** The board's
docs have drifted from its code repeatedly, and we have been misled by it — a documented
"clamped at ≥ 0" that was not clamped, a "brake to a halt" that coasts, a four-result ACK table
missing a fifth result. When a doc and the code disagree, **the code is ground truth.**

**Workarounds for firmware defects must be documented and self-retiring.** The precedent: we
carried a host-side brake while `MOVE_STOP` applied zero thrust, with a drift test that **failed
when the firmware fixed it** — and when it did, the brake was deleted rather than braking twice.
What replaced it is an interlock, not a workaround: `check_behaviour_rev()` refuses to arm a
board below `FW_BEHAVIOUR_REV_REQUIRED`, because older firmware coasts on `stop`. Any future
workaround needs the same exit.

**Send findings upstream, ranked by what blocks us.** `srot-control-board/JETSON_FEEDBACK.md`
is ours to maintain. It is filtered to "what can the companion not fix from its own side" —
not general firmware review.

**There is one board and one backend.** `SrotFC` is the only driver; there is no backend
selector and no `_is_srot` branch to add. The Pixhawk path lives on the tag
`last-with-pixhawk-and-sim` and is not ported back. A verb the board cannot run does not exist
— a missing low-level capability is a firmware pull request, not a host-side emulation.

---

## Ownership, settled 2026-08-07 after the water test

**We develop `mongla_ws` only.** No agent working in this repo writes code in
`srot-control-board`, `srot-ground-station` or `srot-esc-flasher` any more — the firmware and
GCS teams own those, with their own agents. Our obligation to them is exactly one thing:
**stay in harmony**, and prove it mechanically.

| direction | mechanism |
|---|---|
| **them → us** | a **pull request on `mongla_ws`** ([#5](https://github.com/fh1m/mongla_ws/pull/5) is the template). They never commit to `main` directly. The firmware lead holds WRITE here since 2026-12-04 so a PR's checks can be re-run. Rulesets keep the rest the owner's: a PR comes from a fork (branches and tags here are the owner's), and it reaches `main` only with the owner's review (`.github/CODEOWNERS`), after the four required checks. A fork's workflows run with a read-only token, so CI runs only code the owner has merged. |
| **us → them** | a **pull request on their repo**, appending a numbered Round to `TASKS_FROM_DUBURI_WS.md` ([srot-control-board#1](https://github.com/RakibulIslam1/srot-control-board/pull/1) is the template). Symmetric with the above: a PR is a *request*, and they merge it. |
| **proof of harmony** | `Mongla_others/srot-control-board` is our **read-only mirror** of the firmware. Fast-forward it to the flashed baseline, then run `test_srot_protocol_drift.py` — it reads their headers directly and fails on any divergence. |

**We hold WRITE on their repo, so the discipline is ours to keep, not GitHub's.** Never push
to their `main`, never edit their C/C++, and never "helpfully" fix a firmware defect in their
tree — describe it, cite `file:line` against a named commit, and suggest a fix they can reject.
The reason is not politeness: their agent reasons about code it wrote, and a silent edit from
us breaks that. Work on a `mongla-ws/<topic>` branch, then **return the mirror to their `main`
and re-run the drift suite** — a checked-out feature branch would make the mirror lie about
what is flashed, which is the one thing it exists to tell the truth about.

**Caution: Cite line numbers against a commit, and re-verify them at write time.** Round 8 inherited
`task_control_loop.cpp:236-237` from an earlier round; the depth call had moved to `:240-241`.
A stale citation in a cross-repo PR sends someone to the wrong function in their own code.

So the routine when a firmware revision lands is fixed and short:

```bash
git -C Mongla_others/srot-control-board fetch origin && git -C Mongla_others/srot-control-board merge --ff-only origin/main
SROT_FW_DIR=$PWD/Mongla_others/srot-control-board python -m pytest src/mongla_control/test/test_srot_protocol_drift.py -q
# then bump FW_BEHAVIOUR_REV in srot_protocol.py to the new rev and document what it means
# then move the commit in tools/bench/control_bench/FIRMWARE_PIN, in its own pull request
```

**Key point: CI judges against one pinned firmware commit.** The ROS job fetches the
firmware read-only at the commit in `tools/bench/control_bench/FIRMWARE_PIN`, builds the
control bench from it (the board's own mixer, attitude, depth and feedforward sources,
compiled for the host) and runs its 94 tests, and the drift suite reads the same checkout.
Before 2026-11-11 both ran only on a dev box, against whatever its mirror held: the mirror
was two months behind `main` and nothing said so. A local `build.sh` now prints a warning
when the checkout is not the pinned commit. Moving the pin is how a new firmware revision
is accepted: the pull request that moves it is the run that proves the bench and the wire
still match.

**Caution: A green drift suite proves the wire matches, not that the vehicle behaves the same.**
Rev 7 passed clean while shipping `FRAME_REVERSE`, which inverts every axis on our hull —
a *param*, invisible to a header-reading test. Read the release's commits, not only its rev
number, and record any behaviour delta in the `FW_BEHAVIOUR_REV` comment block.

## When your change crosses a repo boundary

1. Say so explicitly in the commit message, naming the other repo.
2. Update `srot_protocol.py` and expect the drift test to fail until the other side lands —
   that is the design, not a problem.
3. If it changes the wire, update `JETSON_COMMS.md` on the board side too.
4. If it is a firmware defect we cannot fix here, add it to `JETSON_FEEDBACK.md` with a
   `file:line` and a concrete suggested fix, not just a complaint.

## Standing safety gate

The board's **depth loop has never run closed in `AUTO`**, the mode every move verb enters. It
closed in `DEPTH_HOLD` once, in the firmware team's 2026-08-06/07 water test on the old hull,
where the `DEPTH_HOLD` to `AUTO` transition crashed the board. The sign was inverted until
2026-07-30 and the Bar30 was not fitted while it was written. Two bench checks
(`DUBURI_WS_INTEGRATION.md:295-301`) gate every dive-dependent verb: DEPTH_HOLD must push back
toward the latched depth when the sensor is hand-moved, and a forced leak failsafe must
**ascend**. A successful in-air `move_forward` does not count as partial validation.
