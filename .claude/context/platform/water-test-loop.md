# The water-test loop — how a pool day becomes bars, defaults and the next plan

Water time is the scarcest thing this project has. A pool day that ends with a feeling ("it
was smoother") is spent; one that ends with numbers that change a default, a bar or the next
plan is invested. This page is the loop that turns the second kind into the habit. It was
written from the 2026-12-14 and 2026-12-15 sessions (`srot-integration.md`, *First water* and
*Second water*; measured-bars §122, §124, §125).

## The loop

1. **Bars first.** Before the vehicle goes in, every test on the plan has a pass line written
   down, and what would falsify it. A number scored after the run is an opinion
   (CLAUDE.md §9). The standing bars are `REVIEW_BARS` in `tools/pool/srot_replay.py`.
2. **Record everything the board can say.** The manager records the wire (`board_*.tlog` in the
   run folder). Turn the board's PID trace on before the first dive, or the review has nothing
   to score:
   `ros2 run mongla_manager connect --param-set CTRL_TRACE 1`
   (disarmed, manager stopped; it is saved, so check it is still 1 rather than assume it).
3. **Review the same way every time**, the evening of the session, never by hand:
   `python3 tools/pool/srot_replay.py --review ~/mongla_runs/<run>/board_<stamp>.tlog`
   Every armed hold is scored: depth sd, roll and pitch rms, output chatter, trace holes, and
   the heave trim the hull needs. Exit 1 means a bar was missed.
4. **A finding goes to exactly one home**, in the same commit as anything it changes:

   | the finding is | it goes to |
   |---|---|
   | a number (a noise level, a rate, a trim) | `measured-bars.md`, a new section |
   | a gain that flew better | the firmware default (`include/config.h`, a Hengla pull request), `water_board_set.py`, which `bringup_check` grades the board against, and the ledger |
   | a missing measurement | an upstream ask (`upstream/`), never a host workaround alone |
   | a hardware cause (buoyancy, a blocked jet) | a drawing for the hull team, from the CAD (`tools/site/fig_buoyancy.py`) |
   | a way the review missed it | a new bar or a new column in `--review` |
   | a claim it corrects | the claim, edited, with a pointer to the section that corrected it |

5. **The next plan starts from what was missed**, below.

## What the loop has produced so far

| finding | where it lives now |
|---|---|
| `MOT_SPIN_MIN` 0.15 made the vertical pair bang-bang | firmware default 0.03; water set |
| `DEPTH_D` on the pressure rate reversed the verticals 5-6 times a second | default `DEPTH_D` 0.2, `DEPTH_FLTE` 2, `DEPTH_SLEW` 2 |
| what jerk remains is D on 0.8 cm of pressure noise | srot #193, `DEPTH_EST_W` 3: the ICM fused into the depth rate (§125) |
| a `DEPTH_HOLD` to `AUTO` entry reset the depth target | srot #192, merged |
| roll P 0.135 was four times what this hull held with on 2026-12-15 | superseded on 2026-12-18 once the depth loop stopped shaking the hull: defaults are the set flown for the video (roll 0.13, pitch 0.12, roll I 0.05; srot #218, §129) |
| relative 90s add their overshoots | missions turn to absolute headings taken from leg 1 |
| floating, the hull reads 0.10-0.17 m deep | zero once, untouched; a surface target at the float depth (bead dy1) |
| the hull is top-heavy submerged | `docs/imgs/readme/buoyancy.webp`: foam up, ballast down, jets clear |
| no armed stream holes, seven disarmed ones | `--review` bar `armed_holes` 0; the disarmed cause is bead qvf |
| ESP-NOW kill link dies about 15 cm down, outputs inhibited | srot #214, `KILL_ESC_WIT` 1: the ESCs witness thruster power |
| `set_depth` never arrived on a differentiated raw depth | srot #217, the fused rate and a 5 cm band; `--review` scores every dive: one held 10 s that never came within 5 cm fails |
| the depth loop buzzed at 1.7 Hz and shook roll and pitch | `DEPTH_VEL_P` 1.0, `DEPTH_SLEW` 0.3 (§129); `--review` bar `heave_buzz_1_3hz` 0.20 (0.59 before, 0.06 after), and live at the pool in Batighor's Hold instrument (Thrust view) with every other trace bar, so a change between dives is scored before the next one |
| thrusters flicked through zero 3 to 4 times a second | srot #216, `MOT_REV_HYST` 0.04; `--review` bar `reversals_per_s` 0.5, printed per output |
| the stern pusher rolls each leg 2 to 4 degrees | `ATC_RAT_RLL_I` 0.05: 0.7 to 1.5 degrees (§129) |
| `surface()` disarmed at -0.17 m and the hull sank | `SURFACED_M` 0.06 (#788) |

## What the vehicle is, measured

Each line is a measurement on this hull, not a datasheet.

- **Plant.** Roll and pitch: about 100 rad/s² of angular acceleration per unit output, yaw about
  60, about 100 ms of delay from command to motion. Restoring in roll and pitch is negative
  (-4 to -10 rad/s² per radian): left alone submerged, it tips. The roll wobble at 0.88 s sits
  at the rate loop's crossover, which is why roll P came down rather than up.
- **Trim.** Holding 0.2 m takes +0.044 to +0.066 of full heave upward; roll and pitch outputs sit
  near -0.012. Yet disarmed at 0.4-0.5 m the hull rose about 10 cm/s every time. The two disagree
  about net buoyancy, and the plan below settles it before anyone adds or removes foam for it.
- **Depth sensor.** About 0.8 cm of white noise per sample, three quarters of it above 2 Hz, armed
  or not. Any derivative of it is mostly noise; that is why D is small and why the rate now comes
  from the ICM.
- **Output chatter.** In the untethered holds each output's 50 ms step had an sd of 0.016 to
  0.050 of full; `--review` prints it per output, which is how a single noisy channel shows.
- **Starting at the surface** (the first untethered video): the vertical tunnels draw air and
  splash until the hull is a few centimetres down. Start each run from a hand-held submerged
  position, or expect the first second of depth to be wrong.

## Autotune, after these lessons

The board's `AUTOTUNE` mode runs a relay on each axis and sets gains from the limit cycle, inside
an envelope of a quarter to four times the gains it started from. So it inherits the starting
point: run it only from the flown set (now the firmware defaults), never from a reset board.
Run it after the buoyancy fix, not before: on a hull with negative restoring the roll relay
measures the instability, not the plant, and the gains it returns are for a hull that is about to
change. Score what it produces with `--review` against a hold with the flown set, in the same
session; keep the better one, and record both in the ledger.

## The next water test, in order

Every line has its bar. A failure early stops the lines after it.

| # | test | bar | why now |
|---|---|---|---|
| 1 | bench, before leaving: firmware main flashed, `bringup_check` passes on the water set, `CTRL_TRACE` 1 | exits 0 | a draft build or the trace off wastes the day |
| 2 | foam moved to the drawing; disarmed, held under, tilted 20 degrees and let go | swings back level, does not flop | the restoring term is the hull's, not the controller's |
| 2b | disarmed at 0.3 m, held still, then released | rise rate measured; slightly positive means 1-5 cm/s | settles the trim contradiction above |
| 3 | zero depth floating untouched, then read it floating for 30 s | within 2 cm of 0 | bead dy1; SURFACE targets depend on it |
| 4 | `DEPTH_HOLD` at 0.3 m for 60 s, `DEPTH_EST_W` 3 then 0 | `--review`: thrust step sd at or under 0.012 with 3, and lower than with 0 | §125's fix, in water |
| 5 | the same hold: heave trim and roll/pitch outputs | heave trim within ±0.02 | the buoyancy fix, measured |
| 6 | `AUTOTUNE` from the flown set, then the same hold | `--review` no worse than test 4 | gains for the new hull |
| 7 | two absolute 90s and a 180 | each within 2 degrees, no swing back above 5 degrees/s | bead o1e, the yaw integrator |
| 7b | the same turns with `ATC_RAT_YAW_FF` 0.08, then 0 | overshoot at or under 1 degree with 0.08, and less than with 0 | measured-bars §126; fitted on 12-15, never flown |
| 7c | every hold above: `--review` ESC temperatures and VIBRATION | hottest ESC under 90 deg C; no accelerometer clipping | §126; VIBRATION decides the RPM notch |
| 8 | `move_left` then `move_right`, 3 s each, filmed from above | the hull goes the named way | sway direction has never been recorded |
| 9 | `surface` under power from 0.4 m, nothing else | reaches the float depth, no stall at full power | never run free |
| 10 | the video run, with the kill switch pressed only at the surface | the run's own `surface` and `disarm` end it | data after a kill is a hand, not the hull |
