---
name: control-tuning
description: How a gain, filter, rate or mixer setting on the SROT board is changed here, from a log to a water A/B. Use before proposing or changing any controller parameter (DEPTH_*, ATC_*, MOT_*, ALLOC_*, filter cutoffs), or when a hold jerks, bounces, drifts or saturates.
---

# Control tuning

The board flies the vehicle at 500 Hz; the host never closes a loop the board holds. So a
tuning change is a firmware parameter (or a firmware pull request), and it is judged on the
board's own trace, never on reasoning. Textbook PID advice is not enough here: the 2026-12-15
depth jerk was a derivative acting on barometer noise, which a textbook loop does exactly.

## Steps

1. **Name the symptom as a number from a log.** Run
   `python3 tools/pool/srot_replay.py <tlog> --review` and quote the failing bar
   (`depth_sd_m`, `tilt_rms_deg`, `thrust_step_sd`, `armed_holes`, `esc_temp_c`) and the
   board health per hold (NAV_TIMING, srot #202). No number, no change.
2. **Trace the chain before touching a gain** (CLAUDE.md, "Fix the chain"): sensor, filter,
   error, P/I/D terms, feedforward, allocator, saturation, thrust curve, ESC. Read which stages
   `srot_protocol.CTRL_TRACE_FIELDS` carries before assuming one is logged. A gain change
   that hides a sensor or saturation defect is a symptom fix; use `systematic-debugging`.
3. **Identify, then tune.** Fit what the log can give (the yaw fit of 12-15: 0.109 output per
   rad/s, R2 0.87). Check saturation first: the board's `MIX_SAT_V` and `MIX_SAT_H` named
   values (1 armed sample in 3512 below 1 on 12-15). Derivative on measurement and filtered,
   never on error; integral reset and clamp across mode changes. Those are the depth-hold failures
   other underwater autopilots report (an I-term carried into a new hold, full thrust on entry):
   discuss.bluerobotics.com threads 8993, 15256 and 21004.
4. **Score it on the control bench** (`tools/bench/control_bench/`, the firmware's own control
   code at the pinned commit, flying a model plant). It says what the code does, never how
   the water moves. Its firmware revision must match the change.
5. **Write the water bar before the water.** One variable per run, the bar and what would
   falsify it written in the bead first (`/ab`). Read the board's stored value after the
   change: NVS beats a changed default until PARAM_DEFAULTS_VER moves, so a default merged in
   firmware may never reach a board that saved the old one.
6. **Change one parameter at a time** with `ros2 run mongla_manager connect --param-set NAME
   VALUE` (disarmed, manager stopped, `--params-out` snapshot first). A default that should
   change for every board is a firmware pull request, not a parameter.
7. **Record the result, negative included,** in `measured-bars.md` with the method and the
   conditions. A value that was not measured in water says so.

## Never

- A host-side loop to fix a board-side response.
- Raising a gain to cover a late or noisy measurement: ask for the data instead (CLAUDE.md,
  "We own the chain").
- Two parameters in one water run.
