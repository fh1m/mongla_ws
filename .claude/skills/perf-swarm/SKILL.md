---
name: perf-swarm
description: Test a list of performance hypotheses for the vision or control path one by one, each proved live before it is measured, and return a ranked table of proven gains and disproved ideas. Use when asked to make something faster, or when several optimisations compete.
---

# /perf-swarm

Several ideas, one harness, a ranked answer. Each idea is an `/ab` run; this skill is the
loop around them and the ledger that survives a session limit. The usual losses it prevents:
an A/B on a hardcoded flag, a guess about frame starvation that measured nothing, and a
thread setting that deadlocked (2026-11 Hailo work, report card 2026-12-17).

## Steps

1. **List the hypotheses** (6 to 10), each one sentence: the knob, the metric, the expected
   direction. Say which harness measures it (`tools/bench/`, `tools/studies/`). Check the
   usage line: each hypothesis costs a run, so cut the list to what the window allows and
   say which were cut.
2. **Open the ledger first**: `.agent/perf-<topic>.md` (ignored by git), one row per
   hypothesis: status, the command, median, spread, verdict. Write a row after every run,
   before the next starts, so a limit loses nothing.
3. **For each hypothesis, in order**, run `/ab` steps 2 to 6: prove the knob is read and
   changes behaviour (print the effective value inside the process), real data, a broken
   input that the harness scores badly, 3 runs each arm (5 when the gain is small), a
   timeout on every run. A knob that cannot be proved live is INVALID, not a null.
4. **One agent at a time.** A `haiku-researcher` may run a hypothesis in its own worktree
   (`isolation: "worktree"`) while you read the last result; never two (CLAUDE.md §12).
   Trust its numbers only after reading its raw output and diff.
5. **Combine only clear wins** (gain outside the spread), rerun the composed benchmark and
   the package tests, then one PR per independent win with the numbers in the body.
6. **Record the losers** in `measured-bars.md` or the ledger the change names: a tested
   null is a finding.

## Output

A table: hypothesis, verdict (WIN / NULL / LOSS / INVALID), median and spread for each arm,
the command that reproduces it. Nothing in it that was not measured.
