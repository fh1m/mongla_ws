# Trigger capability registry correction

This supplement follows mission prerequisite commit
`1146093a051b25b0b519321319279c6ceef6ec44` with separate commit
`7ec356df442cc428e7650d643d06605c04473768` on
`audit/navigation-prerequisite-20261201`.

The changed file is
`src/mongla_vision/test/test_no_capability_is_built_and_unreachable.py`.
Only the explanatory text for the existing deferred `trigger_stamps.py` entry
changes; the helper remains in `DEFERRED`, with no production caller introduced.

The note now distinguishes the user's declared external-trigger capability on
the DECXIN AR0234 front cameras and GXVISION S1MO3 downward camera from observed
installed hardware. The downward trigger input is intentionally unwired. No
camera identity, actual wiring, accepted exposure or electrical timing was read
back during this change.

The previous claim that only a decode plus one call remained is replaced with
the actual operational dependencies: firmware trigger/events, clock epochs and
uncertainty, measured trigger-to-exposure behavior, frame/exposure lineage,
bounded pairing and loss/restart refusal. Wet stereo geometry and its mission
consumers remain separate qualification work.

## Verification and historical scope

Only the affected deferred-registry checks were run: **4 passed, 7 deselected**.
They check named reasons/paths and prevent a deferred capability from silently
becoming an active production import. No hardware, new integration experiment,
or broad optional test run occurred. Whitespace checks pass.

The original seven-file mission bundle and its `MANIFEST.json` remain unchanged
as the `1146093a` snapshot. This supplement supersedes the deferred-trigger prose
finding in `FINAL_SCOPE_REVIEW.md`; that finding is now corrected in source.
The earlier 25 mission source-test results keep their original source identity.
The later combined branch head is `7ec356df442cc428e7650d643d06605c04473768`.
Its full ROS publication/CI status is owned by the final integration report.
