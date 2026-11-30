# Initial report CI failure and evidence-file correction

The first publication of [report PR #541](https://github.com/fh1m/mongla_ws/pull/541)
tested head `5703eb33374679fc6a3c701baa53d4d2bca8766e` through GitHub merge
`af510bf519d5096d633b0d8e013a266e20d51222`. Both source trees are
`19d33ce8a3a50469ec3c69c6753336d08bb2d783`.
[Run 46517488144](https://github.com/fh1m/mongla_ws/actions/runs/46517488144)
failed after all eight packages built successfully. Each distribution reported
**one failed, 5,859 passed, 73 skipped and 1,188 warnings**.

The sole failure was
`test/test_no_emoji.py::test_no_tracked_file_holds_an_emoji`.
Two preserved Bondor desktop stdout files were named `npm-ci.txt` and
`production-build.txt`, so the existing source-text check scanned the generated
checkmark characters in those logs.

## Preserved receipts

- [Original result and job/full-log hashes](pr541-initial-ros-ci-result.json).
- [Actual source/test-merge binding](pr541-initial-ci-source.json).
- [Verbatim failure/build/result excerpts](pr541-initial-ros-ci-extract.log).

The complete source logs were checked against their recorded hashes and byte
sizes. Only the compact receipts are included here; original job links remain
in the result. The failure excerpt is itself a raw `.log` record.

## Narrow correction

Only the two retained destination filenames change to
`npm-ci.log` and `production-build.log`. Their bytes and hashes remain unchanged.
The original source-workspace filenames and raw CI `result.json` /
`artifact-hashes.json` are preserved. The
[explicit artifact path map](../bondor-desktop/ARTIFACT_PATHS.json) binds those
original names to the retained logs; all 29 desktop artifact hash entries still
match through that map.

No source assertion, policy or exemption is changed. The actual failed
no-emoji guard and the existing 105 package guards are run against the final
staged package, alongside byte/hash and relative-link checks. Their outcome is
recorded in the package's [validation record](../../PACKAGE_VALIDATION.json).
Fresh full report CI follows publication of this correction; this appendix
does not claim that later run has already passed.

The host implementation and separately stacked mission implementation have
their own exact full ROS results. This report packaging failure does not
replace those results and is not hidden by them.
