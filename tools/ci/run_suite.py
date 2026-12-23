#!/usr/bin/env python3
"""Every test, in several pytest processes at once, and proof that each ran once.

    python3 tools/ci/run_suite.py src/*/test test                  # 3 lanes
    python3 tools/ci/run_suite.py --lanes 1 src/*/test test        # as one process

Every lane is a plain pytest over the SAME directories, so each one collects the
whole suite. Before it runs a test file, a lane claims it by creating a file in
a shared folder (the root conftest.py); the create is atomic, so exactly one
lane gets it and the others pass over it. Lanes take the next file when they
are free, so no table of test times has to be kept balanced.

What makes the result trustworthy is checked afterwards, from what the lanes
report and not from how the work was shared out:

  * every lane finished, with pytest's own exit code 0;
  * every lane collected the same tests;
  * each collected test has an outcome from exactly one lane.

Anything else exits 1. No option here selects or skips a test.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import published_counts  # noqa: E402

# ROS domains 1 to 99 are the test modules' own (conftest.py); each lane gets
# its share, so two lanes never hear each other's nodes.
DOMAINS = 99


def lane_domains(lanes: int) -> list[tuple[int, int]]:
    """(first, how many) for each lane; the ranges never overlap."""
    span = DOMAINS // lanes
    return [(1 + i * span, span) for i in range(lanes)]


def problems(reports: list[dict | None], codes: list[int]) -> list[str]:
    """Why these lanes are not one complete, passing run; empty when they are."""
    out = [f'lane {i} exited {c}' for i, c in enumerate(codes) if c != 0]
    for i, r in enumerate(reports):
        if r is None:
            out.append(f'lane {i} wrote no report: it did not finish')
    done = [(i, r) for i, r in enumerate(reports) if r is not None]
    if not done:
        return out
    collected = set(done[0][1]['collected'])
    if not collected:
        out.append('no test was collected')
    for i, r in done[1:]:
        if set(r['collected']) != collected:
            diff = sorted(set(r['collected']) ^ collected)
            out.append(f'lane {i} collected a different suite: {diff[:3]} ({len(diff)} differ)')
    ran: dict[str, int] = {}
    for i, r in done:
        for nodeid in r['outcomes']:
            if nodeid in ran:
                out.append(f'{nodeid} ran in lanes {ran[nodeid]} and {i}')
            ran[nodeid] = i
    missing = sorted(collected - set(ran))
    if missing:
        out.append(f'{len(missing)} test(s) never ran: {missing[:3]}')
    bad = [n for _, r in done for n, o in r['outcomes'].items() if o in ('failed', 'error')]
    if bad and all(c == 0 for c in codes):
        out.append(f'a lane exited 0 with failures: {bad[:3]}')
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--lanes', type=int, default=3, choices=range(1, 9))
    ap.add_argument('paths', nargs='+', help='test directories')
    a = ap.parse_args(argv)

    began = time.monotonic()
    with tempfile.TemporaryDirectory(prefix='arati-lanes-') as tmp:
        share = Path(tmp)
        (share / 'claims').mkdir()
        lanes, logs = [], []
        for i, (first, span) in enumerate(lane_domains(a.lanes)):
            log = (share / f'lane{i}.log').open('w+')
            env = dict(os.environ, ARATI_TEST_CLAIMS=str(share / 'claims'),
                       ARATI_TEST_REPORT=str(share / f'lane{i}.json'),
                       ARATI_TEST_DOMAINS=f'{first}:{span}')
            env.pop('ARATI_TEST_SESSION_TMP', None)     # each lane has its own
            lanes.append(subprocess.Popen(
                [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider',
                 '-o', 'faulthandler_timeout=300', '-rs', *a.paths],
                cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT))
            logs.append(log)
        try:
            codes = [p.wait() for p in lanes]
        except KeyboardInterrupt:           # `timeout` ended the run
            print('ERROR: stopped before every lane finished')
            for p in lanes:
                if p.poll() is None:
                    p.send_signal(signal.SIGINT)
            codes = []
            for p in lanes:
                try:
                    codes.append(p.wait(timeout=30))
                except subprocess.TimeoutExpired:
                    p.kill()
                    codes.append(p.wait())
            codes = [c or 1 for c in codes]
        reports = []
        for i, log in enumerate(logs):
            log.seek(0)
            print(f'== lane {i}\n{log.read().rstrip()}')
            log.close()
            path = share / f'lane{i}.json'
            reports.append(json.loads(path.read_text()) if path.is_file() else None)

    wrong = problems(reports, codes)
    outcomes = {n: o for r in reports if r for n, o in r['outcomes'].items()}
    for w in wrong:
        print(f'ERROR: {w}')
    counts = published_counts.group(outcomes)
    if (not wrong and published_counts.complete(counts)
            and published_counts.whole_directories(a.paths, ROOT)):
        published_counts.record(counts, len(outcomes))
    tally: dict[str, int] = {}
    for o in outcomes.values():
        tally[o] = tally.get(o, 0) + 1
    # The last line is the one the CI summary quotes.
    print(', '.join(f'{n} {o}' for o, n in sorted(tally.items(), key=lambda t: -t[1]))
          + f' in {time.monotonic() - began:.0f} s over {a.lanes} lanes: '
          + ('FAIL' if wrong else 'each test ran exactly once'))
    return 1 if wrong else 0


if __name__ == '__main__':
    sys.exit(main())
