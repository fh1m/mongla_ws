"""A failed test anywhere in a full run turns the published badge red (#480).

The CI run collects `src/*/test test tools/bench/control_bench` in one process,
but the counts mapper knew only the eight suites under `src/` and `test/`, and
the root conftest dropped every outcome it could not map. A failing bench test
next to green suites published "N passing" in green while the run itself had
failed. Every outcome is now grouped somewhere, and the totals see all of them.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools' / 'ci'))

import published_counts as pc       # noqa: E402


def _green_suites():
    out = {}
    for name in pc.SUITE_NAMES:
        path = 'test/t.py' if name == 'test/' else f'src/{name}/test/t.py'
        out[f'{path}::ok'] = 'passed'
    return out


def test_a_failing_bench_test_makes_the_badge_red():
    outcomes = {**_green_suites(),
                'tools/bench/control_bench/test_plant.py::t': 'failed'}
    counts = pc.group(outcomes)
    s = pc.summarise(counts, collected=len(outcomes))
    assert s['failed'] == 1
    assert s['suites']['tools/bench']['failed'] == 1
    assert pc._badge(s).endswith('-red')


def test_an_outcome_under_no_known_suite_still_counts():
    outcomes = {**_green_suites(), 'scratch/test_x.py::t': 'failed'}
    s = pc.summarise(pc.group(outcomes), collected=len(outcomes))
    assert s['failed'] == 1 and s['suites']['other']['failed'] == 1


def test_the_totals_are_every_outcome():
    outcomes = {**_green_suites(),
                'tools/bench/control_bench/test_plant.py::a': 'passed',
                'tools/bench/control_bench/test_plant.py::b': 'skipped'}
    s = pc.summarise(pc.group(outcomes), collected=len(outcomes))
    assert s['passed'] + s['skipped'] == len(outcomes)


def test_a_run_without_the_bench_still_publishes():
    """`pytest` with the repo's testpaths (src test) is a full local run."""
    assert pc.complete(pc.group(_green_suites()))
    partial = dict(list(_green_suites().items())[1:])
    assert not pc.complete(pc.group(partial))
