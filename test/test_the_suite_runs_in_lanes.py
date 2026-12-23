"""tools/ci/run_suite.py: several pytest processes, and each test exactly once.

The runner is what a required check trusts, so these run the real thing on a
small suite of its own: a pass, a failure in one lane, a lane that dies, and the
report checks that nothing real has tripped.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/ci'))
import run_suite  # noqa: E402


@pytest.fixture
def small(tmp_path):
    """A repository with this one's conftest and runner, and four test files."""
    (tmp_path / 'tools/ci').mkdir(parents=True)
    for f in ('conftest.py', 'pytest.ini', 'tools/ci/run_suite.py', 'tools/ci/published_counts.py'):
        shutil.copy(ROOT / f, tmp_path / f)
    (tmp_path / 'test').mkdir()
    for i in range(4):
        (tmp_path / f'test/test_part{i}.py').write_text(
            'import os, time, pathlib, pytest\n'
            '@pytest.mark.parametrize("n", range(3))\n'
            'def test_it(n):\n'
            '    time.sleep(0.05)\n'
            f'    with open(pathlib.Path(__file__).parent / "ran", "a") as f: f.write(f"{i} {{n}} {{os.getpid()}} {{os.environ[\'ROS_DOMAIN_ID\']}}\\n")\n')
    return tmp_path


def _run(root, lanes=2):
    env = {k: v for k, v in os.environ.items() if not k.startswith('ARATI_TEST_')}
    p = subprocess.run([sys.executable, 'tools/ci/run_suite.py', '--lanes', str(lanes), 'test'],
                       cwd=root, env=env, capture_output=True, text=True, timeout=120)
    return p.returncode, p.stdout + p.stderr


def test_every_test_runs_once_and_the_lanes_share_the_work(small):
    code, out = _run(small)
    ran = [l.split() for l in (small / 'test/ran').read_text().splitlines()]
    assert code == 0, out
    assert sorted((a, b) for a, b, _, _ in ran) == sorted(
        (str(i), str(n)) for i in range(4) for n in range(3))
    assert '12 passed' in out.splitlines()[-1] and 'exactly once' in out.splitlines()[-1]
    by_pid = {}
    for _, _, pid, domain in ran:
        by_pid.setdefault(pid, set()).add(int(domain))
    if len(by_pid) == 2:            # one lane may finish before the other starts
        a, b = by_pid.values()
        assert not a & b, 'two lanes shared a ROS domain'


def test_one_failure_in_one_lane_fails_the_run(small):
    (small / 'test/test_part2.py').write_text('def test_it():\n    assert False\n')
    code, out = _run(small)
    assert code == 1 and '1 failed' in out.splitlines()[-1] and 'FAIL' in out.splitlines()[-1]


def test_a_lane_that_dies_fails_the_run(small):
    (small / 'test/test_part1.py').write_text('import os\ndef test_it():\n    os._exit(0)\n')
    code, out = _run(small)
    assert code == 1 and 'wrote no report' in out, out


def test_a_file_that_does_not_import_fails_the_run(small):
    (small / 'test/test_part3.py').write_text('import no_such_module\n')
    assert _run(small)[0] == 1


@pytest.mark.parametrize('reports, codes, word', [
    ([{'collected': ['a', 'b'], 'outcomes': {'a': 'passed'}}], [0], 'never ran'),
    ([{'collected': ['a'], 'outcomes': {'a': 'passed'}},
      {'collected': ['a'], 'outcomes': {'a': 'passed'}}], [0, 0], 'ran in lanes'),
    ([{'collected': ['a'], 'outcomes': {'a': 'passed'}},
      {'collected': ['a', 'b'], 'outcomes': {'b': 'passed'}}], [0, 0], 'different suite'),
    ([{'collected': ['a'], 'outcomes': {'a': 'failed'}}], [0], 'exited 0 with failures'),
    ([{'collected': [], 'outcomes': {}}], [0], 'no test was collected'),
    ([None], [0], 'wrote no report'),
    ([{'collected': ['a'], 'outcomes': {'a': 'passed'}}], [3], 'exited 3'),
])
def test_each_way_to_be_incomplete_is_named(reports, codes, word):
    assert any(word in p for p in run_suite.problems(reports, codes))


def test_a_complete_run_has_no_problem():
    assert run_suite.problems([{'collected': ['a', 'b'], 'outcomes': {'a': 'passed'}},
                               {'collected': ['a', 'b'], 'outcomes': {'b': 'skipped'}}],
                              [0, 0]) == []


@pytest.mark.parametrize('lanes', range(1, 9))
def test_lane_domains_stay_in_range_and_apart(lanes):
    seen = [d for first, n in run_suite.lane_domains(lanes) for d in range(first, first + n)]
    assert len(seen) == len(set(seen)) and min(seen) >= 1 and max(seen) <= 99
