"""The ROS job builds and tests the whole stack on both distros, every time (#65).

`.github/workflows/ros.yml` is held to one shape by `tools/ci/ci_contract.py`,
and everything it does is `tools/ci/ci_ros.sh`. These tests run the contract on
the real file, then on each way of quietly weakening it; every mutation must
be refused. The script is held to never turning a failure into a pass.
"""
from __future__ import annotations

import importlib.util
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location('ci_contract', ROOT / 'tools/ci/ci_contract.py')
assert _spec is not None and _spec.loader is not None
contract = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(contract)

ROS = (ROOT / contract.ROS).read_text()
SCRIPT = (ROOT / 'tools/ci/ci_ros.sh').read_text()
RUNNER = (ROOT / 'tools/ci/run_suite.py').read_text()


def test_the_real_workflow_keeps_the_contract():
    assert contract.ros_errors(ROS) == []


@pytest.mark.parametrize('old, new', [
    ('distro: [humble, jazzy]', 'distro: [jazzy]'),                 # a distro dropped
    ('fail-fast: false', 'fail-fast: true'),                       # a sibling cancelled
    ('    timeout-minutes: 90\n', '    timeout-minutes: 90\n    if: false\n'),
    ('    timeout-minutes: 90\n', '    timeout-minutes: 90\n    continue-on-error: true\n'),
    ('run: bash tools/ci/ci_ros.sh', 'run: bash tools/ci/ci_ros.sh || true'),
    ('run: bash tools/ci/ci_ros.sh', 'run: echo bash tools/ci/ci_ros.sh'),
    ('ros:${{ matrix.distro }}-ros-base', 'ros:jazzy-ros-base'),     # one image for both
    ('  push:\n    branches: [main]\n', ''),                          # main never checked
    ('  contents: read', '  contents: write'),
    ('    types: [opened, synchronize, reopened, ready_for_review]',
     '    types: [opened]'),
    ('        run: bash tools/ci/ci_ros.sh\n',
     '        run: bash tools/ci/ci_ros.sh\n        env:\n          PYTEST_ADDOPTS: -k nothing\n'),
])
def test_every_weakening_is_refused(old, new):
    assert old in ROS, old
    assert contract.ros_errors(ROS.replace(old, new, 1)), (old, new)


def test_the_script_never_turns_a_failure_into_a_pass():
    code = '\n'.join(l for l in SCRIPT.splitlines() if not l.lstrip().startswith('#'))
    assert 'set -euo pipefail' in code
    assert '|| true' not in code and '|| :' not in code
    runs = [l for l in code.splitlines() if 'run_suite.py' in l]
    assert len(runs) == 1 and '-m pytest' not in code, runs
    run = runs[0].split('run_suite.py', 1)[1]
    assert run.startswith(' src/*/test test tools/bench/control_bench '), run
    # pytest's own arguments, in the runner: every lane gets all the paths.
    lane = RUNNER[RUNNER.index("'-m', 'pytest'"):].split(']', 1)[0]
    assert '*a.paths' in lane
    assert not re.search(r"'-(k|m|x)'|--deselect|--lf|--maxfail|--ignore",
                         lane.replace("'-m', 'pytest'", '')), lane
    assert code.rstrip().endswith('exit "$rc"')
    assert 'rc=${PIPESTATUS[0]}' in code


def test_a_mirror_blip_is_retried_before_it_fails_a_required_check():
    code = '\n'.join(l for l in SCRIPT.splitlines() if not l.lstrip().startswith('#'))
    retries = code.index('Acquire::Retries "5"')
    assert retries < code.index('apt-get update'), 'retries must be set before apt runs'
    assert 'Fix-Missing' not in code and '--fix-missing' not in code
    mirror = code.index('azure.archive.ubuntu.com')
    assert mirror < code.index('apt-get update'), 'the mirror must be set before apt runs'
    # Both layouts: jammy's sources.list (humble) and noble's deb822 (jazzy).
    assert '/etc/apt/sources.list.d/ubuntu.sources' in code and '/etc/apt/sources.list ' in code


def test_an_unreachable_mirror_fails_the_refresh_so_the_retry_runs(tmp_path):
    """`apt-get update` against one source that answers and one that cannot
    be resolved, for real: it exits 0 by default, which is how a dead mirror
    skipped the retry loop, and non-zero under the mode the script sets."""
    import shutil
    import subprocess
    code = '\n'.join(l for l in SCRIPT.splitlines() if not l.lstrip().startswith('#'))
    mode = code.index('APT::Update::Error-Mode "any"')
    assert mode < code.index('apt-get update'), 'the mode must be set before apt runs'
    if not shutil.which('apt-get'):
        return
    repo = tmp_path / 'repo'
    repo.mkdir()
    (repo / 'Packages').write_text('')
    (tmp_path / 'state' / 'lists' / 'partial').mkdir(parents=True)
    (tmp_path / 'cache' / 'archives' / 'partial').mkdir(parents=True)
    (tmp_path / 'sources.list').write_text(
        f'deb [trusted=yes] file:{repo} ./\n'
        'deb http://no-such-host.invalid/ubuntu jammy main\n')
    base = ['apt-get', 'update', '-qq',
            '-o', f'Dir::Etc::sourcelist={tmp_path}/sources.list',
            '-o', 'Dir::Etc::sourceparts=/nonexistent',
            '-o', f'Dir::State={tmp_path}/state',
            '-o', f'Dir::Cache={tmp_path}/cache',
            '-o', 'Debug::NoLocking=1']
    # The default named, not assumed: on CI this runs after ci_ros.sh has
    # written the strict mode into /etc/apt/apt.conf.d, which a bare run reads.
    lax = subprocess.run(base + ['-o', 'APT::Update::Error-Mode=persistent'],
                         capture_output=True, text=True)
    strict = subprocess.run(base + ['-o', 'APT::Update::Error-Mode=any'],
                            capture_output=True, text=True)
    assert 'Could not resolve' in lax.stderr + strict.stderr, lax.stderr
    assert lax.returncode == 0, 'apt changed its default; re-read this guard'
    assert strict.returncode != 0


def test_an_index_refresh_that_never_succeeds_still_fails_the_job(tmp_path):
    """The retry loop runs for real against an apt-get that always fails: a
    loop whose last command is `sleep` would exit 0 and pass the check."""
    import subprocess
    start = SCRIPT.index('for attempt in')
    loop = SCRIPT[start:SCRIPT.index('done', start) + 4]
    fake = tmp_path / 'apt-get'
    fake.write_text('#!/bin/sh\nexit 100\n')
    fake.chmod(0o755)
    (tmp_path / 'sleep').write_text('#!/bin/sh\nexit 0\n')
    (tmp_path / 'sleep').chmod(0o755)
    env = {'PATH': f'{tmp_path}:/usr/bin:/bin'}
    r = subprocess.run(['bash', '-c', loop + '\necho after'], env=env,
                       capture_output=True, text=True)
    assert r.returncode == 100 and 'after' not in r.stdout
    fake.write_text('#!/bin/sh\nexit 0\n')
    r = subprocess.run(['bash', '-c', loop + '\necho after'], env=env,
                       capture_output=True, text=True)
    assert r.returncode == 0 and 'after' in r.stdout


def test_numpy_stays_below_two_in_ci_too():
    assert '-c kutum/constraints.txt' in SCRIPT
    assert "numpy 2 would break the system cv2" in SCRIPT


def _pin(path, name):
    for line in (ROOT / path).read_text().splitlines():
        m = re.match(rf'{name}\s*==\s*([\w.]+)', line.strip())
        if m:
            return m.group(1)
    return None


def test_ci_resolves_the_vehicles_pymavlink():
    """The decoding tests pin pymavlink's behaviour. An open `>=` let CI pull a
    newer release that decodes SYS_STATUS extended health, so the suite there
    described a library the vehicle does not run. One pin, read from both."""
    vehicle = _pin('kutum/requirements.txt', 'pymavlink')
    assert vehicle, 'kutum/requirements.txt no longer pins pymavlink'
    assert _pin('requirements.txt', 'pymavlink') == vehicle


def test_every_run_publishes_the_bill_of_materials_it_ran_against():
    """#95: a CI result is evidence for one set of package versions. The job
    summary carries them: pip at exact versions, and the installed ROS and
    Python apt packages."""
    code = SCRIPT[SCRIPT.index('echo "### ROS $distro"'):]
    assert 'pip freeze --all' in code
    assert re.search(r"dpkg-query -W .*ros-\$distro-\*.*python3-\*", code)
    assert "grep -v '=$'" in code, 'uninstalled packages would read as installed'
    assert '>> "$summary"' in code


def test_a_stale_package_index_is_refreshed_before_the_install_gives_up():
    """The security archive published a package mid-run and every job that
    held the older index failed on a 404. The install refreshes and retries,
    and still fails for good on the third try."""
    code = SCRIPT
    install = code.index('rosdep install --from-paths')
    block = code[install:code.index('done', install)]
    assert 'apt-get update' in block, 'no index refresh between attempts'
    assert 'exit 100' in block, 'the retry must still fail the job in the end'


PIN = ROOT / 'tools/bench/control_bench/FIRMWARE_PIN'


@pytest.mark.parametrize('hangs, code', [(1, 0), (3, 100)])
def test_a_mirror_that_stops_answering_is_retried_not_waited_for(tmp_path, hangs, code):
    # It never fails, so nothing retried it: Humble sat here for 90 minutes (2026-12-23).
    start = SCRIPT.index('for attempt in 1 2 3; do')
    loop = SCRIPT[start:SCRIPT.index('\ndone\n', start) + 6]
    assert '20m' in loop
    calls = tmp_path / 'calls'
    stubs = {'rosdep': f'echo rosdep >> {calls}\n[ "$(grep -c rosdep {calls})" -gt {hangs} ] || exec /bin/sleep 60',
             'apt-get': 'exit 0', 'sleep': 'exit 0', 'dpkg': f'echo dpkg "$@" >> {calls}'}
    for name, body in stubs.items():
        (tmp_path / name).write_text(f'#!/bin/bash\n{body}\n')
        (tmp_path / name).chmod(0o755)
    done = subprocess.run(['bash', '-c', 'set -euo pipefail\ndistro=humble\n' + loop.replace('20m', '1')],
                          env={'PATH': f'{tmp_path}:/usr/bin:/bin'}, timeout=30, capture_output=True, text=True)
    assert done.returncode == code, done.stdout + done.stderr
    seen = calls.read_text().split('\n')
    assert seen.count('rosdep') == min(hangs + 1, 3)
    assert seen[1] == 'dpkg --configure -a', 'what the end interrupted is finished before the next try'


def test_the_firmware_is_pinned_to_one_exact_commit():
    """A branch name or a short hash moves under us: the bench and the drift
    guard would then pass or fail on a firmware nobody chose (#132)."""
    lines = [l for l in PIN.read_text().splitlines()
             if l.strip() and not l.startswith('#')]
    assert len(lines) == 1, lines
    repo, rev = lines[0].split()
    assert repo == 'https://github.com/Compasless/srot-control-board.git'
    assert re.fullmatch(r'[0-9a-f]{40}', rev), rev


def test_the_pin_is_the_whole_firmware_identity():
    """No candidate patch beside the pin: one commit says which firmware CI ran."""
    bench = PIN.parent
    assert not list(bench.glob('*.patch')) and not list(bench.glob('FIRMWARE_CANDIDATE*'))
    assert not (ROOT / 'tools/ci/apply_firmware_candidate.py').exists()


def test_ci_builds_the_bench_from_the_pin_and_checks_what_it_fetched():
    code = '\n'.join(l for l in SCRIPT.splitlines() if not l.lstrip().startswith('#'))
    assert 'tools/bench/control_bench/FIRMWARE_PIN' in code
    assert 'fetch -q --depth 1 "$fw_repo" "$fw_rev"' in code
    assert '!= "$fw_rev"' in code, 'the fetched commit is not compared with the pin'
    assert 'export SROT_FW_DIR="$fw_dir" SROT_FIRMWARE="$fw_dir"' in code
    assert 'bash tools/bench/control_bench/build.sh' in code
    checked = code.index('!= "$fw_rev"')
    build = code.index('bash tools/bench/control_bench/build.sh')
    assert checked < build, 'never compile a firmware that is not the pin'
    # The pin is a commit on the firmware's own main. CI judges that tree as it
    # is: a patch applied on top would be a firmware nobody else has.
    assert re.search(r'git (-C \S+ )?(apply|am|cherry-pick)\b', code) is None, \
        'CI must not patch the pinned firmware'
    assert 'apply_firmware_candidate' not in code
    run = code.index('run_suite.py')
    assert build < run, 'the bench is built after the tests that need it'
    assert 'tools/bench/control_bench' in code[run:].splitlines()[0]
    assert re.search(r'git (-C \S+ )?(push|commit)', code) is None, \
        'CI only ever reads the firmware repository'


def test_a_hung_test_is_named_and_bounded():
    """A hang held two required jobs for an hour on 2026-12-03 with no name in
    the log. The run is bounded and a slow test dumps every thread's stack."""
    code = '\n'.join(l for l in SCRIPT.splitlines() if not l.lstrip().startswith('#'))
    line = next(l for l in code.splitlines() if 'run_suite.py' in l)
    assert re.search(r'^\s*timeout\b[^|]*\s\d+m\s+python3 tools/ci/run_suite\.py\b', line), line
    assert re.search(r"'-o', 'faulthandler_timeout=\d+'", RUNNER)
