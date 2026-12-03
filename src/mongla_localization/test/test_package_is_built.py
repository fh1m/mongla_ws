"""The build script names packages explicitly, so a new one must be added to it.

What this catches. `build_mongla.sh` does not discover packages, it lists
them. A package added to `src/` and not to that list is never built, never
installed, and on the vehicle its nodes simply do not exist -- while every test
on the dev box passes, because pytest imports from source. The failure surfaces
as "executable not found" in a launch, minutes into a pool session.

Also pins the two places that must agree with each other: every package under
`src/` appears in the build list, and every entry in the build list exists.
"""
from __future__ import annotations

import pathlib
import re

_WS = pathlib.Path(__file__).resolve().parents[3]
_BUILD = _WS / 'build_mongla.sh'


def _src_packages() -> set:
    return {p.name for p in (_WS / 'src').iterdir()
            if (p / 'package.xml').is_file()}


def _built_packages(text: str | None = None) -> set:
    """The packages colcon is actually asked to build: every `--packages-select`
    argument list, with line continuations joined. Comments, echo lines and
    paths that happen to name a package do not count (issues #349, #412: the
    old regex was intersected with src/ first, so a stale name could never be
    reported)."""
    text = _BUILD.read_text() if text is None else text
    joined = re.sub(r'\\\n', ' ', text)
    names = set()
    for line in joined.splitlines():
        line = line.split('#', 1)[0]
        for args in re.findall(r'--packages-select((?:\s+[A-Za-z0-9_]+)+)', line):
            names.update(args.split())
    return names


def test_every_package_in_src_is_in_the_build_script():
    missing = _src_packages() - _built_packages()
    # mongla_interfaces is built by the interfaces-first step, which the script
    # runs separately; it still has to appear somewhere in the file.
    assert not missing, (
        f'these packages exist but are never built: {sorted(missing)}. '
        f'On the vehicle their nodes would not exist at all.')


def test_the_build_script_names_nothing_that_does_not_exist():
    stale = _built_packages() - _src_packages()
    assert not stale, f'build script names packages that are gone: {sorted(stale)}'


def test_mongla_localization_is_among_them():
    # Named explicitly: it is the newest, and a rename that dropped it from the
    # glob would make the test above vacuously pass.
    assert 'mongla_localization' in _built_packages()


def test_a_stale_or_missing_name_in_the_build_script_is_seen():
    """The guard can fail: a selection naming a package that is gone, and a
    package left out, are both visible, and a comment is not a selection."""
    text = ('# mongla_ghost is mentioned here only\n'
            'colcon build --packages-select \\\n    mongla_control mongla_ghost "$@"\n')
    built = _built_packages(text)
    assert built == {'mongla_control', 'mongla_ghost'}
    assert built - _src_packages() == {'mongla_ghost'}
    assert 'mongla_vision' in _src_packages() - built


def _run_sync(tmp_path):
    """Run build_mongla.sh's own sync_dir in a scratch clone."""
    import subprocess
    text = _BUILD.read_text()
    fn = re.search(r'(?ms)^sync_dir\(\) \{.*?^\}', text).group(0)
    repo = tmp_path / 'ws'
    (repo / 'dst').mkdir(parents=True)
    src = tmp_path / 'src'
    src.mkdir()
    subprocess.run(['git', 'init', '-q'], cwd=repo, check=True)
    (repo / 'dst' / 'tracked.py').write_text('repo\n')
    subprocess.run(['git', 'add', '.'], cwd=repo, check=True)
    (repo / 'dst' / 'synced_before.py').write_text('old copy\n')
    (src / 'tracked.py').write_text('mine\n')
    (src / 'synced_before.py').write_text('new copy\n')
    (src / 'fresh.py').write_text('fresh\n')
    out = subprocess.run(['bash', '-c', fn + f'\nsync_dir {src} dst missions'],
                         cwd=repo, capture_output=True, text=True, check=True).stdout
    return repo / 'dst', out


def test_sync_never_replaces_a_tracked_file(tmp_path):
    """Issue #350: a personal file named like a tracked one silently replaced
    it. The tracked file stays and the collision is reported; an untracked
    copy from an earlier sync is still updated, which is what sync is for."""
    dst, out = _run_sync(tmp_path)
    assert (dst / 'tracked.py').read_text() == 'repo\n'
    assert 'WARNING' in out and 'tracked.py' in out
    assert (dst / 'synced_before.py').read_text() == 'new copy\n'
    assert (dst / 'fresh.py').read_text() == 'fresh\n'
