"""Wrong source, patch bytes or result tree cannot reach candidate execution."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    'command_chain_candidate', ROOT / 'tools/ci/build_command_chain_candidate.py')
candidate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(candidate)


def git(repo, *args):
    return subprocess.run(['git', '-C', str(repo), *args], check=True,
                          capture_output=True, text=True).stdout.strip()


def commit(repo, message):
    git(repo, 'add', '.')
    git(repo, '-c', 'user.name=Fixture', '-c', 'user.email=fixture@example.invalid',
        '-c', 'commit.gpgsign=false', 'commit', '-qm', message)
    return git(repo, 'rev-parse', 'HEAD')


@pytest.fixture
def proposal(tmp_path):
    source = tmp_path / 'read-only-source'
    source.mkdir()
    git(source, 'init', '-q')
    (source / 'value.txt').write_text('old\n')
    (source / 'native_check.py').write_text(
        'from pathlib import Path\n'
        'assert Path("value.txt").read_text() == "new\\n"\n'
        'Path(".git/native-ran").write_text("executed verified candidate\\n")\n')
    (source / 'fail.py').write_text('raise SystemExit(7)\n')
    base = commit(source, 'independent source fixture')
    base_tree = git(source, 'rev-parse', 'HEAD^{tree}')
    (source / 'value.txt').write_text('new\n')
    git(source, 'add', 'value.txt')
    tree = git(source, 'write-tree')
    patch = tmp_path / 'candidate.patch'
    raw = subprocess.run(['git', '-C', str(source), 'diff', '--cached',
                          '--binary', '--full-index'], check=True, capture_output=True).stdout
    patch.write_bytes(raw)
    git(source, 'reset', '--hard', '-q', base)
    data = {
        'repository': 'https://github.com/Compasless/srot-control-board.git',
        'base_commit': base, 'base_tree': base_tree,
        'patch': patch.name, 'patch_sha256': hashlib.sha256(raw).hexdigest(),
        'result_tree': tree, 'native_test': 'native_check.py',
    }
    manifest = tmp_path / 'manifest.json'
    manifest.write_text(json.dumps({'schema_version': 1, 'candidates': {'board': data}}))
    args = argparse.Namespace(candidate='board', manifest=manifest, source=source,
                              destination=tmp_path / 'candidate', evidence=tmp_path / 'evidence')
    return args, data, patch


def write_manifest(args, data):
    args.manifest.write_text(json.dumps({'schema_version': 1, 'candidates': {'board': data}}))


def test_exact_candidate_runs_without_modifying_or_trusting_mirror_head(proposal):
    args, data, _ = proposal
    (args.source / 'later-change.txt').write_text('newer upstream work\n')
    later = commit(args.source, 'later commit is not the pinned base')
    result = candidate.build_candidate(args)
    assert result['status'] == 'native-passed'
    assert result['source_commit'] == data['base_commit']
    assert result['verified_tree'] == data['result_tree']
    assert git(args.destination, 'write-tree') == data['result_tree']
    assert git(args.destination, 'rev-parse', 'HEAD') == data['base_commit']
    assert (args.destination / '.git/native-ran').is_file()
    assert not (args.destination / 'later-change.txt').exists()
    assert git(args.source, 'rev-parse', 'HEAD') == later
    assert git(args.source, 'status', '--porcelain') == ''
    assert (args.source / 'value.txt').read_text() == 'old\n'


@pytest.mark.parametrize('mutation', ['patch', 'commit', 'source_tree', 'result_tree'])
def test_manifest_mutation_never_reaches_candidate_execution(proposal, mutation):
    args, data, patch = proposal
    if mutation == 'patch':
        patch.write_bytes(patch.read_bytes() + b'corruption\n')
    else:
        key = {'commit': 'base_commit', 'source_tree': 'base_tree',
               'result_tree': 'result_tree'}[mutation]
        data[key] = '0' * 40
        write_manifest(args, data)
    with pytest.raises((ValueError, subprocess.CalledProcessError)):
        candidate.build_candidate(args)
    assert not (args.destination / '.git/native-ran').exists()
    evidence = json.loads((args.evidence / 'candidate.json').read_text())
    assert evidence['status'] == 'refused'
    assert 'native_returncode' not in evidence
    assert 'error' in evidence
    if mutation == 'patch':
        assert not args.destination.exists()


def test_wrong_actual_source_is_refused_before_patch_application(proposal):
    args, data, patch = proposal
    (args.source / 'other.txt').write_text('different source commit\n')
    commit(args.source, 'wrong checked-out source')
    with pytest.raises(ValueError, match='source commit mismatch'):
        candidate.apply_candidate(args.source, data, patch)
    assert (args.source / 'value.txt').read_text() == 'old\n'


def test_dirty_source_is_refused_before_patch_application(proposal):
    args, data, patch = proposal
    (args.source / 'unreviewed.txt').write_text('must not enter the candidate\n')
    with pytest.raises(ValueError, match='clean checkout'):
        candidate.apply_candidate(args.source, data, patch)
    assert (args.source / 'value.txt').read_text() == 'old\n'


def test_failed_native_check_is_recorded_and_refuses_the_build(proposal):
    args, data, _ = proposal
    data['native_test'] = 'fail.py'
    write_manifest(args, data)
    with pytest.raises(ValueError, match='native regression failed with exit 7'):
        candidate.build_candidate(args)
    record = json.loads((args.evidence / 'candidate.json').read_text())
    assert record['status'] == 'refused'
    assert record['verified_tree'] == data['result_tree']
    assert record['native_returncode'] == 7


def test_existing_destination_is_never_reset_or_replaced(proposal):
    args, _, _ = proposal
    args.destination.mkdir()
    marker = args.destination / 'keep.txt'
    marker.write_text('unrelated work\n')
    with pytest.raises(ValueError, match='destination already exists'):
        candidate.build_candidate(args)
    assert marker.read_text() == 'unrelated work\n'


@pytest.mark.parametrize('collision', [
    'same', 'evidence-inside-destination', 'destination-inside-evidence',
    'evidence-inside-source', 'destination-inside-source', 'symlink',
])
def test_colliding_paths_are_refused_without_writing_even_failure_evidence(proposal, collision):
    args, _, _ = proposal
    args.destination.mkdir()
    marker = args.destination / 'candidate.json'
    marker.write_text('unrelated work\n')
    if collision == 'same':
        args.evidence = args.destination
    elif collision == 'evidence-inside-destination':
        args.evidence = args.destination / 'new-evidence'
    elif collision == 'destination-inside-evidence':
        args.evidence = args.destination.parent
    elif collision == 'evidence-inside-source':
        args.evidence = args.source / 'new-evidence'
    elif collision == 'destination-inside-source':
        args.destination = args.source / 'new-candidate'
    else:
        args.evidence.symlink_to(args.source, target_is_directory=True)
    with pytest.raises(ValueError, match='disjoint directories'):
        candidate.build_candidate(args)
    assert marker.read_text() == 'unrelated work\n'
    assert git(args.source, 'status', '--porcelain') == ''
    assert not (args.source / 'new-candidate').exists()
    assert not (args.source / 'new-evidence').exists()
    assert not (marker.parent / 'new-evidence').exists()


@pytest.mark.parametrize('name', ['board', 'bridge'])
def test_committed_manifest_pins_full_native_patches(name):
    data, patch = candidate.read_candidate(candidate.MANIFEST, name)
    assert len(data['candidate_commit']) == 40
    assert len(data['target_environments']) == (2 if name == 'board' else 1)
    assert b'diff --git a/.github/workflows/' in patch.read_bytes()
    assert 'not published' in data['status']
