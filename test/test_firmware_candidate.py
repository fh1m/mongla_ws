"""A proposed firmware pair is identified by base, patch bytes and resulting tree."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('firmware_candidate', ROOT / 'tools/ci/apply_firmware_candidate.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def git(repo, *args):
    return subprocess.run(['git', '-C', str(repo), *args], check=True,
                          capture_output=True, text=True).stdout.strip()


@pytest.fixture
def proposal(tmp_path):
    repo = tmp_path / 'isolated-board'
    repo.mkdir()
    git(repo, 'init', '-q')
    (repo / 'config.h').write_text('#define REV 14\n')
    git(repo, 'add', 'config.h')
    git(repo, '-c', 'user.name=Fixture', '-c', 'user.email=fixture@example.invalid',
        '-c', 'commit.gpgsign=false', 'commit', '-qm', 'independent test base')
    base = git(repo, 'rev-parse', 'HEAD')
    (repo / 'config.h').write_text('#define REV 15\n')
    patch = tmp_path / 'candidate.patch'
    # Keep the newline in the exact bytes git produced.
    raw = subprocess.run(['git', '-C', str(repo), 'diff', '--binary'], check=True,
                         capture_output=True).stdout
    patch.write_bytes(raw)
    git(repo, 'add', 'config.h')
    tree = git(repo, 'write-tree')
    git(repo, 'reset', '--hard', '-q', base)
    manifest = tmp_path / 'candidate.json'
    data = {'base_commit': base, 'patch': patch.name,
            'patch_sha256': hashlib.sha256(raw).hexdigest(), 'result_tree': tree}
    manifest.write_text(json.dumps(data))
    return repo, manifest, patch, data


def test_exact_proposal_is_applied_without_claiming_an_upstream_commit(proposal):
    repo, manifest, _, data = proposal
    result = module.apply_candidate(repo, manifest)
    assert git(repo, 'rev-parse', 'HEAD') == data['base_commit']
    assert git(repo, 'write-tree') == result['verified_tree'] == data['result_tree']
    assert (repo / 'config.h').read_text() == '#define REV 15\n'
    assert 'no board deployment' in result['validation_scope']


@pytest.mark.parametrize('corruption', ['patch', 'base', 'dirty', 'tree'])
def test_an_unverifiable_pair_is_never_accepted(proposal, corruption):
    repo, manifest, patch, data = proposal
    if corruption == 'patch':
        patch.write_bytes(patch.read_bytes() + b'corrupted\n')
    elif corruption == 'base':
        data['base_commit'] = '0' * 40
    elif corruption == 'dirty':
        (repo / 'unexpected.txt').write_text('unreviewed\n')
    else:
        data['result_tree'] = '0' * 40
    manifest.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        module.apply_candidate(repo, manifest)
    if corruption != 'tree':
        assert (repo / 'config.h').read_text() == '#define REV 14\n'


def test_committed_pair_manifest_identifies_the_reviewed_patch_bytes():
    data = json.loads(module.MANIFEST.read_text())
    patch = module.MANIFEST.parent / data['patch']
    assert hashlib.sha256(patch.read_bytes()).hexdigest() == data['patch_sha256']
    assert data['base_behaviour_revision'] == 14
    assert data['candidate_behaviour_revision'] == 15
    assert 'not board main' in data['status']
