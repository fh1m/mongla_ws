"""Which artifact a bare model STEM resolves to, per machine.

Stem identity is what keeps missions, `ClassRef` and `arati.use('<stem>')`
backend-agnostic: the same `gate_sharks` is a `.pt` on a dev box and a
`.hef` on the Pi. The resolution order is the
only thing that makes that true, and getting it wrong is silent -- a stale
`.pt` of the same stem runs at 3 Hz and looks like a slow chip.
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arati_vision.detection.yolo import _resolve_model_path   # noqa: E402


@pytest.fixture
def tree(tmp_path, monkeypatch):
    """A fake source models/ dir, so these do not depend on what is checked in."""
    models = tmp_path / 'models'
    models.mkdir()
    monkeypatch.setattr('arati_vision.detection.yolo._find_src_models_dir',
                        lambda: models)
    monkeypatch.delenv('ARATI_HEF_DIR', raising=False)
    _runs(monkeypatch, 'hailo_platform')                 # the vehicle, whatever this computer has
    return models


def _runs(monkeypatch, *modules):
    monkeypatch.setattr('arati_vision.detection.yolo._has', lambda m: m in modules)


def _touch(d, name):
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_bytes(b'\0')
    return str(d / name)


def test_an_explicit_path_is_passed_through(tree):
    assert _resolve_model_path('/abs/x.hef') == '/abs/x.hef'
    assert _resolve_model_path('/abs/x.pt') == '/abs/x.pt'


def test_the_compiled_artifact_wins_over_the_source_weights(tree):
    """The .pt is kept beside the .hef (it is what the .hef was built from).
    Resolving to it would run PyTorch on a Pi -- 3 Hz, and nothing says why."""
    _touch(tree, 'gate.pt')
    _touch(tree, 'gate.hef')
    assert _resolve_model_path('gate').endswith('gate.hef')


def test_the_pt_is_still_the_fallback_on_a_box_with_no_accelerator(tree):
    _touch(tree, 'gate.pt')
    assert _resolve_model_path('gate').endswith('gate.pt')


@pytest.mark.parametrize('runs, takes', [
    (['hailo_platform'], 'gate.hef'), (['hailo_platform', 'torch'], 'gate.hef'),        # the vehicle; one with both
    (['torch'], 'gate.pt'),                                                             # a dev box, the simulator
    ([], 'gate.hef')])                                                                  # a vehicle whose runtime broke: it must say so
def test_the_weights_are_taken_where_nothing_runs_the_compiled_one(tree, monkeypatch, runs, takes):
    _touch(tree, 'gate.pt')
    _touch(tree, 'gate.hef')
    _runs(monkeypatch, *runs)
    assert _resolve_model_path('gate').endswith(takes)
    assert _resolve_model_path(str(tree / 'gate.hef')).endswith('gate.hef'), 'a path spelled out is taken as it is'


def test_with_no_weights_beside_it_the_compiled_one_stays(tree, monkeypatch):
    _touch(tree, 'gate.hef')
    _runs(monkeypatch, 'torch')
    assert _resolve_model_path('gate').endswith('gate.hef')


def test_ARATI_HEF_DIR_is_read(tree, tmp_path, monkeypatch):
    """`kutum/env.sh` exports this on the vehicle. Until it was read, the export
    was a lie."""
    hefs = tmp_path / 'hailo_models'
    _touch(hefs, 'gate.hef')
    monkeypatch.setenv('ARATI_HEF_DIR', str(hefs))
    assert _resolve_model_path('gate') == str(hefs / 'gate.hef')


def test_ARATI_HEF_DIR_beats_a_stale_stem_in_the_tree(tree, tmp_path, monkeypatch):
    """The failure this exists to stop: the env names the artifact compiled for
    THIS machine, and a same-stem .pt in the source tree silently wins if the
    tree is searched first."""
    _touch(tree, 'gate.pt')
    hefs = tmp_path / 'hailo_models'
    _touch(hefs, 'gate.hef')
    monkeypatch.setenv('ARATI_HEF_DIR', str(hefs))
    assert _resolve_model_path('gate').endswith('hailo_models/gate.hef')


def test_an_unset_or_empty_env_does_not_change_a_dev_box(tree, monkeypatch):
    _touch(tree, 'gate.pt')
    for val in ('', '   '):
        monkeypatch.setenv('ARATI_HEF_DIR', val)
        assert _resolve_model_path('gate').endswith('gate.pt')


def test_a_stem_missing_from_the_env_dir_falls_through_rather_than_failing(
        tree, tmp_path, monkeypatch):
    """A Pi carries some stems as HEFs and others not. Pointing at the dir must
    not make every other stem unresolvable."""
    _touch(tree, 'other.pt')
    hefs = tmp_path / 'hailo_models'
    _touch(hefs, 'gate.hef')
    monkeypatch.setenv('ARATI_HEF_DIR', str(hefs))
    assert _resolve_model_path('other').endswith('other.pt')


def test_a_tilde_in_the_env_is_expanded(tree, tmp_path, monkeypatch):
    """`kutum/env.sh` writes `~/hailo_models`, and an unexpanded tilde is a
    directory that does not exist -- which falls through silently."""
    home = tmp_path / 'home'
    _touch(home / 'hailo_models', 'gate.hef')
    monkeypatch.setenv('HOME', str(home))
    monkeypatch.setenv('ARATI_HEF_DIR', '~/hailo_models')
    assert _resolve_model_path('gate').endswith('hailo_models/gate.hef')


LFS_POINTER = (b'version https://git-lfs.github.com/spec/v1\n'
               b'oid sha256:' + b'0' * 64 + b'\nsize 7104317\n')


def test_a_git_lfs_pointer_is_refused_by_name_never_loaded(tree):
    """The weights are in Git LFS. A clone without `git lfs pull` (CI checks
    out with lfs: false) holds a 130-byte pointer named gate_sharks.hef; handed
    to HailoRT it fails as a corrupt HEF, far from the cause. Refuse it here,
    with the fix."""
    (tree / 'gate_sharks.hef').write_bytes(LFS_POINTER)
    with pytest.raises(FileNotFoundError, match='git lfs pull'):
        _resolve_model_path('gate_sharks')


def test_a_pointer_in_hef_dir_is_refused_too(tree, tmp_path, monkeypatch):
    hef = tmp_path / 'hefs'
    hef.mkdir()
    (hef / 'octagon.hef').write_bytes(LFS_POINTER)
    monkeypatch.setenv('ARATI_HEF_DIR', str(hef))
    with pytest.raises(FileNotFoundError, match='git lfs pull'):
        _resolve_model_path('octagon')


def test_a_pointer_in_the_installed_share_is_refused_too(tmp_path, monkeypatch):
    monkeypatch.setattr('arati_vision.detection.yolo._find_src_models_dir', lambda: None)
    monkeypatch.delenv('ARATI_HEF_DIR', raising=False)
    share = tmp_path / 'share'
    (share / 'models').mkdir(parents=True)
    (share / 'models' / 'octagon.hef').write_bytes(LFS_POINTER)
    import ament_index_python.packages as aip
    monkeypatch.setattr(aip, 'get_package_share_directory', lambda _p: str(share))
    with pytest.raises(FileNotFoundError, match='git lfs pull'):
        _resolve_model_path('octagon')
