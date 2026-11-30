"""Negative controls: corrected fixtures still reject the original regressions.

These tests are EXPECTED TO FAIL. Production files are never modified; only
per-test objects or an in-memory copy carry the deliberate regressions.
"""
import importlib.util
from pathlib import Path
import sys
from types import ModuleType
import pytest

ROOT=Path('/workspace/scratch/d72739b25af0/worktrees/ci-boundaries-20261201')
for p in (ROOT/'src/mongla_control',ROOT/'src/mongla_control/test',ROOT/'src/mongla_vision'):
    sys.path.insert(0,str(p))
import test_param_replies_survive_concurrency as params


@pytest.mark.parametrize('replies',[
    [('SERVO9_ROLE',2.0),('JS_GAIN_DEFAULT',1.0)],
    [('JS_GAIN_DEFAULT',1.0),('SERVO9_ROLE',2.0)],
])
def test_removing_named_reply_demultiplexing_still_loses_one_value(monkeypatch,replies):
    factory=params._fc
    def without_demux():
        fc=factory()
        fc.note_param_value=lambda msg:None
        return fc
    monkeypatch.setattr(params,'_fc',without_demux)
    params.test_two_concurrent_reads_both_get_their_own_value(replies)


def test_misreading_opencv_scalar_still_prevents_valid_capture(tmp_path,monkeypatch):
    path=ROOT/'src/mongla_vision/test/test_runtime_capture_and_build_contracts.py'
    spec=importlib.util.spec_from_file_location('corrected_capture_test',path)
    testmod=importlib.util.module_from_spec(spec);spec.loader.exec_module(testmod)
    implementation=ROOT/'src/mongla_vision/mongla_vision/calibration/guide_capture.py'
    source=implementation.read_text()
    assert 'sharp = float(stats[0])' in source
    mutant=ModuleType('bad_sharpness_extraction')
    mutant.__file__=str(implementation)
    exec(compile(source.replace('sharp = float(stats[0])','sharp = float(stats)'),str(implementation),'exec'),mutant.__dict__)
    monkeypatch.setattr(testmod,'guide_capture',mutant)
    testmod.test_real_opencv_sharpness_reaches_capture(tmp_path,monkeypatch,False)
