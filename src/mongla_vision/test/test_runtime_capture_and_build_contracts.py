"""Exercise calibration and model/data inputs at their real API boundaries."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from mongla_vision.calibration import guide_capture


ROOT = Path(__file__).resolve().parents[3]


def _tool(path):
    spec = importlib.util.spec_from_file_location(Path(path).stem, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('invalid', [False, True])
def test_real_opencv_sharpness_reaches_capture(tmp_path, monkeypatch, invalid):
    gray = np.full((400, 480), 255, np.uint8)
    for y in range(7):
        for x in range(9):
            gray[60+y*40:60+(y+1)*40, 60+x*40:60+(x+1)*40] = 255*((x+y) % 2)
    state = guide_capture.State(8, 6, str(tmp_path), [(1, 1, 0)] * 2)
    state.raw = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    actual = cv2.estimateChessboardSharpness
    calls = 0

    def bounded(*args, **kwargs):
        nonlocal calls
        calls += 1
        if calls == 2:
            state.stopped = True
        result = actual(*args, **kwargs)
        if invalid:
            return ((float('nan'), *result[0][1:]), result[1])
        return result

    monkeypatch.setattr(cv2, 'estimateChessboardSharpness', bounded)
    monkeypatch.setattr(guide_capture, 'HOLD_S', 1e-9)
    guide_capture.detect_loop(state, 480)
    assert calls == 2
    captures = list(tmp_path.glob('cal_*.png'))
    if invalid:
        assert captures == []
    else:
        assert len(captures) == 2
        assert 0 <= state.sharp <= guide_capture.MAX_SHARPNESS_PX


@pytest.mark.parametrize('score', [0.9, 0.0])
def test_range_studies_consume_actual_detection_records(monkeypatch, score):
    class Session:
        def __init__(self, *args, **kwargs):
            pass

        def get_inputs(self):
            return [SimpleNamespace(name='images')]

        def run(self, *args):
            return [np.array([[[320.], [180.], [80.], [40.], [score]]])]

    class Video:
        def __init__(self, *args):
            pass

        def isOpened(self):
            return True

        def get(self, *args):
            return 10

        def set(self, *args):
            pass

        def read(self):
            return True, np.zeros((360, 640, 3), np.uint8)

        def release(self):
            pass

    monkeypatch.setitem(sys.modules, 'onnxruntime', SimpleNamespace(InferenceSession=Session))
    conf = _tool('tools/studies/conf_vs_range.py')
    monkeypatch.setitem(sys.modules, 'conf_vs_range', conf)
    approach = _tool('tools/studies/approach_band.py')
    monkeypatch.setattr(cv2, 'VideoCapture', Video)
    monkeypatch.setattr(sys, 'argv', ['study', '--model', 'fake', '--video', 'fake', '--frames', '1'])
    assert conf.main() == 0
    rows = approach.sample('fake', ['fake'], 1, 0.05)
    if score:
        assert rows[0][0] == pytest.approx((40 / 360, score))
        det = conf.detect(Session(), 'images', np.zeros((360, 640, 3), np.uint8), 0.05)[0]
        assert (det.w, det.h, det.cx, det.cy) == (80., 40., 320., 180.)
    else:
        assert rows == {}


def test_holdout_rebuild_refuses_before_changing_existing_data(tmp_path):
    holdout = _tool('tools/studies/pool_holdout.py')
    rng = np.random.default_rng(141)
    sources = []
    for name, split, cls in [('held', 'test', 'gate'), ('other', 'train', 'flare')]:
        source = tmp_path / name
        (source / split / 'images').mkdir(parents=True)
        (source / split / 'labels').mkdir()
        (source / 'data.yaml').write_text(f'names: [{cls}]\n')
        cv2.imwrite(str(source / split / 'images/frame.png'), rng.integers(0, 256, (64, 96, 3), np.uint8))
        (source / split / 'labels/frame.txt').write_text('0 .5 .5 .2 .2\n')
        sources.append(source)
    out = tmp_path / 'output'
    holdout.build(sources, 'held', out, classes='coarse')
    before = {str(p.relative_to(out)): p.read_bytes() for p in out.rglob('*') if p.is_file()}
    with pytest.raises(FileExistsError, match='empty|new'):
        holdout.build(sources, 'held', out, classes='fine')
    assert before == {str(p.relative_to(out)): p.read_bytes() for p in out.rglob('*') if p.is_file()}
    fine = holdout.build(sources, 'held', tmp_path / 'fine', classes='fine')
    assert fine['sources']['other']['train'] == 0
    assert not list((tmp_path / 'fine/train/images').iterdir())


def test_compile_exports_the_requested_checkpoint_and_size(tmp_path, monkeypatch):
    compile_tool = _tool('tools/bench/hailo_compile.py')
    pt = tmp_path / 'best.pt'
    pt.write_bytes(b'weights one')
    onnx = pt.with_suffix('.onnx')
    onnx.write_bytes(b'previous graph')
    calls = []

    def export(argv, **kwargs):
        assert kwargs['check'] is True
        calls.append((Path(argv[-2]).read_bytes(), int(argv[-1])))
        onnx.write_bytes(calls[-1][0] + str(calls[-1][1]).encode())

    monkeypatch.setattr(compile_tool.subprocess, 'run', export)
    assert compile_tool.export_onnx(pt, 640) == onnx
    pt.write_bytes(b'weights two')
    compile_tool.export_onnx(pt, 640)
    compile_tool.export_onnx(pt, 320)
    compile_tool.export_onnx(pt, 320)
    assert calls == [(b'weights one', 640), (b'weights two', 640),
                     (b'weights two', 320), (b'weights two', 320)]
    assert onnx.read_bytes() == b'weights two320'
