"""Accepted settings survive both phases of an asynchronous load: the class
filter (#552) and the scalar conf and max_det (#554)."""
import threading
from types import SimpleNamespace

import pytest

from mongla_vision import detector_setup as S


class _Detector:
    def __init__(self, allowlist):
        self.allowlist = allowlist

    def update_allowlist(self, allowlist):
        self.allowlist = allowlist


class _LoadingNode(S.DetectorSetupMixin):
    """Real load/callback methods; no ROS node or accelerator is constructed."""

    def __init__(self):
        self._swap_lock = threading.Lock()
        self._stopping = threading.Event()
        self._det = None
        self._registry = {}
        self._model_epoch = 1
        self._pending_allowlist = ['gate']
        self._pending_model_conf = ''
        self._single_model_name = 'fixture'
        self._published = []

    def get_logger(self):
        return SimpleNamespace(**{name: lambda *a, **k: None for name in
                                  ('info', 'error', 'warning', 'fatal')})

    def _publish_classes(self, _value):
        pass

    def _publish_model_classes(self):
        pass

    def _publish_vision_info(self):
        pass

    def _publish_generation_reset(self):
        if self._det is not None:
            self._published.append((self._model_epoch, self._det.allowlist))


@pytest.mark.parametrize('during', ['construct', 'final_settings'])
def test_accepted_filter_is_applied_before_ready_generation(monkeypatch, during):
    node = _LoadingNode()
    initial_allow = node._pending_allowlist
    made = _Detector(initial_allow)

    def change_filter():
        result = node._on_parameter_change([
            SimpleNamespace(name='classes', value='drum_blue')])
        assert result.successful

    def construct(**_kwargs):
        if during == 'construct':
            change_filter()
        return made

    def final_settings(_det):
        # Force the legal schedule: the constructor returned, then the ROS
        # callback accepts a filter before the new model is installed. This
        # was after the loader's pending-filter read but before its lock.
        if during == 'final_settings':
            change_filter()

    monkeypatch.setattr(S, 'make_detector', construct)
    node._apply_assoc_conf = final_settings
    node._load_single_model_async(
        model_path='fixture', device='auto', conf=.45, iou=.5,
        imgsz=640, half=False, max_det=100, allowlist=initial_allow)
    assert node._det is made
    assert node._pending_allowlist == made.allowlist == ['drum_blue']
    assert node._published == [(3, ['drum_blue'])]


class _ScalarDetector(_Detector):
    def __init__(self, allowlist, conf, max_det):
        super().__init__(allowlist)
        self.conf, self.max_det = conf, max_det

    def update_conf(self, value):
        self.conf = value

    def update_max_det(self, value):
        self.max_det = value


@pytest.mark.parametrize('during', ['construct', 'final_settings', 'after_ready'])
def test_scalar_settings_accepted_during_load_reach_the_ready_model(monkeypatch, during):
    node = _LoadingNode()

    def change(phase):
        if phase == during:
            result = node._on_parameter_change([
                SimpleNamespace(name='conf', value=0.8),
                SimpleNamespace(name='max_det', value=3)])
            assert result.successful

    def construct(**kw):
        change('construct')
        return _ScalarDetector(kw['class_allowlist'], kw['conf'], kw['max_det'])

    monkeypatch.setattr(S, 'make_detector', construct)
    node._apply_assoc_conf = lambda _det: change('final_settings')
    node._load_single_model_async(
        model_path='fixture', device='auto', conf=0.45, iou=0.5,
        imgsz=640, half=False, max_det=100, allowlist=node._pending_allowlist)
    change('after_ready')     # the positive control: a model already live
    assert (node._det.conf, node._det.max_det) == (0.8, 3)


def test_a_load_with_no_late_change_keeps_its_construction_settings(monkeypatch):
    node = _LoadingNode()
    monkeypatch.setattr(S, 'make_detector', lambda **kw: _ScalarDetector(
        kw['class_allowlist'], kw['conf'], kw['max_det']))
    node._apply_assoc_conf = lambda _det: None
    node._load_single_model_async(
        model_path='fixture', device='auto', conf=0.45, iou=0.5,
        imgsz=640, half=False, max_det=100, allowlist=node._pending_allowlist)
    assert (node._det.conf, node._det.max_det) == (0.45, 100)
