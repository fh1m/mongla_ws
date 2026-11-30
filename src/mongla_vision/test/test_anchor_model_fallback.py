"""Exercise the real anchor builder with only model/device boundaries stubbed.

No ROS node, accelerator, ONNX runtime or model weights are opened. Temporary
artifact names drive the production globbing and backend-selection branches.
"""
from contextlib import ExitStack
import os
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from mongla_vision.lock_setup import LockSetupMixin


class _Node(LockSetupMixin):
    def __init__(self, model='', prefer_hef=False):
        self.params = {'anchor_model': model, 'anchor_xfeat_hef': prefer_hef}
        self._anchor = None
        self._anchor_period = 1.0 / 4.5
        self.logs = []
        self.preloads = 0

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, warn=self.logs.append,
                               warning=self.logs.append)

    def _load_bank(self):
        self.preloads += 1


class TestAnchorModelFallback(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.explicit = self.root / 'explicit'
        self.env_models = self.root / 'environment'
        self.historical = self.root / 'historical'
        for directory in (self.explicit, self.env_models, self.historical):
            directory.mkdir()
        self.calls = []
        self.hef_error = RuntimeError('stubbed Hailo loader failure')
        self.patches = ExitStack()
        self.addCleanup(self.patches.close)

        def hailo(path):
            self.calls.append(('hef', path))
            if self.hef_error is not None:
                raise self.hef_error
            return SimpleNamespace(kind='hef', path=path)

        def onnx(path):
            self.calls.append(('onnx', path))
            return SimpleNamespace(kind='onnx', path=path)

        def bank(backend, *, period_s):
            return SimpleNamespace(backend=backend, period_s=period_s,
                                   _cap=64, shortlist_k=lambda: 2)

        modules = {}
        for name, attribute, constructor in (
            ('bank', 'CheckpointBank', bank),
            ('xfeat_onnx', 'XFeatONNX', onnx),
            ('xfeat_hailo', 'XFeatHailo', hailo),
        ):
            full_name = 'mongla_vision.anchor.' + name
            module = ModuleType(full_name)
            setattr(module, attribute, constructor)
            modules[full_name] = module
        self.patches.enter_context(patch.dict(sys.modules, modules))
        self.patches.enter_context(patch.dict(
            os.environ, {'MONGLA_HEF_DIR': str(self.env_models)}))
        # Keep discovery independent of the developer's installed weights;
        # do not change HOME or open a real model.
        expanduser = os.path.expanduser
        self.patches.enter_context(patch(
            'os.path.expanduser',
            side_effect=lambda path: (str(self.historical)
                                      if path == '~/hailo_models'
                                      else expanduser(path))))

    @staticmethod
    def artifact(directory, name):
        path = directory / name
        path.touch()
        return str(path)

    def assert_backend(self, node, kind, path):
        self.assertIsNotNone(node._anchor, '\n'.join(node.logs))
        self.assertEqual(node._anchor.backend.kind, kind)
        self.assertEqual(node._anchor.backend.path, path)
        self.assertEqual(node.preloads, 1)

    def test_explicit_hef_failure_prefers_onnx_beside_it(self):
        hef = self.artifact(self.explicit, 'xfeat_chosen.hef')
        onnx = self.artifact(self.explicit, 'xfeat_sibling.onnx')
        self.artifact(self.env_models, 'xfeat_environment.onnx')
        node = _Node(hef)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)
        self.assertEqual(self.calls, [('hef', hef), ('onnx', onnx)])
        self.assertTrue(any('stubbed Hailo loader failure' in log
                            for log in node.logs))

    def test_explicit_hef_failure_uses_environment_onnx_when_no_sibling(self):
        hef = self.artifact(self.explicit, 'xfeat_chosen.hef')
        onnx = self.artifact(self.env_models, 'xfeat_environment.onnx')
        node = _Node(hef)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)

    def test_explicit_hef_failure_can_use_historical_directory(self):
        hef = self.artifact(self.explicit, 'xfeat_chosen.hef')
        onnx = self.artifact(self.historical, 'xfeat_historical.onnx')
        node = _Node(hef)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)

    def test_explicit_hef_failure_without_onnx_preserves_cause_and_disables(self):
        hef = self.artifact(self.explicit, 'xfeat_chosen.hef')
        node = _Node(hef)
        node._build_anchor()
        self.assertIsNone(node._anchor)
        self.assertEqual(node.preloads, 0)
        self.assertEqual(self.calls, [('hef', hef)])
        self.assertTrue(any('anchor DISABLED: RuntimeError: '
                            'stubbed Hailo loader failure' in log
                            for log in node.logs), '\n'.join(node.logs))
        self.assertFalse(any('UnboundLocalError' in log for log in node.logs))

    def test_successful_explicit_hef_does_not_fall_back(self):
        self.hef_error = None
        hef = self.artifact(self.explicit, 'xfeat_chosen.hef')
        self.artifact(self.explicit, 'xfeat_sibling.onnx')
        node = _Node(hef)
        node._build_anchor()
        self.assert_backend(node, 'hef', hef)
        self.assertEqual(self.calls, [('hef', hef)])

    def test_explicit_onnx_does_not_try_accelerator(self):
        onnx = self.artifact(self.explicit, 'xfeat_chosen.onnx')
        node = _Node(onnx, prefer_hef=True)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)
        self.assertEqual(self.calls, [('onnx', onnx)])

    def test_automatic_hef_load_failure_still_falls_back(self):
        hef = self.artifact(self.env_models, 'xfeat_automatic.hef')
        onnx = self.artifact(self.env_models, 'xfeat_automatic.onnx')
        node = _Node(prefer_hef=True)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)
        self.assertEqual(self.calls, [('hef', hef), ('onnx', onnx)])

    def test_automatic_onnx_preference_still_wins(self):
        self.artifact(self.env_models, 'xfeat_automatic.hef')
        onnx = self.artifact(self.env_models, 'xfeat_automatic.onnx')
        node = _Node(prefer_hef=False)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)
        self.assertEqual(self.calls, [('onnx', onnx)])

    def test_automatic_environment_directory_precedes_historical_preference(self):
        onnx = self.artifact(self.env_models, 'xfeat_environment.onnx')
        self.artifact(self.historical, 'xfeat_historical.hef')
        node = _Node(prefer_hef=True)
        node._build_anchor()
        self.assert_backend(node, 'onnx', onnx)
        self.assertEqual(self.calls, [('onnx', onnx)])

    def test_no_automatic_artifact_disables_only_the_anchor(self):
        node = _Node()
        node._build_anchor()
        self.assertIsNone(node._anchor)
        self.assertEqual(node.preloads, 0)
        self.assertEqual(self.calls, [])
        self.assertTrue(any('anchor DISABLED: FileNotFoundError:' in log
                            for log in node.logs), '\n'.join(node.logs))


if __name__ == '__main__':
    unittest.main()
