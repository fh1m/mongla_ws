"""B16 -- where the calibration-resolution defence actually lives, pinned.

Nothing that turns a box into a bearing scales K for a resolution mismatch: it is given
the size of the picture it works on, and K for that size. The defence is one layer up.

Two halves make a resolution mismatch unreachable, and both are asserted here so
that a future refactor cannot quietly remove one:

  1. `camera_node._fill_calibration` rescales fx/cx/fy/cy by the streamed/
     calibrated ratio before publishing CameraInfo.
  2. `VisionState._on_info` reads `k` and `width`/`height` from the SAME message,
     so the K a bearing is computed from always matches the size it is given.

If either stops being true, bearings are wrong by exactly the resolution ratio --
"every derived angle wrong by 2x, silently", in camera_node's own words.
"""

import ast
import pathlib

import pytest
import sys as _sys_ct
import pathlib as _pl_ct
_sys_ct.path.insert(0, str(_pl_ct.Path(__file__).resolve().parents[3] / 'tools'))
from code_text import code_of  # noqa: E402  (issue #22)


def _src(mod_relpath, func_name):
    """Read a function's source WITHOUT importing (camera_node needs cv2/ROS)."""
    root = pathlib.Path(__file__).resolve().parents[3]
    tree = ast.parse((root / mod_relpath).read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == func_name:
            return ast.get_source_segment((root / mod_relpath).read_text(encoding='utf-8'), node)
    raise AssertionError(f'{func_name} not found in {mod_relpath}')


def test_camera_node_still_rescales_K_to_the_streamed_resolution():
    body = _src('src/arati_vision/arati_vision/camera_node.py', '_fill_calibration')
    assert "sx = info.width / cal['w']" in body, 'the x resolution ratio is gone'
    assert "sy = info.height / cal['h']" in body, 'the y resolution ratio is gone'
    # fx, cx scale with x; fy, cy with y. All four, or the principal point walks.
    for idx, factor in ((0, 'sx'), (2, 'sx'), (4, 'sy'), (5, 'sy')):
        assert f'K[{idx}] *= {factor}' in body, f'K[{idx}] no longer scaled by {factor}'


def test_vision_state_reads_K_and_size_from_one_message():
    """They must be assigned in the same callback, or they can drift apart."""
    body = _src('src/arati_manager/arati_manager/vision_state.py', '_on_info')
    assert '_image_size' in body and '_K' in body, \
        'K and image_size must be latched together from one CameraInfo'
