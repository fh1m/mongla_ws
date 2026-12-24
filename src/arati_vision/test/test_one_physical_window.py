"""One physical interval per image pair (issue #815): the velocity's stamp and the
gyro windows that de-rotate it come from the same pair of mid-exposure times.

Before, exposure correction reached only the published stamp while the gyro was
integrated over the raw stamps minus td: with exposure set, the evidence time and
the rotation window disagreed by half an exposure."""
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from arati_vision.flow import flow_frame  # noqa: E402
from arati_vision.flow.flow_timing import physical_window  # noqa: E402


@pytest.mark.parametrize('src, shift', [('soe', +.008), ('eof', -.008), ('start', 0.), ('', 0.)])
def test_the_window_moves_by_half_the_exposure_by_stamp_convention(src, shift):
    a, b = physical_window(10.0, 0.13, 160, src, 0.003)    # 160 x 100 us = 16 ms
    assert a == pytest.approx(10.0 - 0.13 + shift - 0.003)
    assert b == pytest.approx(10.0 + shift - 0.003)


@pytest.mark.parametrize('exposure, src', [(0, 'soe'), (160, 'soe'), (20, 'soe'), (160, 'eof')])
def test_every_gyro_window_is_the_published_stamps_interval(monkeypatch, exposure, src):
    from test_flow_runtime_contracts import _tracking_node
    t = time.time()
    n = _tracking_node(t)
    n._exposure_units, n._stamp_src, n._td = exposure, src, 0.004
    seen = []
    real = flow_frame.integrate_rate

    def spy(buf, a, b):
        seen.append((a, b))
        return real(buf, a, b)
    monkeypatch.setattr(flow_frame, 'integrate_rate', spy)
    n._evaluate((10., 0.), .01, .13, t, 40)
    assert n.velocities, 'the interval was not measured'
    window = n._window(t, .13)
    # Absolute: a relative tolerance on epoch seconds would allow half an hour.
    assert seen and all(w == pytest.approx(window, abs=1e-6) for w in seen)
    n._mid = True
    assert n._stamp_for(t, .13) == pytest.approx(0.5 * (window[0] + window[1]), abs=1e-6)


def test_no_window_is_built_from_raw_stamps_anywhere_in_the_frame_path():
    """Some gates are not reached by the fixture above; this keeps every gyro
    window of the frame path and the floor reading on the one physical pair."""
    import inspect
    from arati_vision.flow import flow_still
    src = inspect.getsource(flow_frame) + inspect.getsource(flow_still)
    assert '- self._td' not in src, 'a gyro window built from the raw stamps'
    assert src.count('self._window(') >= 5
