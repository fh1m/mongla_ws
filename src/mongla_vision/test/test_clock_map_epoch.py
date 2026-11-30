"""A fit must not revive a mapping invalidated while its snapshot was fitted."""
import numpy as np
import pytest

from mongla_vision.flow.flow_timing import ClockMap


@pytest.mark.parametrize('offset', [98., -1.])
def test_clock_step_during_fit_refuses_the_old_snapshot(monkeypatch, offset):
    clock = ClockMap()
    for board in np.linspace(0., 2., 101):
        clock.add(float(board), 100.005 + float(board))
    assert clock.fit() and clock.ready
    solve = np.linalg.lstsq

    def step_during_solve(*args, **kwargs):
        # Deterministic interleaving: add runs after fit copied its pairs and
        # before it commits, exactly as the reader thread can while NumPy runs.
        clock.add(2.1, 102.105 + offset)
        assert not clock.ready and clock.steps == 1
        return solve(*args, **kwargs)

    monkeypatch.setattr(np.linalg, 'lstsq', step_during_solve)
    assert not clock.fit()
    assert not clock.ready and clock.n_pairs == 1
    monkeypatch.setattr(np.linalg, 'lstsq', solve)
    for board in np.linspace(2.12, 4.2, 105):
        clock.add(float(board), 100.005 + offset + float(board))
    assert clock.fit() and clock.ready
    assert clock.to_host(4.2) == pytest.approx(104.205 + offset)


def test_normal_add_during_fit_does_not_invalidate_the_epoch(monkeypatch):
    clock = ClockMap()
    for board in np.linspace(0., 2., 101):
        clock.add(float(board), 100.005 + float(board))
    solve = np.linalg.lstsq

    def append_during_solve(*args, **kwargs):
        clock.add(2.1, 102.105)
        return solve(*args, **kwargs)

    monkeypatch.setattr(np.linalg, 'lstsq', append_during_solve)
    assert clock.fit() and clock.ready and clock.steps == 0
    assert clock.to_host(2.1) == pytest.approx(102.105)
