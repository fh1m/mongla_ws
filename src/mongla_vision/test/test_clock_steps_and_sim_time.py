"""Wall-clock steps and simulated time never make evidence fresher (#529 item 4).

`capture_monotonic` maps a header's wall stamp onto this host's monotonic
clock through `time.time()`. An NTP step moves the wall clock and not the
monotonic one, so a step between capture and conversion lands in the age.
The contract, checked here against clocks whose truth is chosen:

  * a step FORWARD makes a frame look older: never fresher than it was;
  * a step BACK beyond SKEW_TOL_S refuses the frame;
  * only a step back within SKEW_TOL_S can make a frame look fresher, and by
    no more than SKEW_TOL_S (the tolerance is that bound, stated);
  * a simulated-time stamp (seconds from 0) is refused, by name, so a graph
    run under use_sim_time gains no authority from this conversion.
"""
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_vision import stamps                              # noqa: E402
from mongla_vision.stamps import MAX_AGE_S, SKEW_TOL_S       # noqa: E402

CAPTURE_WALL = 1_800_000_000.0      # the instant the frame was exposed
CAPTURE_MONO = 1_000.0              # the same instant on this host's monotonic clock
TRANSIT_S = 0.05                    # capture -> conversion, the true age


def _hdr(wall_s):
    return types.SimpleNamespace(stamp=types.SimpleNamespace(
        sec=int(wall_s), nanosec=int(round((wall_s - int(wall_s)) * 1e9))))


def _convert(monkeypatch, step_s, stamp=CAPTURE_WALL):
    """Convert a frame after the wall clock stepped by `step_s` in transit."""
    clock = types.SimpleNamespace(
        monotonic=lambda: CAPTURE_MONO + TRANSIT_S,
        time=lambda: CAPTURE_WALL + TRANSIT_S + step_s)
    monkeypatch.setattr(stamps, 'time', clock)
    return stamps.capture_monotonic(_hdr(stamp))


def test_no_step_recovers_the_true_capture_instant(monkeypatch):
    t, why = _convert(monkeypatch, 0.0)
    assert why == '' and t == pytest.approx(CAPTURE_MONO, abs=1e-6)


@pytest.mark.parametrize('step', [0.5, 2.0, MAX_AGE_S - TRANSIT_S - 0.01])
def test_a_forward_step_makes_a_frame_older_never_fresher(monkeypatch, step):
    t, why = _convert(monkeypatch, step)
    assert why == ''
    assert t == pytest.approx(CAPTURE_MONO - step, abs=1e-6)
    assert t < CAPTURE_MONO


@pytest.mark.parametrize('step', [MAX_AGE_S, 10.0, 3600.0])
def test_a_forward_step_past_the_age_bound_refuses(monkeypatch, step):
    assert _convert(monkeypatch, step)[1]


@pytest.mark.parametrize('step', [-(SKEW_TOL_S + TRANSIT_S + 0.01), -2.0, -3600.0])
def test_a_backward_step_past_the_tolerance_refuses(monkeypatch, step):
    t, why = _convert(monkeypatch, step)
    assert why, f'a {step:+.2f} s step was accepted'


def test_over_every_step_the_error_toward_fresh_is_at_most_the_tolerance(monkeypatch):
    worst = 0.0
    for i in range(-1000, 1001):                  # -10 s .. +10 s in 10 ms steps
        t, why = _convert(monkeypatch, i / 100.0)
        if not why:
            worst = max(worst, t - CAPTURE_MONO)  # > 0 means placed LATER than truth
    assert worst <= SKEW_TOL_S + 1e-9, f'a frame read {worst:.3f} s fresher than it was'


def test_a_sim_time_stamp_is_refused_by_name(monkeypatch):
    """use_sim_time stamps count from the simulation's zero, not 1970."""
    for sim_s in (0.001, 120.0, 86_400.0):
        t, why = _convert(monkeypatch, 0.0, stamp=sim_s)
        assert why and 'wall clock' in why, (sim_s, why)
        assert t == pytest.approx(CAPTURE_MONO + TRANSIT_S), 'the fallback is arrival'
