"""A gyro history must cover a flow interval before it compensates it (#821).

The helper used to check only the newest sample's age, then clamp both ends:
one sample at the interval's end, or two with a 133 ms hole between them,
returned a confident zero rate over the whole interval, and the control
flow it de-rotated was published as if the gyro had been watching.
"""
import math

from mongla_vision.flow.flow_math import MAX_RATE_GAP_S, integrate_rate, rate_coverage

T0, T1 = 10.00, 10.14


def _full(rate=0.0, hz=100.0, t0=T0 - 0.05, t1=T1 + 0.01):
    n = int((t1 - t0) * hz) + 1
    return [(t0 + i / hz, rate, rate) for i in range(n)]


def test_a_full_history_integrates():
    assert rate_coverage(_full(0.2), T0, T1) is None
    got = integrate_rate(_full(0.2), T0, T1)
    assert got is not None and abs(got[0] - 0.2) < 1e-9


def test_a_lone_sample_at_the_end_is_not_a_history():
    buf = [(T1, 0.0, 0.0)]
    assert integrate_rate(buf, T0, T1) is None
    assert 'starts' in rate_coverage(buf, T0, T1)


def test_only_the_endpoints_with_a_hole_between_is_refused():
    buf = [(T0, 0.0, 0.0), (T1, 0.0, 0.0)]
    assert integrate_rate(buf, T0, T1) is None
    assert 'gap' in rate_coverage(buf, T0, T1)


def test_an_internal_gap_with_a_fresh_newest_sample_is_refused():
    buf = [s for s in _full() if not (T0 + 0.02 < s[0] < T0 + 0.13)]
    assert integrate_rate(buf, T0, T1) is None


def test_a_hidden_rate_pulse_inside_a_gap_cannot_be_averaged_away():
    # The pulse is in the true signal but the samples skip it: no output.
    buf = [s for s in _full() if not (T0 + 0.01 < s[0] < T0 + 0.13)]
    assert integrate_rate(buf, T0, T1) is None


def test_jitter_within_the_budget_passes():
    buf = [(T0 - 0.05 + i * 0.02 + (0.004 if i % 2 else -0.004), 0.1, 0.1)
           for i in range(12)]
    assert rate_coverage(buf, T0, T1) is None


def test_stale_reversed_and_nonfinite_are_refused_with_reasons():
    stale = _full(t1=T1 - MAX_RATE_GAP_S - 0.02)
    assert 'stale' in rate_coverage(stale, T0, T1)
    rev = _full()
    rev[5], rev[6] = rev[6], rev[5]
    assert rate_coverage(rev, T0, T1) is None          # jitter-sized: reordered
    step = _full()
    step[6] = (step[6][0] - 0.03, 0.0, 0.0)                # a 30 ms clock step back
    assert 'clock stepped back' in rate_coverage(step, T0, T1)
    nan = _full()
    nan[4] = (nan[4][0], math.nan, 0.0)
    assert 'non-finite' in rate_coverage(nan, T0, T1)
    assert rate_coverage([], T0, T1) == 'no gyro samples'
