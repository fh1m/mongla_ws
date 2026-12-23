"""Timing: the term that decides whether de-rotation helps or hurts.

De-rotation subtracts `f·ω·Δt`, so a timing error leaves uncorrected flow
PROPORTIONAL to ω -- measured on this rig, 5 ms costs 1.6 px at 0.64 rad/s.
Qin & Shen put the tolerance for an uncompensated offset at 6 ms.

Measured on the vehicle, ATTITUDE at 50 Hz: the BOARD's interval is 20.00 ms
with sd 0.00, and the HOST's arrival interval is 20.00 ms with sd 6.67 and
p2p 35.12. All of the jitter is transport, and we were inheriting all of it by
stamping on arrival.
"""
import math

import numpy as np
import pytest

from arati_vision.flow.flow_timing import (
    ClockMap, TimeOffset, exposure_offset_s, interval_midpoint,
)


# --------------------------------------------------------------------------- #
#  ClockMap -- board clock to host clock, with no TIMESYNC available
# --------------------------------------------------------------------------- #
class TestClockMap:
    """The srot board does not implement MAVLink TIMESYNC -- 0 of 12 requests
    answered, measured. So the only signal is one-way pairs of (board time,
    host arrival) with a variable, unknown, strictly POSITIVE transport delay
    in between."""

    def _feed(self, cm, skew=1.0002, offset=12.345, n=600, hz=50.0,
              delay_mean=0.003, delay_sd=0.004, seed=0):
        rng = np.random.default_rng(seed)
        for i in range(n):
            b = i / hz
            cm.add(b, b * skew + offset + abs(rng.normal(delay_mean, delay_sd)))

    def test_it_recovers_offset_and_skew_from_one_way_data(self):
        cm = ClockMap(window_s=30.0)
        self._feed(cm)
        assert cm.fit()
        assert cm.skew_ppm == pytest.approx(200.0, abs=25.0)
        err = [abs(cm.to_host(i / 50.0) - (i / 50.0 * 1.0002 + 12.345))
               for i in range(600)]
        assert max(err) < 0.001, f'{max(err)*1000:.2f} ms'

    def test_it_beats_a_MEAN_fit_by_the_mean_delay(self):
        """The whole reason for the lower envelope. A least-squares fit
        through the middle of the cloud estimates offset PLUS mean delay; the
        minimum-delay samples are the ones nearest the truth."""
        cm = ClockMap(window_s=30.0)
        self._feed(cm, delay_mean=0.010, delay_sd=0.004)
        assert cm.fit()
        bias = cm.to_host(5.0) - (5.0 * 1.0002 + 12.345)
        assert abs(bias) < 0.004, f'envelope fit is {bias*1000:+.2f} ms out'

    def test_a_short_window_REFUSES_rather_than_guessing_skew(self):
        """Over a short span a slope error and an offset error are the same
        thing. Reporting a skew from 0.5 s of data is reporting noise."""
        cm = ClockMap(window_s=30.0, min_pairs=10)
        self._feed(cm, n=20)
        assert not cm.fit()
        assert not cm.ready

    def test_too_few_pairs_refuses(self):
        cm = ClockMap(min_pairs=40)
        self._feed(cm, n=10)
        assert not cm.fit()

    def test_it_ignores_non_finite_input(self):
        cm = ClockMap()
        cm.add(float('nan'), 1.0)
        cm.add(1.0, float('inf'))
        assert cm.n_pairs == 0


# --------------------------------------------------------------------------- #
#  The three DETERMINISTIC terms, each larger than the estimated residual
# --------------------------------------------------------------------------- #
class TestExposureOffset:
    """The standard image timestamp is MID-exposure: the average position of
    everything in frame is where it was when half the exposure had elapsed.
    The literature states the camera-IMU offset as fixed delays PLUS HALF
    EXPOSURE TIME."""

    def test_half_the_exposure_in_seconds(self):
        # V4L2 reports in 100 us units; 157 is the measured auto value here.
        assert exposure_offset_s(157) == pytest.approx(0.00785, abs=1e-6)

    def test_our_measured_exposure_exceeds_the_whole_error_budget(self):
        """7.85 ms against Qin & Shen's 6 ms tolerance -- this single term is
        larger than the offset most papers estimate, and it is not constant
        because the camera is on AUTO exposure."""
        assert exposure_offset_s(157) > 0.006

    def test_absent_or_nonsense_exposure_is_zero_not_a_guess(self):
        for bad in (None, 0, -5, float('nan'), 'x'):
            assert exposure_offset_s(bad) == 0.0


class TestIntervalMidpoint:
    """The BIGGEST timing error in this pipeline. Flow gives displacement over
    an interval, so velocity is the AVERAGE across it and belongs at the
    midpoint -- PX4 defines its flow delay exactly that way, 'to the middle of
    the optical flow integration interval'."""

    def test_the_midpoint_is_the_midpoint(self):
        assert interval_midpoint(10.0, 10.5) == pytest.approx(10.25)

    def test_an_adaptive_baseline_makes_this_worth_375_ms(self):
        """Our baseline stretches to max_baseline_s (0.75 s) when the hull is
        slow, and stamping at the END is then wrong by half of that -- two
        orders of magnitude past the 6 ms tolerance, and WORST exactly during
        station-keeping, the regime the sensor exists for."""
        err = 0.75 - interval_midpoint(0.0, 0.75)
        assert err == pytest.approx(0.375)
        assert err > 0.006 * 50


# --------------------------------------------------------------------------- #
#  TimeOffset -- trace correlation + parabolic sub-sample peak
# --------------------------------------------------------------------------- #
class TestTimeOffset:
    """Measured against injected offsets: mean |error| 0.218 ms, max 0.376 ms
    over -100..+150 ms. The 2025 review puts plain cross-correlation at 360 ms
    of error for large delays and trace-correlation-plus-quadratic at <0.5 ms;
    this is the latter."""

    def _est(self, true_td, seed=1, noise=0.02, secs=12.0, img_hz=25.0,
             gyro_hz=50.0, freq=0.7):
        rng = np.random.default_rng(seed)
        est = TimeOffset(max_lag_s=0.20)

        def w(t):
            return (1.2 * math.sin(2 * math.pi * freq * t)
                    + 0.4 * math.sin(2 * math.pi * freq * 2.7 * t))

        for i in range(int(secs * gyro_hz)):
            t = i / gyro_hz
            est.add_gyro_yaw(t, w(t) + rng.normal(0, noise))
        for i in range(int(secs * img_hz)):
            t = i / img_hz
            # The image is stamped LATE by true_td: an image stamped t shows
            # the world at t - true_td.
            est.add_image_yaw(t, w(t - true_td) + rng.normal(0, noise * 2))
        return est

    @pytest.mark.parametrize('true_td', (0.0, 0.005, 0.015, 0.030, -0.020,
                                         0.080, 0.150, -0.100))
    def test_it_recovers_an_injected_offset_to_under_a_millisecond(self, true_td):
        est = self._est(true_td)
        td = est.estimate()
        assert td is not None
        assert abs(td - true_td) < 0.001, f'{(td-true_td)*1000:+.2f} ms'

    def test_THE_SIGN(self):
        """A sign error here steers de-rotation the WRONG WAY and doubles the
        residual instead of removing it -- while returning a plausible number.
        Positive td must mean the IMAGE is late."""
        est = self._est(0.040)
        td = est.estimate()
        assert td > 0.03, f'sign inverted: {td*1000:+.1f} ms for a LATE image'

    def test_a_still_rig_REFUSES(self):
        """Two flat signals correlate wherever the noise says, and the
        parabola will interpolate a confident answer out of it."""
        rng = np.random.default_rng(3)
        est = TimeOffset()
        for i in range(600):
            est.add_gyro_yaw(i / 50.0, rng.normal(0, 0.004))
        for i in range(300):
            est.add_image_yaw(i / 25.0, rng.normal(0, 0.004))
        assert est.estimate() is None
        assert est.quality == 0.0

    def test_a_CONSTANT_rotation_refuses(self):
        """Li & Mourikis: constant-velocity motion is degenerate -- td is not
        identifiable from a steady turn however long you watch it."""
        rng = np.random.default_rng(4)
        est = TimeOffset()
        for i in range(600):
            est.add_gyro_yaw(i / 50.0, 0.8 + rng.normal(0, 0.004))
        for i in range(300):
            est.add_image_yaw(i / 25.0, 0.8 + rng.normal(0, 0.004))
        assert est.estimate() is None

    def test_too_little_data_refuses(self):
        est = TimeOffset()
        for i in range(5):
            est.add_gyro_yaw(i / 50.0, math.sin(i))
        assert est.estimate() is None

    def test_a_peak_at_the_search_EDGE_refuses(self):
        """An offset outside the window would otherwise be reported as the
        window's own edge -- reporting the search bound as a measurement."""
        est = self._est(0.180)          # beyond max_lag_s=0.05 below
        est._max_lag_s = 0.05
        assert est.estimate() is None

    def test_it_is_the_direct_correlation(self):
        """The one-pass correlation against its definition, lag by lag."""
        est = self._est(0.037)
        got = est.estimate()
        it, iv = (np.array(c) for c in zip(*est._img))
        gt, gv = (np.array(c) for c in zip(*est._gyro))
        lo, hi = max(it[0], gt[0]) + 0.2, min(it[-1], gt[-1]) - 0.2
        grid, lags = np.arange(lo, hi, 0.002), np.arange(-100, 101) * 0.002
        a = np.interp(grid, it, iv)
        corr = [np.corrcoef(a, np.interp(grid + lag, gt, gv))[0, 1] for lag in lags]
        k = int(np.argmax(corr))
        ym, y0, yp = corr[k - 1:k + 2]
        assert got == pytest.approx(-(lags[k] + 0.001 * (ym - yp) / (ym - 2 * y0 + yp)), abs=1e-7)
        assert est.peak_correlation == pytest.approx(y0, abs=1e-9)

    def test_a_full_history_does_not_stop_the_flow_worker(self):
        """It runs on the thread that gives the board its camera speed, which ends a
        measured leg after 0.4 s without one. The old search took over 0.5 s of CPU."""
        import time
        est = self._est(0.040, secs=130.0)
        t0 = time.thread_time()
        assert est.estimate() is not None
        assert time.thread_time() - t0 < 0.2

    def test_a_slow_history_is_cut_to_its_newest_part(self):
        """Station-keeping gives a sample or two a second: the buffer then spans
        most of an hour, and the fit's cost grew with the span."""
        est = self._est(0.040, secs=600.0, img_hz=5.0, gyro_hz=10.0, freq=0.2)
        assert est.estimate() is not None
        assert est._n * 0.002 < 140.0

    def test_quality_separates_a_sharp_peak_from_a_broad_one(self):
        """A high correlation with a flat top means the LAG is poorly
        determined even though the signals agree. Peak height alone would call
        that excellent."""
        sharp = self._est(0.080, freq=1.4)
        sharp.estimate()
        broad = self._est(0.080, freq=0.15)
        broad.estimate()
        assert sharp.quality > broad.quality


# --------------------------------------------------------------------------- #
#  a step in the HOST clock (first NTP sync on a Pi with no RTC)
# --------------------------------------------------------------------------- #
def _feed(cm, t0_board, t0_host, seconds, rate=50.0, delay=0.004):
    rng = np.random.default_rng(7)
    n = int(seconds * rate)
    for i in range(n):
        b = t0_board + i / rate
        cm.add(b, t0_host + i / rate + delay + abs(rng.normal(0, 0.003)))
    return t0_board + n / rate, t0_host + n / rate


def _err_ms(cm, board_s, host_truth):
    return abs(cm.to_host(board_s) - host_truth) * 1e3


@pytest.mark.parametrize('step_s', [-3600.0, -5.0, +5.0, +3600.0])
def test_a_HOST_clock_step_is_not_mapped_through_stale_pairs(step_s):
    """Measured 2026-09-14: the Pi's first NTP sync stepped CLOCK_REALTIME
    mid-run. A BACKWARD step pruned nothing -- pruning is by host age -- so
    pre- and post-step pairs mixed for the step plus 20 s, i.e. HOURS for an
    hour-sized step, and every mapped stamp was wrong for all of it."""
    from arati_vision.flow.flow_timing import ClockMap
    cm = ClockMap(window_s=20.0, min_pairs=40)
    b, h = _feed(cm, 1000.0, 5000.0, 10.0)
    assert cm.fit() and _err_ms(cm, b, h) < 10.0
    # The host clock jumps; the board clock does not.
    h2 = h + step_s
    b, h2 = _feed(cm, b, h2, 3.0)
    cm.fit()
    assert _err_ms(cm, b, h2) < 10.0, (step_s, cm)


def test_a_step_clears_readiness_until_refit():
    """After a step the OLD fit must not keep answering as ready."""
    from arati_vision.flow.flow_timing import ClockMap
    cm = ClockMap(window_s=20.0, min_pairs=40)
    b, h = _feed(cm, 1000.0, 5000.0, 10.0)
    assert cm.fit() and cm.ready
    cm.add(b, h - 3600.0)
    assert not cm.ready
    assert cm.steps == 1


def test_ordinary_transport_hiccups_are_NOT_steps():
    """A 300 ms scheduling stall is a positive delay, not a clock step."""
    from arati_vision.flow.flow_timing import ClockMap
    cm = ClockMap(window_s=20.0, min_pairs=40)
    b, h = _feed(cm, 1000.0, 5000.0, 5.0)
    cm.add(b, h + 0.300)
    b, h = _feed(cm, b + 0.02, h + 0.02, 5.0)
    assert cm.fit() and cm.ready and cm.steps == 0


def test_to_board_is_the_exact_inverse_of_to_host():
    """The uplink stamps a camera capture on the BOARD clock with this; an
    inverse that is off by the skew misplaces it by ms per minute of uptime."""
    cm = ClockMap(window_s=30.0, min_pairs=10)
    for i in range(300):
        b = 100.0 + i * 0.02
        cm.add(b, b * (1 + 50e-6) + 1.7e9 + 0.003)
    assert cm.fit()
    for b in (100.0, 104.321, 105.98):
        assert abs(cm.to_board(cm.to_host(b)) - b) < 1e-5   # 10 us; float64 at 1.7e9 s


# --------------------------------------------------------------------------- #
#  issue #34: the exposure correction's SIGN is the driver's stamp source
# --------------------------------------------------------------------------- #
def test_an_soe_stamp_moves_LATER_to_reach_mid_exposure():
    """The issue's falsifier: SOE, 15.7 ms exposure -> +7.85 ms. It was -7.85,
    a whole exposure wrong."""
    from arati_vision.flow.flow_timing import exposure_correction_s
    assert exposure_correction_s(157, 'soe') == pytest.approx(+0.00785, abs=1e-6)
    assert exposure_correction_s(157, 'eof') == pytest.approx(-0.00785, abs=1e-6)


def test_an_unknown_source_is_not_guessed():
    from arati_vision.flow.flow_timing import exposure_correction_s
    for src in ('unknown', '', None, 'SOE?'):
        assert exposure_correction_s(157, src) == 0.0


def test_the_mailbox_reads_the_source_off_the_buffer_flags():
    """uvcvideo sets MONOTONIC | SOE; read live off a uvcvideo stream on the
    dev box as 'soe'. The flag field is separate from the clock field."""
    from arati_vision.cameras.v4l2_mailbox import (
        V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC, V4L2_BUF_FLAG_TSTAMP_SRC_SOE,
        stamp_source)
    assert stamp_source(V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC
                        | V4L2_BUF_FLAG_TSTAMP_SRC_SOE) == 'soe'
    assert stamp_source(V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) == 'eof'
    assert stamp_source(0x00020000) == 'unknown'


def test_a_non_monotonic_clock_makes_the_camera_unhealthy():
    """A realtime stamp minus time.monotonic() is a plausible, meaningless age;
    a warning let every freshness gate keep acting on it."""
    import time
    import types
    from arati_vision.cameras.v4l2_mailbox import V4L2MailboxCamera
    cam = types.SimpleNamespace(_stop=types.SimpleNamespace(is_set=lambda: False),
                                _consec_fail=0, _last_ok=time.monotonic(),
                                _clock_monotonic=True)
    assert V4L2MailboxCamera.is_healthy(cam)
    cam._clock_monotonic = False
    assert not V4L2MailboxCamera.is_healthy(cam)


def test_the_flow_node_stamps_an_soe_frame_after_its_buffer_stamp():
    """Drives the node's own `_stamp_for`, so the sign cannot be right in the
    helper and wrong at the call site."""
    import types
    pytest.importorskip('rclpy')
    from arati_vision.flow.flow_node import FlowVelocityNode as FlowNode
    n = types.SimpleNamespace(_mid=False, _exposure_units=157.0,
                              _stamp_src='soe', _td=0.0)
    n._window = lambda t, dt: FlowNode._window(n, t, dt)
    assert FlowNode._stamp_for(n, 100.0, 0.1) == pytest.approx(100.00785, abs=1e-7)
    n._stamp_src = 'unknown'
    assert FlowNode._stamp_for(n, 100.0, 0.1) == pytest.approx(100.0, abs=1e-9)


def test_fit_never_iterates_pairs_while_add_mutates_them():
    """Issue #21 item 2: `fit` walked the pair deque while the reader thread's
    `add` appended to it -- RuntimeError: deque mutated during iteration.
    Forced, not hoped for: the deque pauses inside fit's iteration and lets
    another thread `add`. With the lock the add must WAIT; without it the add
    lands mid-iteration and fit raises."""
    import threading
    from collections import deque
    from arati_vision.flow.flow_timing import ClockMap

    cm = ClockMap(window_s=60.0, min_pairs=10)
    for k in range(200):
        b = k * 0.02
        cm.add(b, 1000.0 + b + 0.003)

    added = threading.Event()

    class _Pausing(deque):
        def __iter__(self):
            for i, item in enumerate(deque.__iter__(self)):
                if i == 1 and not added.is_set():
                    t = threading.Thread(
                        target=lambda: (cm.add(5.0, 1005.003), added.set()))
                    t.start()
                    added.wait(0.3)       # with the lock the add is blocked
                yield item

    cm._pairs = _Pausing(cm._pairs)
    cm.fit()                              # must not raise
    added.wait(2.0)
    assert added.is_set(), 'the add never completed'
