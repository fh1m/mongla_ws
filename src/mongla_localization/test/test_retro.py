"""Retrodiction: a late measurement must land where an on-time one would have.

Truth by construction. Three filters see the SAME IMU and attitude stream:
  on_time  -- the measurement is applied at its instant (the reference),
  retro    -- it arrives 60 ms late through `Retrodictor`,
  arrival  -- it arrives 60 ms late and is applied to the current state (the
              pre-retrodiction behaviour).
`retro` must equal `on_time` to numerical precision; `arrival` must not.
"""
import copy
import itertools

import numpy as np
import pytest

from mongla_localization import inekf as I
from mongla_localization.retro import Retrodictor


DT = 0.02


def _Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _stream(n=100, rate=0.4):
    """IMU + attitude for a hull turning while accelerating forward."""
    out, yaw = [], 0.0
    for k in range(n):
        t = k * DT
        R = _Rz(yaw)
        a_body = np.array([0.3, 0.0, 0.0])
        out.append((t, np.array([0.0, 0.0, rate]), a_body - R.T @ I.GRAVITY, R))
        yaw += rate * DT
    return out


def _step(f, gyro, acc, R):
    f.predict(gyro, acc, DT)
    f.update_attitude(R, sigma_deg=0.5)


def _vel(f):
    f.update_body_velocity_xy(0.9, -0.2, 1e-3, 1e-3)    # deliberately off the state


def test_a_late_measurement_through_the_retrodictor_equals_the_on_time_one():
    stream = _stream()
    t_meas_index = 60                                     # measured at t=1.20 s
    late_by = 3                                           # arrives 60 ms later

    on_time = I.RIEKF()
    for k, (t, g, a, R) in enumerate(stream):
        _step(on_time, g, a, R)
        if k == t_meas_index:
            _vel(on_time)

    retro_f = I.RIEKF()
    rd = Retrodictor(retro_f, horizon_s=1.0)
    arrival = I.RIEKF()
    for k, (t, g, a, R) in enumerate(stream):
        rd.run(t, lambda f, g=g, a=a, R=R: _step(f, g, a, R))
        _step(arrival, g, a, R)
        if k == t_meas_index + late_by:
            t_meas = stream[t_meas_index][0] + 1e-6       # just after that IMU event
            assert rd.run(t_meas, _vel)
            _vel(arrival)

    np.testing.assert_allclose(retro_f.X.p, on_time.X.p, atol=1e-9)
    np.testing.assert_allclose(retro_f.X.v, on_time.X.v, atol=1e-9)
    np.testing.assert_allclose(retro_f.P, on_time.P, atol=1e-9)
    assert retro_f.accepted == on_time.accepted           # counters not double-counted
    assert rd.late == 1 and rd.replayed == late_by
    assert np.abs(arrival.X.v - on_time.X.v).max() > 1e-4  # the defect is real


def test_a_measurement_older_than_the_horizon_is_refused_and_counted():
    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=0.5)
    for t, g, a, R in _stream(80):
        rd.run(t, lambda f, g=g, a=a, R=R: _step(f, g, a, R))
    before = copy.deepcopy(f.X)
    assert rd.run(0.1, _vel) is False
    assert rd.refused == 1
    np.testing.assert_array_equal(f.X.p, before.p)


def test_in_order_events_never_replay():
    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=1.0)
    for t, g, a, R in _stream(50):
        rd.run(t, lambda f, g=g, a=a, R=R: _step(f, g, a, R))
    assert rd.replayed == 0 and rd.late == 0


@pytest.mark.parametrize('late_ms', [60, 1000])
def test_replay_cost_is_printed(late_ms, capsys):
    import time
    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=2.0)
    stream = _stream(150)
    for t, g, a, R in stream:
        rd.run(t, lambda f, g=g, a=a, R=R: _step(f, g, a, R))
    t0 = time.perf_counter()
    assert rd.run(stream[-1][0] - late_ms / 1000.0 + 1e-6, _vel)
    ms = (time.perf_counter() - t0) * 1000.0
    with capsys.disabled():
        print(f'\n[retro] {late_ms} ms late: replayed {rd.replayed} events in {ms:.2f} ms')


def test_a_replay_does_not_count_a_rejection_streak_twice():
    """The per-kind streak is a dict, and a snapshot that held the LIVE dict
    would be written through by every rejection after it -- so a replay would
    restore a streak that already counts the events it is about to re-run,
    and break the lockout on half the evidence."""
    f = I.RIEKF(P0_position=0.05)
    f.X.p = np.array([5.0, 5.0, 0.0])
    r = Retrodictor(f, horizon_s=2.0)
    r.run(0.0, lambda g: g.update_attitude(np.eye(3)))
    for k in range(1, 4):                       # three rejected fixes
        r.run(k * 0.1, lambda g: g.update_position([1.0, 2.0], sigma=0.3))
    assert f.reject_streak['position'] == 3
    r.run(0.05, lambda g: g.update_attitude(np.eye(3)))  # late: replays all 3
    assert r.late == 1 and r.replayed == 3
    assert f.reject_streak['position'] == 3
    assert f.lockout_breaks == 0


# --------------------------------------------------------------------------- #
#  issue #31: replay restores EVERYTHING, and nothing is counted twice
# --------------------------------------------------------------------------- #
def test_every_filter_attribute_is_either_replay_state_or_configuration():
    """`gated` was added after the snapshot was written and was not in it, so
    a replay across a gated update counted it twice. The filter names its
    replay state; this fails on any attribute in neither list."""
    f = I.RIEKF()
    named = set(I.RIEKF.REPLAY_STATE) | set(I.RIEKF.CONFIGURATION)
    assert set(vars(f)) == named, (
        f'unclassified: {sorted(set(vars(f)) - named)}; '
        f'stale names: {sorted(named - set(vars(f)))}')


def test_a_replay_does_not_count_a_gated_update_twice():
    """The issue's unit: a gated update, then a late event that forces a
    replay across it. `gated` must rise by one, not two."""
    f = I.RIEKF()
    f.P[3:6, 3:6] *= 1e6               # velocity unobserved -> the gate shuts
    rd = Retrodictor(f, horizon_s=1.0)
    stream = _stream(n=20)
    for k, (t, g, a, R) in enumerate(stream):
        rd.run(t, lambda f, g=g, a=a, R=R: _step(f, g, a, R))
        if k == 10:
            before = f.gated
            rd.run(t + 1e-6, lambda f: f.update_depth(0.5, sigma=0.02))
            assert f.gated == before + 1, 'the depth update was not gated'
            once = f.gated
    # Late, and deliberately NOT a velocity measurement: one would open the
    # gate on replay and the depth update would rightly not be gated at all.
    late_R = stream[5][3]
    rd.run(stream[5][0] + 1e-6,
           lambda f: f.update_attitude(late_R, sigma_deg=0.5))  # replays k=10
    assert rd.replayed > 0
    assert f.gated == once


def test_a_late_event_splits_the_step_it_lands_in():
    """Truth: an on-time filter that propagates to the measurement's instant
    by hand. Before the split, the late event was applied at the PREVIOUS
    IMU sample, up to one step early."""
    stream = _stream()
    j, h = 40, 0.013                    # lands 13 ms into the step ending at j+1

    ref = I.RIEKF()
    for k, (t, g, a, R) in enumerate(stream):
        if k == j + 1:
            ref.predict(g, a, h)
            _vel(ref)
            ref.predict(g, a, DT - h)
            ref.update_attitude(R, sigma_deg=0.5)
            continue
        _step(ref, g, a, R)

    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=1.0)

    def make(d, g, a):
        return lambda f: f.predict(g, a, d)

    for k, (t, g, a, R) in enumerate(stream):
        rd.run(t, make(DT, g, a), span=DT,
               make=lambda d, g=g, a=a: make(d, g, a))
        rd.run(t, lambda f, R=R: f.update_attitude(R, sigma_deg=0.5))
        if k == j + 5:
            rd.run(stream[j][0] + h, _vel)
    np.testing.assert_allclose(f.X.v, ref.X.v, atol=1e-9)
    np.testing.assert_allclose(f.P, ref.P, atol=1e-9)


def test_a_late_event_that_raises_leaves_log_and_filter_as_they_were():
    """Issue #418: the tail was cut out before the late callback ran."""
    from mongla_localization.inekf import RIEKF
    from mongla_localization.retro import Retrodictor
    import numpy as np
    f = RIEKF()
    rd = Retrodictor(f, horizon_s=5.0)

    def step(filt):
        filt.X.p = filt.X.p + 1.0
    rd.run(0.0, step)
    rd.run(1.0, step)
    p_before, n_before = f.X.p.copy(), len(rd._events)

    def boom(filt):
        raise RuntimeError('late update failed')
    try:
        rd.run(0.5, boom)
    except RuntimeError:
        pass
    assert rd.newest_t() == 1.0 and len(rd._events) == n_before
    assert np.array_equal(f.X.p, p_before)
    assert rd.late == 0 and rd.replayed == 0


def test_finding_a_late_events_place_reads_log_n_times_not_the_log():
    """Issues #369, #395: the lookup built a list of every retained time before
    bisecting, so a late arrival cost the whole log however late it was."""
    from mongla_localization import retro

    reads = [0]

    class Counted(retro._Event):
        @property
        def t(self):
            reads[0] += 1
            return self.__dict__['t']

        @t.setter
        def t(self, value):
            self.__dict__['t'] = value

    f = I.RIEKF()
    r = Retrodictor(f, horizon_s=1e9)
    for k in range(4096):
        r.run(float(k), lambda f: None)
    r._events = [Counted(**{**e.__dict__}) for e in r._events]
    reads[0] = 0
    assert r.run(4094.5, lambda f: None) and r.late == 1     # behind the newest
    assert reads[0] < 200, f'{reads[0]} time reads for one late event in a log of 4096'


@pytest.mark.parametrize('late', [False, True])
def test_a_failed_event_restores_the_filter_and_history(late):
    """A callback can fail after mutating state; no partial event may survive,
    in order (the case #418's late-path fix left open) or late (#418)."""
    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=2.0)
    rd.run(0.0, lambda g: g.update_position((0.2, 0.1)))
    rd.run(1.0, lambda g: g.predict((0, 0, 0), (0, 0, -9.80665), 0.1))
    before = f.replay_state()
    events = tuple(rd._events)

    def broken(g):
        g.X.p[:] = 999.0
        g.P[:] = 0.0
        g.reject_streak['position'] = 4
        g._floor_ref['grid'] = 90.0
        raise RuntimeError('measurement failed after a partial update')

    with pytest.raises(RuntimeError, match='partial update'):
        rd.run(0.5 if late else 2.0, broken)
    assert tuple(rd._events) == events
    assert rd.newest_t() == 1.0
    assert rd.late == rd.replayed == rd.refused == 0
    np.testing.assert_array_equal(f.X.p, before['X'].p)
    np.testing.assert_array_equal(f.X.v, before['X'].v)
    np.testing.assert_array_equal(f.P, before['P'])
    assert f.reject_streak == before['reject_streak']
    assert f._floor_ref == before['_floor_ref']


@pytest.mark.parametrize('arrives_before_imu', [True, False])
def test_a_measurement_inside_an_imu_interval_is_independent_of_arrival_order(
        arrives_before_imu):
    """Camera/depth delivery may precede the IMU that spans its source stamp."""
    stream = _stream()
    j, h = 40, 0.013
    reference = I.RIEKF()
    f = I.RIEKF()
    rd = Retrodictor(f, horizon_s=1.0)
    for k, (t, g, a, R) in enumerate(stream):
        if k == j + 1:
            reference.predict(g, a, h)
            _vel(reference)
            reference.predict(g, a, DT - h)
            reference.update_attitude(R, sigma_deg=0.5)
        else:
            _step(reference, g, a, R)
        make = lambda d, g=g, a=a: (lambda filt: filt.predict(g, a, d))
        rd.run(t, make(DT), span=DT, make=make)
        rd.run(t, lambda filt, R=R: filt.update_attitude(R, sigma_deg=0.5))
        if k == (j if arrives_before_imu else j + 5):
            assert rd.run(stream[j][0] + h, _vel)
    np.testing.assert_allclose(f.X.p, reference.X.p, atol=1e-9)
    np.testing.assert_allclose(f.X.v, reference.X.v, atol=1e-9)
    np.testing.assert_allclose(f.P, reference.P, atol=1e-9)
    assert f.accepted == reference.accepted


@pytest.mark.parametrize('order', list(itertools.permutations(('imu', 'fix', 'flow'))))
def test_two_measurements_inside_one_interval_match_the_split_reference(order):
    """All six deliveries describe the same acquisition times and IMU hold."""
    reference = I.RIEKF()
    f = I.RIEKF()
    rd = Retrodictor(f)
    rd.run(0.0, lambda g: None)

    def predict(duration):
        return lambda g: g.predict((0.0, 0.0, 0.4), (0.3, 0.0, -9.80665), duration)

    def fix(g):
        return g.update_position((0.2, 0.1))

    def flow(g):
        return g.update_body_velocity((0.2, -0.05, 0.0))

    predict(0.005)(reference)
    fix(reference)
    predict(0.008)(reference)
    flow(reference)
    predict(0.007)(reference)
    events = {'imu': lambda: rd.run(0.02, predict(0.02), span=0.02, make=predict),
              'fix': lambda: rd.run(0.005, fix),
              'flow': lambda: rd.run(0.013, flow)}
    for key in order:
        assert events[key]()
    np.testing.assert_allclose(f.X.p, reference.X.p, atol=1e-12)
    np.testing.assert_allclose(f.X.v, reference.X.v, atol=1e-12)
    np.testing.assert_allclose(f.P, reference.P, atol=1e-12)
    assert f.accepted == reference.accepted


@pytest.mark.parametrize('start,end', [(0.0, 0.02), (0.01, 0.03)])
def test_overlapping_propagation_is_refused_without_changing_state(start, end):
    f = I.RIEKF()
    rd = Retrodictor(f)
    rd.run(0.0, lambda g: None)
    make = lambda d: (lambda g: g.coast(d))
    rd.run(0.02, make(0.02), span=0.02, make=make)
    before = f.replay_state()
    events = tuple(rd._events)
    assert rd.run(end, make(end - start), span=end - start, make=make) is False
    assert tuple(rd._events) == events
    np.testing.assert_array_equal(f.P, before['P'])
    assert rd.refused == 1
