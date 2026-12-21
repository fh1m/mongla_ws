"""A mission does not start while flow has no floor; a missing depth floor is said every time.

`preflight.height_decision` is what the runner asks before a mission moves.
Without a floor, flow refuses every interval and the run navigates on the IMU
alone while looking healthy, so the runner refuses unless the operator says
`--allow-no-height` (a bench run). The depth floor stays a warning, printed at
every start until it is set.
"""
import types

from mongla_planner import preflight


def test_no_floor_refuses_the_run():
    ok, msg = preflight.height_decision('none', allow_no_height=False)
    assert not ok and msg.startswith('ERROR') and 'course' in msg


def test_the_operator_can_say_it_is_a_bench_run():
    ok, msg = preflight.height_decision('none', allow_no_height=True)
    assert ok and msg.startswith('WARNING')


def test_every_real_source_starts():
    for src in ('tiles', 'survey', 'survey, no position', 'pool_depth'):
        ok, msg = preflight.height_decision(src, allow_no_height=False)
        assert ok and msg.startswith('ok'), src


def test_no_flow_node_warns_but_starts():
    ok, msg = preflight.height_decision(None, allow_no_height=False)
    assert ok and 'no velocity' in msg


def test_an_unset_depth_floor_is_said_and_a_set_one_is_not():
    assert preflight.shield_warning(0.0).startswith('WARNING')
    assert preflight.shield_warning(None).startswith('WARNING')
    assert preflight.shield_warning('x').startswith('WARNING')
    assert preflight.shield_warning(2.5) == ''


def test_the_mission_course_beats_the_deck(monkeypatch, tmp_path):
    deck = tmp_path / 'bringup.yaml'
    deck.write_text('course: deck_pool\n')
    monkeypatch.setenv('MONGLA_BRINGUP', str(deck))
    mod = types.ModuleType('fake_mission')
    mod.COURSE = 'mission_pool'
    import sys
    sys.modules['fake_mission'] = mod

    def run(m, log):
        pass
    run.__module__ = 'fake_mission'
    assert preflight.course_for(run) == 'mission_pool'
    mod.COURSE = None
    assert preflight.course_for(run) == 'deck_pool'


FLOWING = 'sending camera flow (FLOW_CAP); the board is accepting'


def _producer(interval=2 / 15, latency=0.06, t0=100.0, window=3.0, drop=None, dies_at=None):
    """(capture, arrival) at the producer's real cadence: one control sample per
    eligible interval, the shortest 120 ms (at 15 fps two frames, 2/15 s)."""
    out, cap = [], t0 + 0.01
    while cap + latency < t0 + window:
        if (drop is None or not drop[0] <= cap - t0 < drop[1]) and (dies_at is None or cap - t0 < dies_at):
            out.append((cap, cap + latency))
        cap += interval
    return out, t0, t0 + window


def test_a_metric_mission_needs_camera_flow_reaching_the_board():
    """A height alone passes the floor check while the board gets no control
    sample; a metric mission refuses until camera flow is sustained (#809)."""
    from mongla_planner import preflight as pf
    good = _producer()
    for status in (None, 'waiting for a calibrated downward camera sample',
                   'sending RIEKF body velocity'):
        assert not pf.control_flow_decision(status, *good)[0]
    assert pf.control_flow_decision(FLOWING, *good)[0]


def test_the_producer_s_own_cadence_passes_at_every_camera_rate():
    """The old bar (20 echoes in 2 s) was more than the producer can emit: one per
    eligible interval of at least 120 ms, at most 17 in 2 s at any frame rate."""
    from mongla_planner import preflight as pf
    for fps in (30, 60, 120, 210):
        frames = -(-0.12 * fps // 1)                  # whole frames to span 120 ms
        ok, why = pf.control_flow_decision(FLOWING, *_producer(interval=frames / fps))
        assert ok, (fps, why)


def test_what_would_starve_the_board_is_refused():
    from mongla_planner import preflight as pf
    samples, t0, t1 = _producer()
    # a burst of 20 old captures after a silence: the count is there, the coverage is not
    burst = [(t0 + 2.0 + 0.001 * i, t0 + 2.9) for i in range(20)]
    assert not pf.control_flow_decision(FLOWING, burst, t0, t1)[0]
    # twenty echoes of one capture
    assert not pf.control_flow_decision(FLOWING, [(t0 + 1.0, t0 + 1.0 + 0.1 * i) for i in range(20)], t0, t1)[0]
    # the camera dies part way through the window
    assert not pf.control_flow_decision(FLOWING, *_producer(dies_at=1.5))[0]
    # one 0.35 s hole: with 60 ms latency the board's sample reaches 0.41 s
    ok, why = pf.control_flow_decision(FLOWING, *_producer(drop=(1.0, 1.3)))
    assert not ok and 'LOST_VELOCITY' in why
    assert not pf.control_flow_decision(FLOWING, [], t0, t1)[0]


def test_late_delivery_counts_against_the_board_s_age_limit():
    from mongla_planner import preflight as pf
    assert pf.control_flow_decision(FLOWING, *_producer(latency=0.2))[0]          # 0.33 s worst
    assert not pf.control_flow_decision(FLOWING, *_producer(latency=0.28))[0]     # 0.41 s


def test_bottom_track_declares_itself_metric():
    from mongla_planner import preflight as pf
    from mongla_planner.missions import bottom_track
    assert pf.mission_const(bottom_track.run, 'METRIC') is True
