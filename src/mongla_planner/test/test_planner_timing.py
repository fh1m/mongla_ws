"""Planner timing and naming: a deadline means the window asked for, a file name is
never reused, a cache age is monotonic (issues #294 #295 #297 #309 #312 #314 #318
#407 #408 #415)."""
import json
import time as _wall
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest

from mongla_planner import dsl_support
from mongla_planner.mongla_dsl import MonglaMission
from mongla_planner.run_budget import RunBudget, Task


def test_two_files_in_one_second_are_both_kept(tmp_path):
    with patch.object(dsl_support._time, 'strftime', return_value='20261201_120000'):
        with dsl_support.new_file(str(tmp_path), 'gate', '.json', 'w') as a:
            a.write('1')
        with dsl_support.new_file(str(tmp_path), 'gate', '.json', 'w') as b:
            b.write('2')
    assert a.name != b.name
    assert sorted(p.read_text() for p in tmp_path.iterdir()) == ['1', '2']


def test_two_same_second_ppm_captures_are_both_kept(tmp_path):
    img = SimpleNamespace(encoding='rgb8', width=1, height=1, step=3, data=b'\x01\x02\x03')
    with patch.object(dsl_support._time, 'strftime', return_value='20261201_120000'):
        p1 = dsl_support._write_ppm(img, str(tmp_path), 'cap')
        img.data = b'\x04\x05\x06'
        p2 = dsl_support._write_ppm(img, str(tmp_path), 'cap')
    assert p1 != p2 and open(p1, 'rb').read() != open(p2, 'rb').read()


def test_two_same_second_scoreboards_are_both_kept(tmp_path, monkeypatch):
    from mongla_planner import dsl_report
    monkeypatch.setattr(dsl_report, '_run_dir', lambda: str(tmp_path))
    m = MagicMock()
    m._scoreboard = []
    m._mission_start = _wall.monotonic()
    with patch.object(dsl_support._time, 'strftime', return_value='20261201_120000'):
        for _ in range(2):
            MonglaMission.log_scoreboard(m, mission='gate', json_path='auto')
    files = sorted(tmp_path.glob('gate_*.json'))
    assert len(files) == 2 and all(json.loads(f.read_text()) for f in files)


def test_run_plan_refuses_two_steps_with_one_name_before_running_any():
    m = MagicMock()
    calls = []
    steps = [MonglaMission.step(m, 'reused', points=10, worst_case_s=5,
                                run=lambda: calls.append(1)),
             MonglaMission.step(m, 'reused', points=20, worst_case_s=5,
                                run=lambda: calls.append(2))]
    with pytest.raises(ValueError, match='reused'):
        MonglaMission.run_plan(m, steps, order='by_value')
    assert calls == []


@pytest.mark.parametrize('field', ['worst_case_s', 'fallback_s'])
def test_a_negative_task_duration_is_refused(field):
    kw = dict(worst_case_s=30.0, fallback_s=0.0)
    kw[field] = -30.0
    with pytest.raises(ValueError, match=field):
        Task('t', 10, **kw)


def test_a_zero_cost_task_leaves_the_budget_as_it_was():
    b = RunBudget(total_s=60.0, reserve_s=45.0, now=lambda: 0.0)
    b.start()
    plan = b.plan([Task('free', 1, 0.0), Task('t', 10, 30.0)])
    assert plan[1][1] == 'skip' and b.verdict(Task('t', 10, 30.0)).mode == 'skip'


def test_a_failed_resume_is_retried_on_the_next_request():
    """Issue #297: the requested camera is not live until its detector resumed."""
    m = MagicMock()
    m._live_camera, m._both_live = None, False
    m._KNOWN_CAMERAS = MonglaMission._KNOWN_CAMERAS
    m._detector_present.return_value = True
    m.resume_detector.side_effect = [RuntimeError('not yet'), None]
    with patch('mongla_planner.mongla_dsl._time.sleep'):
        MonglaMission._activate_camera(m, 'forward')
        assert m._live_camera is None
        MonglaMission._activate_camera(m, 'forward')
    assert m.resume_detector.call_count == 2 and m._live_camera == 'forward'


def test_a_detection_after_the_deadline_does_not_count():
    """Issue #309: the pump may not carry wait_for past its timeout."""
    m = MagicMock()
    m.camera = 'forward'
    clock = [100.0]
    monkey = patch('mongla_planner.dsl_detections._time.monotonic', lambda: clock[0])

    def slow_pump(cam, until=None):
        clock[0] += 0.2                      # a pump that finished 200 ms later
    m._pump_detections.side_effect = slow_pump
    m._present.return_value = True
    with monkey:
        assert MonglaMission.wait_for(m, 'gate', timeout=0.01) is False
    assert m._pump_detections.call_args.kwargs['until'] == pytest.approx(100.01)


def test_the_pump_stops_at_the_callers_deadline():
    m = MagicMock()
    m._PUMP_WARM_S = m._PUMP_COLD_S = 5.0
    m._PUMP_SLICE_S = 0.01
    m._det_warm = set()
    m._det_cache = {}
    m.client.node = object()
    t0 = _wall.monotonic()
    with patch('mongla_planner.dsl_detections.rclpy.spin_once',
               lambda *a, **k: _wall.sleep(0.01)):
        MonglaMission._pump_detections(m, 'forward', until=t0 + 0.05)
    assert _wall.monotonic() - t0 < 0.5


def test_a_wall_clock_step_back_does_not_make_a_floor_reading_fresh(monkeypatch):
    """Issue #312: the age is monotonic, so a wall step changes nothing."""
    m = MagicMock()
    m._floor_h_sub = object()
    m._floor_h = (0.83, _wall.monotonic() - 5.0)          # five seconds old
    monkeypatch.setattr('time.time', lambda: 0.0)          # the wall clock jumps back
    with patch('rclpy.spin_once'):
        assert MonglaMission.floor_height(m, timeout=0.0, max_age_s=1.0) is None


def test_survey_course_disarms_when_the_dive_raises(monkeypatch):
    """Issue #318: set_depth raising after arm must still reach the cleanup."""
    from mongla_planner.missions import survey_course as sc
    monkeypatch.setattr(sc, 'COURSE', 'c')
    monkeypatch.setattr(sc, 'ANCHOR_PROP', 'gate')
    monkeypatch.setattr(sc, 'MODEL', 'm')
    monkeypatch.setattr(sc, 'SURVEY_PROPS', ['gate'])
    m = MagicMock()
    m.set_depth.side_effect = RuntimeError('depth refused')
    with pytest.raises(RuntimeError):
        sc.run(m, lambda *_: None)
    m.disarm.assert_called_once()
    assert [c[0] for c in m.method_calls[-2:]] == ['surface', 'disarm']


def test_a_cached_fresh_pose_is_decided_with_zero_timeout():
    """Issue #314: timeout=0 skipped the decoding loop, so a fresh ok pose came
    back as decided=False with its success reason."""
    from mongla_planner import dsl_heading
    now = 1000.0
    stamp = SimpleNamespace(sec=int(now), nanosec=0)
    msg = SimpleNamespace(ok=True, header=SimpleNamespace(stamp=stamp), yaw_deg=12.0,
                          range_m=3.0, n_points=8, yaw_spread_deg=1.0,
                          reason='viewpoint', producer_id='p', generation=1,
                          model_identity='m', target_label='gate')
    m = MagicMock()
    m._fused_subs = {'forward': object()}
    m._fused_pose = {'forward': (msg, dsl_heading._time.monotonic())}
    m._det_streams = {'forward': SimpleNamespace(identity=('p', 1), model_identity='m')}
    m._det_models = {'forward': {}}
    m._yaw_hist = [(now, 40.0)]
    m.client.node.get_clock.return_value.now.return_value.nanoseconds = int(now * 1e9)
    got = MonglaMission._wait_fused_pose(m, 'forward', timeout=0.0, target_class='gate')
    assert got.decided and got.yaw_deg == 12.0 and got.vehicle_yaw_deg == 40.0
