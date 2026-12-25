"""Orchestration tests for the two-verb vision DSL (align / move).

These pin the recover-don't-fail contract:
  * neither verb raises on a miss -- TIMEOUT / LOST return VisionResult(ok=False);
  * ALIGNED returns ok=True;
  * on LOST with a fallback, the mission-authored fallback runs once and the
    loop re-enters vision within the same duration budget;
  * a 2-arg fallback receives a `should_stop` predicate.

The server action is mocked via a fake `_send`, so no ROS / MAVLink is needed.
"""

import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import time

import pytest
import rclpy

from arati_planner.vision_dsl import _VisionDSL, VisionResult
from arati_planner.client import MoveFailed
from arati_control.motion_vision import ALIGNED, LOST, TIMEOUT, NO_CAMERA


def _result(code, err=0.0, *, fill=0.0, x=math.nan, y=math.nan, elapsed=0.0):
    return SimpleNamespace(final_value=float(code), error_value=float(err),
                           fill_frac=float(fill), end_x_px=float(x),
                           end_y_px=float(y), elapsed_s=float(elapsed),
                           success=True, message=str(code))


def _mission(send):
    """Fake AratiMission exposing only what _VisionDSL touches."""
    m = MagicMock()
    m.camera = 'forward'
    m.target = 'gate'
    m._send = send
    m.detected.return_value = False
    m.log = MagicMock()
    m.travel.return_value = None        # no path to stand on: every one of these steers by the picture
    return m


def _dsl(send):
    return _VisionDSL(_mission(send))


# --------------------------------------------------------------------------- #
#  Loud-abort contract: a missing detector must RAISE out of the verb, NOT be  #
#  swallowed by the never-raise wrapper into a silent FAILED (the pool bug).   #
# --------------------------------------------------------------------------- #
def test_align_propagates_detector_preflight_abort():
    m = _mission(MagicMock(return_value=_result(ALIGNED)))
    m._ensure_detector.side_effect = RuntimeError('Detector node ... NOT FOUND')
    m._detector_node.return_value = '/arati_detector_forward'
    with pytest.raises(RuntimeError, match='NOT FOUND'):
        _VisionDSL(m).align('gate', yaw=0, lat=0)


def test_move_propagates_detector_preflight_abort():
    m = _mission(MagicMock(return_value=_result(ALIGNED, 0.9)))
    m._ensure_detector.side_effect = RuntimeError('Detector node ... NOT FOUND')
    m._detector_node.return_value = '/arati_detector_forward'
    with pytest.raises(RuntimeError, match='NOT FOUND'):
        _VisionDSL(m).move('gate', fwd=80)


# --------------------------------------------------------------------------- #
#  align                                                                       #
# --------------------------------------------------------------------------- #
def test_align_ok_on_aligned():
    dsl = _dsl(MagicMock(return_value=_result(ALIGNED, 8.0)))
    res = dsl.align('gate', yaw=0, lat=0)
    assert isinstance(res, VisionResult)
    assert res.ok is True
    assert res.reason == 'ALIGNED'


def test_align_never_raises_on_timeout():
    dsl = _dsl(MagicMock(return_value=_result(TIMEOUT, 120.0)))
    res = dsl.align('gate', yaw=0, lat=0, duration=0.5)
    assert res.ok is False
    assert res.reason == 'TIMEOUT'


def test_align_no_camera_returns_false():
    dsl = _dsl(MagicMock(return_value=_result(NO_CAMERA)))
    res = dsl.align('gate', yaw=0)
    assert res.ok is False
    assert res.reason == 'NO_CAMERA'


def test_align_requires_an_axis():
    dsl = _dsl(MagicMock(return_value=_result(ALIGNED)))
    with pytest.raises(ValueError):
        dsl.align('gate')          # no lat/yaw/depth -> programming error


def test_align_runs_fallback_once_then_reenters():
    # First server call reports LOST, fallback runs, second call ALIGNED.
    send = MagicMock(side_effect=[_result(LOST, 50.0), _result(ALIGNED, 5.0)])
    dsl = _dsl(send)
    calls = []

    def creep(_arati):
        calls.append('creep')

    res = dsl.align('gate', yaw=0, lat=0, fallback=creep, duration=10)
    assert res.ok is True
    assert calls == ['creep']       # fallback ran exactly once
    assert send.call_count == 2     # re-entered the vision loop after fallback


def test_align_lost_without_fallback_returns_false():
    dsl = _dsl(MagicMock(return_value=_result(LOST, 50.0)))
    res = dsl.align('gate', yaw=0, lat=0, duration=0.5)
    assert res.ok is False
    assert res.reason == 'LOST'


def test_align_never_dies_on_server_failure():
    # A server-side failure (bad camera, STABILIZE refused, disarmed, abort)
    # raises MoveFailed inside _send. The verb MUST catch it and return a
    # non-fatal VisionResult so the mission moves on -- never propagate.
    dsl = _dsl(MagicMock(side_effect=MoveFailed(
        'Goal "vision_align" FAILED: STABILIZE refused')))
    res = dsl.align('gate', yaw=0, lat=0, duration=0.5)
    assert isinstance(res, VisionResult)
    assert res.ok is False
    assert res.reason == 'FAILED'


def test_align_never_dies_on_unexpected_exception():
    # Even a totally unexpected error must not escape a vision verb.
    dsl = _dsl(MagicMock(side_effect=RuntimeError('rclpy hiccup')))
    res = dsl.align('gate', yaw=0, duration=0.5)
    assert res.ok is False
    assert res.reason == 'FAILED'


def test_align_two_arg_fallback_gets_should_stop():
    send = MagicMock(side_effect=[_result(LOST), _result(ALIGNED)])
    dsl = _dsl(send)
    seen = {}

    def sweep(_arati, should_stop):
        seen['callable'] = callable(should_stop)

    dsl.align('gate', yaw=0, fallback=sweep, duration=10)
    assert seen.get('callable') is True


def test_align_fallback_exception_does_not_propagate():
    send = MagicMock(side_effect=[_result(LOST), _result(ALIGNED)])
    dsl = _dsl(send)

    def bad(_arati):
        raise RuntimeError('search blew up')

    res = dsl.align('gate', yaw=0, fallback=bad, duration=10)
    assert res.ok is True           # bad fallback swallowed, loop re-entered


def test_fallback_arms_and_disarms_search_interrupt():
    # The fix wiring: every fallback cycle ARMS a detection interrupt on the client
    # (so an in-flight control verb is cancelled the instant the target reappears)
    # and DISARMS it in finally, and subscribes the camera first (DDS discovery).
    m = _mission(MagicMock(side_effect=[_result(LOST), _result(ALIGNED)]))
    m.client.end_search_interrupt.return_value = False   # avoid truthy-mock log path
    dsl = _VisionDSL(m)

    def creep(_arati):
        pass

    dsl.align('gate', yaw=0, lat=0, fallback=creep, duration=10)
    m._subscribe_detections.assert_called_with('forward')
    m.client.begin_search_interrupt.assert_called_once()
    # The armed predicate is callable (the _seen_since closure).
    assert callable(m.client.begin_search_interrupt.call_args.args[0])
    m.client.end_search_interrupt.assert_called_once()   # disarmed in finally


def test_a_glimpse_that_is_lost_again_does_not_stop_the_next_search_at_once():
    """A target at the edge of the detector's range comes and goes. Every glimpse cancelled
    the leg under way, and the hull searched for a minute without going anywhere."""
    m = _mission(MagicMock(side_effect=[_result(LOST)] * 4 + [_result(ALIGNED)]))
    m.client.end_search_interrupt.side_effect = [True, True, False, False]
    asked = []
    m._seen_since = lambda cam, target, since: asked.append(since - time.monotonic()) or False
    m.client.begin_search_interrupt.side_effect = lambda seen: seen()
    assert _VisionDSL(m).align('gate', lat=0, fallback=lambda _a: None, duration=10)
    first, after_a_glimpse, after_two, after_none = asked
    assert first == pytest.approx(0.0, abs=0.1)
    assert after_a_glimpse == pytest.approx(_VisionDSL.HEADWAY_S, abs=0.1)
    assert after_two == pytest.approx(2 * _VisionDSL.HEADWAY_S, abs=0.1)
    assert after_none == pytest.approx(0.0, abs=0.1), 'it went a whole step with nothing seen'


# --------------------------------------------------------------------------- #
#  move                                                                        #
# --------------------------------------------------------------------------- #
def test_move_ok_on_reach():
    dsl = _dsl(MagicMock(return_value=_result(ALIGNED, fill=0.85)))
    res = dsl.move('gate', fwd=80)
    assert res.ok is True
    assert res.fill == pytest.approx(0.85)   # fill now from fill_frac, not error_value


def test_move_never_raises_on_timeout():
    dsl = _dsl(MagicMock(return_value=_result(TIMEOUT, 0.4)))
    res = dsl.move('gate', fwd=80, duration=0.5)
    assert res.ok is False


def test_move_never_dies_on_server_failure():
    dsl = _dsl(MagicMock(side_effect=MoveFailed('boom')))
    res = dsl.move('gate', fwd=80, duration=0.5)
    assert res.ok is False
    assert res.reason == 'FAILED'


# --------------------------------------------------------------------------- #
#  Rich end-state: where/how the verb finished (hybrid vision+control)         #
# --------------------------------------------------------------------------- #
def test_result_carries_end_position_on_timeout():
    # TIMEOUT but the target WAS seen ending 42px left, 8px below centre:
    # the mission can branch on x_px even though the verb failed.
    dsl = _dsl(MagicMock(return_value=_result(TIMEOUT, 42.0, x=-42.0, y=8.0)))
    res = dsl.align('gate', yaw=0, lat=0, duration=0.5)
    assert res.ok is False and res.status == 'TIMEOUT'
    assert res.x_px == pytest.approx(-42.0)
    assert res.y_px == pytest.approx(8.0)
    assert res.saw_target is True          # x_px present -> was seen


def test_result_saw_target_false_when_never_seen():
    # NaN end-position (never detected) -> saw_target False, so a mission tells
    # "ended off-centre" from "never saw it".
    dsl = _dsl(MagicMock(return_value=_result(LOST, 0.0)))   # x/y default NaN
    res = dsl.align('gate', yaw=0, lat=0, duration=0.5)
    assert res.ok is False
    assert res.saw_target is False
    assert math.isnan(res.x_px)


def test_result_aligned_exposes_end_position_too():
    # End-state is populated on SUCCESS as well (useful for the next task).
    dsl = _dsl(MagicMock(return_value=_result(ALIGNED, 5.0, x=2.0, y=-1.0,
                                              elapsed=3.2)))
    res = dsl.align('gate', yaw=0, lat=0)
    assert res.ok is True
    assert res.x_px == pytest.approx(2.0) and res.saw_target is True
    assert res.elapsed_s == pytest.approx(3.2)


def test_result_bool_still_works_for_back_compat():
    # The truthiness contract is unchanged: `if arati.vision.align(...)`.
    assert bool(_dsl(MagicMock(return_value=_result(ALIGNED, x=0.0))).align(
        'gate', yaw=0)) is True
    assert bool(_dsl(MagicMock(return_value=_result(TIMEOUT))).align(
        'gate', yaw=0, duration=0.3)) is False


# --------------------------------------------------------------------------- #
#  detected() case-insensitive (control path lowercases both sides)           #
# --------------------------------------------------------------------------- #
def _rec(cls, cx=320.0, cy=240.0, w=40.0, h=40.0, conf=0.9):
    """Build a DetRecord tuple: (class_lower, cx, cy, w, h, conf)."""
    return (cls, cx, cy, w, h, conf)


def _fake_msg(*classes, cx=320.0, cy=240.0, w=40.0, h=40.0, conf=0.9):
    """Minimal DetectionFrame duck-type for driving _on_detections (no ROS).

    Humble-flat Pose2D (center has .x/.y, no .position) so _det_center takes the
    flat branch; one ObjectHypothesisWithPose per class with .hypothesis.class_id.
    """
    dets = []
    for c in classes:
        hyp    = SimpleNamespace(hypothesis=SimpleNamespace(class_id=c, score=conf))
        center = SimpleNamespace(x=cx, y=cy)
        bbox   = SimpleNamespace(center=center, size_x=w, size_y=h)
        dets.append(SimpleNamespace(results=[hyp], bbox=bbox))
    import time
    ns = time.time_ns()
    return SimpleNamespace(detections=dets,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=ns//10**9, nanosec=ns%10**9)),
        producer_id='dsl-test', generation=1, model_identity='fixture', observed=True)


def _ready_mission(monkeypatch, dd, camera='forward'):
    """A AratiMission with the pump stubbed + subscription faked (no ROS)."""
    m = dd.AratiMission(MagicMock(), MagicMock(), camera=camera)
    monkeypatch.setattr(m, '_pump_detections', lambda *a, **k: None)
    m._det_subs[camera] = object()   # _subscribe_detections() early-returns
    return m


def test_detected_is_case_insensitive(monkeypatch):
    import arati_planner.arati_dsl as dd
    m = _ready_mission(monkeypatch, dd)
    # Drive the real callback so _det_seen is populated the way ROS would.
    m._on_detections('forward', _fake_msg('gate'))

    assert m.detected('gate') is True      # case-insensitive match
    assert m.detected('GATE') is True
    assert m.detected('flare') is False


def test_detected_survives_single_frame_flicker(monkeypatch):
    # THE core reacquire fix: a class that drops from one raw frame still counts
    # as present within the recency window, so `while not detected()` reacquires
    # the instant it reappears instead of chasing per-frame dropouts.
    import arati_planner.arati_dsl as dd
    clock = {'t': 100.0}
    monkeypatch.setattr(dd._time, 'monotonic', lambda: clock['t'])
    m = _ready_mission(monkeypatch, dd)

    m._on_detections('forward', _fake_msg('red_pipe'))   # seen at t=100.0
    assert m.detected('red_pipe') is True

    clock['t'] = 100.3                                    # 0.3 s later: flicker
    m._on_detections('forward', _fake_msg('flare'))      # red_pipe missing this frame
    # Latest frame lacks red_pipe, but it was seen 0.3 s ago < 1.0 s window:
    assert m.detected('red_pipe', stale_after=1.0) is True


def test_detected_false_after_window_expires(monkeypatch):
    import arati_planner.arati_dsl as dd
    clock = {'t': 50.0}
    monkeypatch.setattr(dd._time, 'monotonic', lambda: clock['t'])
    m = _ready_mission(monkeypatch, dd)

    m._on_detections('forward', _fake_msg('red_pipe'))   # seen at t=50.0
    clock['t'] = 51.5                                     # 1.5 s later, no new sighting
    assert m.detected('red_pipe', stale_after=1.0) is False


def test_where_reflects_latest_frame_not_seen_window(monkeypatch):
    # where()/where_offset() must read the LATEST frame, never the last-seen
    # memory -- bearing has to be the target's current position, not a stale one.
    import arati_planner.arati_dsl as dd
    clock = {'t': 0.0}
    monkeypatch.setattr(dd._time, 'monotonic', lambda: clock['t'])
    m = _ready_mission(monkeypatch, dd)
    m._img_size['forward'] = (640.0, 480.0)

    m.around_now = lambda: {}
    m._on_detections('forward', _fake_msg('red_pipe', cx=64.0))  # left, t=0
    assert m.where('red_pipe') == 'left'

    clock['t'] = 0.3
    m._on_detections('forward', _fake_msg('flare'))     # latest frame: no red_pipe
    assert m.detected('red_pipe') is True               # still within window
    assert m.where('red_pipe') == 'unknown'             # but bearing is from latest frame


# --------------------------------------------------------------------------- #
#  Pure core: _eval_where (no ROS)                          #
# --------------------------------------------------------------------------- #
def test_eval_where_left_center_right():
    import arati_planner.dsl_support as ds
    W = 640.0
    # cx=64 -> offset -0.8 -> left; cx=320 -> 0 -> center; cx=576 -> +0.8 -> right
    assert ds._eval_where([_rec('gate', cx=64.0)],  'gate', W, 0.15)[0] == 'left'
    assert ds._eval_where([_rec('gate', cx=320.0)], 'gate', W, 0.15)[0] == 'center'
    assert ds._eval_where([_rec('gate', cx=576.0)], 'gate', W, 0.15)[0] == 'right'


def test_eval_where_largest_area_wins():
    import arati_planner.dsl_support as ds
    # Two gates: a tiny one on the left, a big one on the right -> right wins.
    recs = [_rec('gate', cx=50.0,  w=10.0, h=10.0),
            _rec('gate', cx=600.0, w=200.0, h=200.0)]
    label, offset = ds._eval_where(recs, 'gate', 640.0, 0.15)
    assert label == 'right'
    assert offset > 0.0


def test_eval_where_unknown_when_no_width_or_absent():
    import arati_planner.dsl_support as ds
    assert ds._eval_where([_rec('gate')], 'gate', 0.0, 0.15) == ('unknown', None)
    assert ds._eval_where([], 'gate', 640.0, 0.15) == ('unknown', None)
    assert ds._eval_where([_rec('flare')], 'gate', 640.0, 0.15) == ('unknown', None)


def test_wait_for_returns_true_when_target_appears(monkeypatch):
    import arati_planner.arati_dsl as dd
    m = _ready_mission(monkeypatch, dd)
    # Target absent for the first 2 polls; on the 3rd the pump lands a frame.
    state = {'n': 0}
    def fake_pump(cam, until=None):
        state['n'] += 1
        if state['n'] >= 3:
            m._on_detections(cam, _fake_msg('gate'))
    monkeypatch.setattr(m, '_pump_detections', fake_pump)
    assert m.wait_for('gate', timeout=5.0) is True


def test_wait_for_returns_false_on_timeout(monkeypatch):
    import arati_planner.arati_dsl as dd
    m = _ready_mission(monkeypatch, dd)   # pump stubbed; no frame ever lands
    assert m.wait_for('gate', timeout=0.2) is False


def test_where_returns_label_from_cache(monkeypatch):
    import time as _t
    import arati_planner.arati_dsl as dd
    m = dd.AratiMission(MagicMock(), MagicMock(), camera='forward')
    monkeypatch.setattr(m, '_pump_detections', lambda *a, **k: None)
    m._img_size['forward'] = (640.0, 480.0)
    m._det_cache['forward'] = (_t.monotonic(), [_rec('gate', cx=64.0)])
    m.around_now = lambda: {}
    assert m.where('gate') == 'left'
    assert m.where_offset('gate') < 0.0
    assert m.where('hole') == 'unknown'


def test_detector_node_derivation():
    # Single naming rule: /arati_detector_<camera>, camera defaults to the
    # mission's sticky camera; explicit node always wins.
    import arati_planner.arati_dsl as dd
    m = dd.AratiMission(MagicMock(), MagicMock(), camera='forward')
    assert m._detector_node() == '/arati_detector_forward'
    assert m._detector_node('downward') == '/arati_detector_downward'
    assert m._detector_node(node='/arati_detector_custom') == '/arati_detector_custom'


def test_move_passes_fill_and_mode_to_server():
    send = MagicMock(return_value=_result(ALIGNED, 0.9))
    dsl = _dsl(send)
    dsl.move('red_pipe', fwd=60, mode='height')
    _, kwargs = send.call_args
    assert kwargs['fwd_fill'] == pytest.approx(60.0)
    assert kwargs['mode'] == 'height'


# --------------------------------------------------------------------------- #
#  align fire / fire_t -> goal fields (mid-hold payload fire)                  #
# --------------------------------------------------------------------------- #
def test_align_fire_list_sends_csv_channels_and_fire_t():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('hole', yaw=0, lat=0, hold=4, fire=[1, 2], fire_t=1)
    _, kwargs = send.call_args
    assert kwargs['fire_channels'] == '1,2'
    assert kwargs['fire_t'] == pytest.approx(1.0)


def test_align_fire_scalar_sends_single_channel():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('hole', yaw=0, hold=3, fire=1)
    _, kwargs = send.call_args
    assert kwargs['fire_channels'] == '1'


def test_align_no_fire_defaults_to_empty():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('gate', yaw=0, lat=0)
    _, kwargs = send.call_args
    assert kwargs['fire_channels'] == ''
    assert 'fire_t' not in kwargs


# --------------------------------------------------------------------------- #
#  align lock_on -> lock_target goal field (continuity lock)                   #
# --------------------------------------------------------------------------- #
def test_align_lock_on_sets_lock_target():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('hole', lat=0, lock_on=True)
    _, kwargs = send.call_args
    assert kwargs['lock_target'] is True


def test_align_lock_off_by_default():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('gate', yaw=0, lat=0)
    _, kwargs = send.call_args
    assert kwargs['lock_target'] is False


# --------------------------------------------------------------------------- #
#  In-process detector param control + loud preflight                          #
# --------------------------------------------------------------------------- #
def test_param_value_types():
    # bool is checked before int (bool subclasses int) so a paused flag never
    # gets coerced to an integer parameter.
    import arati_planner.dsl_support as ds
    assert ds._param_value(True).type == ds.ParameterType.PARAMETER_BOOL
    assert ds._param_value(True).bool_value is True
    assert ds._param_value(0.6).type == ds.ParameterType.PARAMETER_DOUBLE
    assert ds._param_value(0.6).double_value == pytest.approx(0.6)
    assert ds._param_value(3).type == ds.ParameterType.PARAMETER_INTEGER
    assert ds._param_value('gate').type == ds.ParameterType.PARAMETER_STRING
    assert ds._param_value('gate').string_value == 'gate'


def test_ensure_detector_aborts_loudly_when_node_absent():
    # The whole point of the fix: a missing detector node is a LOUD abort
    # (RuntimeError) with an actionable launch hint, not a swallowed warning.
    import arati_planner.arati_dsl as dd
    client = MagicMock()
    client.node.create_client.return_value.wait_for_service.return_value = False
    m = dd.AratiMission(client, MagicMock(), camera='forward')
    with pytest.raises(RuntimeError, match='NOT FOUND'):
        m._ensure_detector('/arati_detector_forward', timeout=0.01)


def test_set_detector_param_sends_typed_param(monkeypatch):
    import arati_planner.arati_dsl as dd
    import arati_planner.dsl_support as ds
    client = MagicMock()
    m = dd.AratiMission(client, MagicMock(), camera='forward')
    monkeypatch.setattr(m, '_ensure_detector', lambda *a, **k: None)
    cli = MagicMock()
    cli.wait_for_service.return_value = True
    cli.call_async.return_value.result.return_value = SimpleNamespace(
        results=[SimpleNamespace(successful=True, reason='')])
    client.node.create_client.return_value = cli
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', lambda *a, **k: None)

    m._set_detector_param('/arati_detector_forward', 'conf', 0.6)

    req = cli.call_async.call_args[0][0]
    p = req.parameters[0]
    assert p.name == 'conf'
    assert p.value.type == ds.ParameterType.PARAMETER_DOUBLE
    assert p.value.double_value == pytest.approx(0.6)


def test_set_detector_param_raises_on_rejection(monkeypatch):
    import arati_planner.arati_dsl as dd
    client = MagicMock()
    m = dd.AratiMission(client, MagicMock(), camera='forward')
    monkeypatch.setattr(m, '_ensure_detector', lambda *a, **k: None)
    cli = MagicMock()
    cli.wait_for_service.return_value = True
    cli.call_async.return_value.result.return_value = SimpleNamespace(
        results=[SimpleNamespace(successful=False, reason='not in registry')])
    client.node.create_client.return_value = cli
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', lambda *a, **k: None)

    with pytest.raises(RuntimeError, match='registry'):
        m.set_model('bogus_model')


def test_move_passthrough_sends_negative_sentinel():
    # move('gate') with no fwd = pass-through. The DSL must wire fwd_fill=-1
    # (a value that survives the manager's 0.0==unset rule) so the control
    # loop selects pass-through instead of the 95% spec default.
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.move('gate')
    _, kwargs = send.call_args
    assert kwargs['fwd_fill'] < 0.0


def test_move_explicit_fill_is_not_sentinel():
    send = MagicMock(return_value=_result(ALIGNED, 0.8))
    dsl = _dsl(send)
    dsl.move('gate', fwd=80)
    _, kwargs = send.call_args
    assert kwargs['fwd_fill'] == pytest.approx(80.0)


# --------------------------------------------------------------------------- #
#  align -- 0-offset centring (the pool-day "yaw=0, lat=0" case)              #
# --------------------------------------------------------------------------- #
def test_align_zero_offsets_build_axes_and_center():
    # align('gate', yaw=0, lat=0) must activate both axes (0 = centre) and
    # send offset_*=0.0 -- never silently drop a zero-valued axis.
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    res = dsl.align('gate', yaw=0, lat=0)
    assert res.ok is True
    _, kwargs = send.call_args
    assert set(kwargs['axes'].split(',')) == {'lat', 'yaw'}
    assert kwargs['offset_lat'] == pytest.approx(0.0)
    assert kwargs['offset_yaw'] == pytest.approx(0.0)


def test_align_single_zero_axis_only_that_axis():
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('gate', yaw=0)
    _, kwargs = send.call_args
    assert kwargs['axes'] == 'yaw'
    assert kwargs['offset_yaw'] == pytest.approx(0.0)


def test_align_nonzero_offset_passed_through():
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('gate', lat=64, yaw=0)
    _, kwargs = send.call_args
    assert kwargs['offset_lat'] == pytest.approx(64.0)
    assert kwargs['offset_yaw'] == pytest.approx(0.0)


def test_align_hold_sent_when_given():
    # align(hold=2.5) must wire hold_s=2.5 so the server station-keeps.
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('hole', yaw=0, lat=0, hold=2.5)
    _, kwargs = send.call_args
    assert kwargs['hold_s'] == pytest.approx(2.5)


def test_align_hold_defaults_to_zero():
    # No hold -> omitted so the server resolves its default (currently zero).
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('gate', yaw=0, lat=0)
    _, kwargs = send.call_args
    assert 'hold_s' not in kwargs


# --------------------------------------------------------------------------- #
#  The image-Y axis. On the wire it is called `depth`; what it drives depends   #
#  on the camera. Downward: image-Y is fore/aft, so `fwd` is the SURGE offset.  #
#  Forward: image-Y would be a depth demand, which the board owns at 500 Hz,    #
#  so the forward call has no such axis and `fwd` is the fill standoff.         #
# --------------------------------------------------------------------------- #
def test_downward_fwd_is_the_surge_axis_and_there_is_no_descent():
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('fire', camera='downward', lat=0, fwd=5)
    _, kw = send.call_args
    assert set(kw['axes'].split(',')) == {'lat', 'depth'}  # surge rides 'depth'
    assert kw['offset_lat'] == pytest.approx(0.0)
    assert kw['offset_depth'] == pytest.approx(5.0)        # user fwd -> surge offset
    assert 'fwd_fill' not in kw                         # no fill/descent demand


def test_downward_fwd_zero_is_active_surge_centre():
    # fwd=0 must ACTIVATE surge-to-centre (0 != unset) -- the None/0 distinction
    # that forces the mapping to live in the DSL, not the rosidl-0 wire layer.
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('fire', camera='downward', lat=0, fwd=0)
    _, kw = send.call_args
    assert set(kw['axes'].split(',')) == {'lat', 'depth'}
    assert kw['offset_depth'] == pytest.approx(0.0)
    assert 'fwd_fill' not in kw


def test_an_align_with_no_centring_axis_raises():
    dsl = _dsl(MagicMock(return_value=_result(ALIGNED)))
    with pytest.raises(ValueError):
        dsl.align('fire', camera='downward')
    with pytest.raises(ValueError):
        dsl.align('hole', camera='forward', fwd=25)   # a standoff is not centring


def test_depth_is_not_a_vision_axis_and_saying_so_fails_at_the_call():
    """The board holds depth. A mission passing `depth=` meant something the
    vehicle will not do; it fails at the call, before any goal is sent."""
    send = MagicMock(return_value=_result(ALIGNED))
    with pytest.raises(TypeError):
        _dsl(send).align('hole', lat=0, depth=0)
    send.assert_not_called()


def test_forward_camera_fwd_is_the_fill_standoff():
    send = MagicMock(return_value=_result(ALIGNED, 0.0))
    dsl = _dsl(send)
    dsl.align('hole', camera='forward', lat=0, fwd=25, fwd_mode='height')
    _, kw = send.call_args
    assert set(kw['axes'].split(',')) == {'lat'}
    assert kw['fwd_fill'] == pytest.approx(25.0)
    assert kw['mode'] == 'height'


# --------------------------------------------------------------------------- #
#  Cold-detector warm-gate: a vision verb with a fallback must WAIT for the    #
#  detector to be producing frames before starting -- else a camera/model     #
#  switch drops it straight into an autonomous fallback SEARCH (the bug).      #
# --------------------------------------------------------------------------- #
def test_orchestrate_warm_gates_before_first_shot_when_fallback():
    m = _mission(MagicMock())
    dsl = _VisionDSL(m)
    order = []
    m._wait_detector_warm.side_effect = lambda cam, *a, **k: order.append('warm') or True
    def _shot(_remaining):
        order.append('shot'); return _result(ALIGNED)
    dsl._orchestrate('align', 'gate', 'downward', 5.0, lambda d: None, _shot)
    assert order and order[0] == 'warm', 'warm-gate must run before the first goal'
    assert 'shot' in order and order.index('warm') < order.index('shot')
    m._wait_detector_warm.assert_called_with('downward')


def test_orchestrate_no_warm_gate_without_fallback():
    # No fallback => server holds through loss, never searches => nothing to guard.
    m = _mission(MagicMock())
    dsl = _VisionDSL(m)
    dsl._orchestrate('align', 'gate', 'downward', 5.0, None,
                     lambda _r: _result(ALIGNED))
    m._wait_detector_warm.assert_not_called()


def test_align_ensures_and_programs_before_activating_camera():
    # ORDER: _ensure_detector + _resolve_target (model/class) BEFORE _activate_camera
    # so the switch settle warms the NEW config (not the old model).
    m = _mission(MagicMock(return_value=_result(ALIGNED)))
    m._detector_node.return_value = '/arati_detector_downward'
    m._wait_detector_warm.return_value = True
    dsl = _VisionDSL(m)
    order = []
    m._ensure_detector.side_effect  = lambda *a, **k: order.append('ensure')
    m._activate_camera.side_effect  = lambda *a, **k: order.append('activate')
    dsl.align('fire', lat=0, camera='downward')
    assert order.index('ensure') < order.index('activate')


# --------------------------------------------------------------------------- #
#  _wait_detector_warm logic (AratiMission): fresh cache -> warm; stale/empty #
#  cache -> cold (times out). Pumps mocked; only the freshness gate is tested. #
# --------------------------------------------------------------------------- #
def test_wait_detector_warm_true_when_producing():
    import time as _t
    from arati_planner.arati_dsl import AratiMission
    fake = MagicMock()
    fake._DETECTOR_WARMUP_S = 0.3
    fake._DETECTOR_FRESH_S  = 1.0
    fake._det_cache = {'downward': (_t.monotonic(), [])}   # fresh empty frame = producing
    assert AratiMission._wait_detector_warm(fake, 'downward') is True


def test_wait_detector_warm_false_when_cold():
    from arati_planner.arati_dsl import AratiMission
    fake = MagicMock()
    fake._DETECTOR_WARMUP_S = 0.15
    fake._DETECTOR_FRESH_S  = 1.0
    fake._det_cache = {}                                    # never produced -> cold
    assert AratiMission._wait_detector_warm(fake, 'downward') is False


# --------------------------------------------------------------------------- #
#  Block 1C: DRIFTED re-converges; it is never reported as success             #
# --------------------------------------------------------------------------- #
from arati_control.motion_vision import DRIFTED   # noqa: E402


def test_drifted_re_aligns_and_then_succeeds():
    """Centred while driving, off once stopped: re-converge with the budget
    left, as `cluster_goto` does. Falsified if DRIFTED returns ok=True."""
    send = MagicMock(side_effect=[_result(DRIFTED, 96.0), _result(ALIGNED, 6.0)])
    res = _dsl(send).align('gate', yaw=0, lat=0, duration=10.0)
    assert res.ok is True and send.call_count == 2


def test_drifted_with_no_time_left_is_a_failure_named_drifted():
    import time as _t

    def slow(*_a, **_k):
        _t.sleep(0.15)                       # the align itself spends the budget
        return _result(DRIFTED, 96.0)
    res = _dsl(MagicMock(side_effect=slow)).align('gate', yaw=0, lat=0,
                                                  duration=0.1)
    assert res.ok is False and res.reason == 'DRIFTED'


def test_verify_reaches_the_wire_and_defaults_ON():
    send = MagicMock(return_value=_result(ALIGNED))
    _dsl(send).align('gate', yaw=0, lat=0)
    assert send.call_args.kwargs.get('verify_off') is False
    _dsl(send).align('gate', yaw=0, lat=0, verify=False)
    assert send.call_args.kwargs.get('verify_off') is True


def _result_fired(code, fired, err=0.0):
    r = _result(code, err)
    r.message = f'{code} fired={fired}'
    return r


@pytest.mark.parametrize('first', [DRIFTED, LOST], ids=['drifted', 'lost'])
def test_a_shot_that_left_is_NEVER_fired_again_on_re_entry(first):
    """Falsified if a second goal carrying fire_channels is sent after a FIRED
    outcome -- that is a second torpedo."""
    send = MagicMock(side_effect=[_result_fired(first, 'ch9:FIRED', 96.0),
                                  _result(ALIGNED, 6.0)])
    res = _dsl(send).align('gate', yaw=0, lat=0, duration=10.0, fire=9,
                           fallback=(lambda m: None))
    assert send.call_count == 1, 'the goal was re-sent with the fire in it'
    assert res.ok is False and res.fired == 'ch9:FIRED'


def test_a_REFUSED_shot_may_re_enter_and_try_again():
    """Nothing left the tube, so re-converging is still allowed."""
    send = MagicMock(side_effect=[_result_fired(DRIFTED, 'ch0:DENIED', 96.0),
                                  _result(ALIGNED, 6.0)])
    res = _dsl(send).align('gate', yaw=0, lat=0, duration=10.0, fire=0)
    assert send.call_count == 2 and res.ok


@pytest.mark.parametrize('fired, left', [
    ('ch9:FIRED', True), ('ch9:RAISED', True), ('pending', True),
    ('ch0:DENIED', False), ('ch1:REJECTED_ARM', False), ('none', False),
    (None, False), ('ch9:DENIED,ch10:FIRED', True)])
def test_what_counts_as_a_shot_that_left(fired, left):
    from arati_planner.vision_dsl import _shot_left
    assert _shot_left(fired) is left
