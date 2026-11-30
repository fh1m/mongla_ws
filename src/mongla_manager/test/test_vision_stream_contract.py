"""Actual manager intake, selection and health with transport/clock boundaries."""
import math
import threading
from types import SimpleNamespace as N
from unittest.mock import MagicMock

import pytest

from mongla_manager import health_reporters, node_vision, vision_state
from mongla_manager.health import State


def frame(stamp, *, generation=1, producer='detector-a', model='gate',
          observed=True, detections=None):
    sec = math.floor(stamp)
    return N(header=N(stamp=N(sec=sec, nanosec=round((stamp-sec)*1e9))),
             producer_id=producer, generation=generation, model_identity=model,
             observed=observed, detections=[] if detections is None else detections)


def box(*, x=320., y=240., width=40., height=50., score=.9, label='gate', id=''):
    return N(id=id, bbox=N(center=N(position=N(x=x,y=y)),size_x=width,size_y=height),
             results=[N(hypothesis=N(class_id=label,score=score))])


@pytest.fixture
def clock(monkeypatch):
    value = [1000.]
    monkeypatch.setattr('time.time', lambda: value[0])
    monkeypatch.setattr('time.monotonic', lambda: value[0]-900.)
    return value


@pytest.fixture
def state(clock):
    return vision_state.VisionState(MagicMock(), camera='forward',
                                    default_image_size=(640,480))


def manager(**states):
    node = node_vision.VisionLinkMixin()
    node._vision_states, node._vision_lock = states, threading.Lock()
    return node


def test_actual_rate_tracks_healthy_empty_frames_then_complete_outage(state, clock):
    node = manager(forward=state)
    assert health_reporters.detector(node._detection_rate_hz()).state is State.UNKNOWN
    for _ in range(20):
        clock[0] += .05
        state._on_detections(frame(clock[0]))
    assert node._detection_rate_hz() == pytest.approx(20.)
    assert health_reporters.detector(node._detection_rate_hz()).state is State.OK
    clock[0] += 10.
    assert node._detection_rate_hz() == 0.
    assert health_reporters.detector(node._detection_rate_hz()).state is State.FAILED


def test_slow_frames_are_degraded_and_camera_selection_follows_last_command(state, clock):
    other = vision_state.VisionState(MagicMock(), camera='downward')
    node = manager(forward=state, downward=other)
    node._health_vision_camera = 'downward'
    for _ in range(4):
        clock[0] += 1.
        other._on_detections(frame(clock[0]))
    assert node._live_vision_state() is other
    assert health_reporters.detector(node._detection_rate_hz()).state is State.DEGRADED


@pytest.mark.parametrize('offset', [-6., 1.])
def test_unknown_capture_clock_is_not_promoted_to_fresh_arrival(state, clock, offset):
    state._on_detections(frame(clock[0]+offset,detections=[box()]))
    assert state.bbox_error('gate') is None
    assert state.diagnostics()['rejected_msgs'] == 1
    assert 'capture clock' in state.diagnostics()['stream_error']
    state._on_detections(frame(clock[0],detections=[box()]))
    assert state.bbox_error('gate') is not None


def test_reset_clears_all_evidence_without_becoming_an_observation(state, clock):
    state._on_detections(frame(clock[0],detections=[box()]))
    state._on_tracks(frame(clock[0],detections=[box(id='1')]))
    state._on_lock(frame(clock[0],detections=[box(id='gate', label='follow')]))
    state._last_real[1] = (100.,.9)
    clock[0] += .1
    state._on_detections(frame(clock[0],generation=2,model='hole',observed=False))
    assert state.bbox_error('gate',lock_s=1,coast_s=1,locked_id=1) is None
    assert not state.is_fresh(1.)
    assert not state._last_real
    assert state._latest_tracks is None and state._lock_array is None
    assert state.diagnostics()['det_msgs'] == 1
    assert state.diagnostics()['det_hz'] is None
    clock[0] += .1
    state._on_detections(frame(clock[0],generation=1,detections=[box()]))
    assert state.bbox_error('gate') is None
    state._on_tracks(frame(clock[0],generation=1,detections=[box(id='1')]))
    assert state._latest_tracks is None
    state._on_detections(frame(clock[0],generation=2,model='hole',detections=[box(label='hole')]))
    assert state.bbox_error('hole') is not None


@pytest.mark.parametrize('field', ['x','y','width','height','score'])
@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_nonfinite_box_never_becomes_a_finite_clamped_sample(state, clock, field, bad):
    state._on_detections(frame(clock[0],detections=[box(**{field:bad})]))
    assert state.bbox_error('gate') is None
    assert state.largest('gate') is None


def test_pose_from_retired_generation_cannot_repopulate_new_cache(state, clock):
    state._on_detections(frame(clock[0],detections=[box()]))
    pose = frame(clock[0]); pose.ok=True; pose.target_label='gate'
    state._on_target_pose(pose)
    assert state.target_pose() is pose
    clock[0] += .1
    state._on_detections(frame(clock[0],generation=2,observed=False))
    state._on_target_pose(pose)
    assert state.target_pose() is None


def test_current_generation_pose_refusal_replaces_earlier_positive_evidence(state, clock):
    state._on_detections(frame(clock[0], detections=[box()]))
    good = frame(clock[0])
    good.ok, good.target_label = True, 'gate'
    good.off_axis_deg = good.yaw_spread_deg = good.pitch_spread_deg = 0.0
    state._on_target_pose(good)
    assert state.square_within(5.0, class_name='gate')
    clock[0] += .01
    refused = frame(clock[0])
    refused.ok, refused.target_label = False, 'gate'
    refused.reason = 'anchor reference has no measured Euclidean plane coordinates'
    state._on_target_pose(refused)
    assert state.target_pose() is None
    assert not state.square_within(5.0, class_name='gate')
    assert state.obliquity_deg(class_name='gate') is None


def test_tool_projection_requires_camera_depth_instead_of_slant_range(state, clock, monkeypatch):
    from mongla_vision import tool_geometry
    monkeypatch.setattr(tool_geometry, '_CACHE', {'measured_fixture': {
        'x': .1, 'y': .02, 'z': 0.0, 'camera': 'forward', 'unmeasured': False}})
    state._K = [800., 0., 320., 0., 800., 240., 0., 0., 1.]
    state._on_detections(frame(clock[0], detections=[box()]))
    pose = frame(clock[0])
    pose.ok, pose.target_label = True, 'gate'
    pose.range_m, pose.optical_depth_m = 5.0, 2.0
    state._on_target_pose(pose)
    assert state.tool_offset_px('measured_fixture', class_name='gate') == pytest.approx((40., 8.))
    del pose.optical_depth_m
    assert state.tool_offset_px('measured_fixture', class_name='gate') is None
